"""aa85 local base-frame increments. No serial connection or servo-mode changes."""
import json
import math
import time

import numpy as np

from frybot_arm.core import joint_motion
from frybot_arm.kinematics.cartesian import Planner, angle_deg, vector
from frybot_arm.kinematics.team_kinematics import rpy_matrix

JOBS = ('MOTION_MOVE_XY', 'MOTION_MOVE_Z')
MAX_MM = 5.0


def parse(job, params):
    axes = {'MOTION_MOVE_XY': ('dx_mm', 'dy_mm'), 'MOTION_MOVE_Z': ('dz_mm',)}[job]
    if set(params) - set(axes) - {'execute', 'start_deg', 'speed'}:
        raise ValueError('unexpected parameter')
    for key in axes:
        x = params.get(key)
        if type(x) not in (float, int) or not -MAX_MM <= x <= MAX_MM:
            raise ValueError(f'invalid {key}')
    delta = tuple(params[k] for k in axes)
    if not 0 < math.hypot(*delta) <= MAX_MM:
        raise ValueError('require 0 < distance <= 5 mm')
    speed = params.get('speed', 5)
    if type(speed) is not int or not 1 <= speed <= 10:
        raise ValueError('speed 1..10')
    execute = params.get('execute', False)
    if type(execute) is not bool:
        raise ValueError('execute must be boolean')
    if execute or 'start_deg' in params:
        joint_motion.check_angles(params.get('start_deg'))
    return delta, speed, execute


def read(runner):
    q = runner.read_angles()
    joint_motion.check_angles(q)
    return np.asarray(q, float)


def ready(runner):
    reason = joint_motion.check_ready(runner)
    if reason:
        raise ValueError(reason)
    with runner.lock:
        if runner.b.get_servo_status() != [0]*6 or runner.b.is_free_mode() != 0:
            raise ValueError('SERVO_STATE_UNCONFIRMED')


def check_frame(runner, planner, q):
    # FakeBackend has no hardware coordinate settings.
    with runner.lock:
        mc = getattr(runner.b, 'mc', None)
        if mc is None:
            return
        if (mc.get_reference_frame() != 0 or mc.get_end_type() != 0
                or np.any(vector(mc.get_tool_reference(), 6))
                or np.any(vector(mc.get_world_reference(), 6))):
            raise ValueError('EXPECTED_BASE_FLANGE')
        sdk = vector(mc.get_coords(), 6)
    xyz, rot = planner.pose(q)
    if (np.linalg.norm(xyz-sdk[:3]) > 5 or
            angle_deg(rot.T @ rpy_matrix(*np.deg2rad(sdk[3:]))) > 1):
        raise ValueError('MODEL_SDK_MISMATCH')


def settle(runner, planner, start, target, cancel):
    # 3 degrees would allow a whole small move to be missed.
    direction = target-start
    main = np.argmax(abs(direction))
    deadline = time.monotonic()+min(8., runner.cfg['move_timeout'])
    prev = start
    held = 0
    while time.monotonic() < deadline:
        if cancel():
            raise ValueError('CANCELED')
        q = read(runner)
        with runner.lock:
            fault = joint_motion.error_reason(runner.b.get_error_information())
            moving = runner.b.is_moving()
        if fault or moving not in (0, 1):
            raise ValueError(fault or 'MOVING_UNKNOWN')
        f = np.clip((q-start) @ direction / (direction @ direction), 0, 1)
        expected = start + direction*f
        pos, rot = planner.pose(q)
        ref, rr = planner.pose(expected)
        if (max(abs(q-expected)) > 1 or np.linalg.norm(pos-ref) > 1
                or angle_deg(rot.T @ rr) > 1):
            raise ValueError('LEFT_SEGMENT')
        end, er = planner.pose(target)
        ok = (not moving and max(abs(q-prev)) <= .15 and max(abs(q-target)) <= .3
              and (q[main]-start[main])/direction[main] >= .5
              and np.linalg.norm(pos-end) <= 1 and angle_deg(rot.T @ er) <= .5)
        held = held+1 if ok else 0
        if held >= 3:
            return q
        prev = q
        time.sleep(.05)
    raise ValueError('ENDPOINT_UNCONFIRMED')


def run(runner, job, params, cancel, feedback):
    sent = False
    try:
        delta, speed, execute = parse(job, params)
        feedback('plan', 0.)
        planner = Planner(approach=[0, 0, 1], jaw=[1, 0, 0])
        ready(runner)
        q = read(runner)
        check_frame(runner, planner, q)
        if 'start_deg' in params and max(abs(q-params['start_deg'])) > .15:
            raise ValueError('START_CHANGED')
        raw = planner.xy(q, *delta) if len(delta) == 2 else planner.z(q, *delta)
        plan = planner.commands(raw)
        goals = plan.joints[1:]
        for target in goals:
            joint_motion.check_angles(target.tolist())
        result = dict(executed=False, start_deg=q.tolist(), target_deg=goals[-1].tolist(),
                      segments=len(goals), condition=plan.max_condition,
                      frame='model_base_flange', max_path_error_mm=plan.max_position_mm)
        if cancel():
            return 'CANCELED'
        if max(abs(read(runner)-q)) > .15:
            raise ValueError('UNSTABLE_START')
        if execute:
            for i, target in enumerate(goals):
                feedback(f'segment_{i+1}', i/len(goals))
                ready(runner)
                start = read(runner)
                if (max(abs(start-plan.joints[i])) > (.15 if i == 0 else .3)
                        or not .6 <= max(abs(start-target)) <= 4):
                    raise ValueError('SEGMENT_START_CHANGED')
                # Recheck joint interpolation from measured rather than ideal start.
                for u in np.linspace(0, 1, 17):
                    f = (1-u)*plan.fractions[i] + u*plan.fractions[i+1]
                    planner._inspect(plan, start+u*(target-start), f)
                with runner.lock:
                    if cancel():
                        raise ValueError('CANCELED')
                    fault = joint_motion.error_reason(runner.b.get_error_information())
                    if fault:
                        raise ValueError(fault)
                    sent = True
                    runner.b.send_angles(target.tolist(), speed)
                end = settle(runner, planner, start, target, cancel)
            ready(runner)
            if cancel():
                raise ValueError('CANCELED')
            pos, rot = planner.pose(end)
            p0, r0 = planner.pose(q)
            result.update(executed=True, end_deg=end.tolist(),
                          measured_model_delta_mm=(pos-p0).tolist(),
                          rotation_change_deg=angle_deg(rot.T @ r0))
        feedback('verified' if execute else 'preview', 1.)
        return 'OK ' + json.dumps(result, allow_nan=False)
    except Exception as exc:
        if sent:
            runner._halt()
        return 'CANCELED' if str(exc) == 'CANCELED' else f'CARTESIAN_FAILED {exc}'
