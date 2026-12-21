"""Local model planning in the URDF base. Positions and offsets in mm, joints in deg."""
from dataclasses import dataclass
from pathlib import Path
import math

import numpy as np
from frybot_arm.kinematics.team_kinematics import ArmModel


def vector(value, size):
    a = np.asarray(value, dtype=float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f'expected {size} finite numbers')
    return a.copy()


def unit(value):
    a = vector(value, 3)
    if np.linalg.norm(a) < 1e-8:
        raise ValueError('undefined direction')
    return a / np.linalg.norm(a)


def rotation(axis, radians):
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(radians)*skew + (1-math.cos(radians))*(skew@skew)


def angle_deg(r):
    return np.degrees(np.arccos(np.clip((np.trace(r)-1)/2, -1, 1)))


@dataclass
class Plan:
    joints: list
    max_position_mm: float
    max_rotation_deg: float
    max_condition: float
    min_limit_margin_deg: float
    flange_only: bool
    owner: object
    path: tuple = None        # (p0, r0, delta, axis, radians): reference Cartesian path
    fractions: list = None    # path fraction of each entry in joints
    commands: bool = False    # True: merged drive commands, re-verified by commands()


MIN_COMMAND_DEG = 0.6   # 2 x one_step joint tolerance (.3): reaching it implies motion


class Planner:
    def __init__(self, *, approach, jaw, tcp_mm=None):
        self.model = ArmModel(str(Path(__file__).with_name('flange_chain.urdf')))
        self.a, self.b = unit(approach), unit(jaw)
        if abs(self.a @ self.b) > 1e-5:
            raise ValueError('approach and jaw axes must be orthogonal in flange frame')
        self.flange_only = tcp_mm is None
        self.offset = np.zeros(3) if self.flange_only else vector(tcp_mm, 3)
        lo, hi = np.asarray(self.model.limits_deg).T
        self.lo = np.maximum(lo, [-168,-135,-150,-145,-165,-180])
        self.hi = np.minimum(hi, [168,135,150,145,165,180])

    def pose(self, q):
        tf = self.model.flange(vector(q, 6))
        r = tf[:3,:3]
        return tf[:3,3]*1000 + r @ self.offset, r

    def condition(self, q):
        # Geometric Jacobian from revolute axes. Position rows scaled by 100 mm.
        frames = self.model.frames(q)[1:]  # skip fixed base joint
        tip, _ = self.pose(q)
        axes = np.array([f[:3,:3] @ joint.axis for f, joint in
                         zip(frames, self.model._joints[1:], strict=True)])
        arms = tip - np.array([f[:3,3]*1000 for f in frames])
        jac = np.vstack((np.cross(axes, arms).T / 100, axes.T))
        return float(np.linalg.cond(jac))

    def align(self, q, shift_mm=(0,0,0), *, subdivisions=1):
        """Shortest rotation placing the approach axis down, with optional base displacement."""
        if type(subdivisions) is not int or subdivisions < 1:
            raise ValueError("subdivisions must be a positive integer")
        _, r = self.pose(q)
        start = r @ self.a
        down = np.array([0.,0.,-1.])
        cross = np.cross(start, down)
        rad = math.atan2(np.linalg.norm(cross), start @ down)
        if np.linalg.norm(cross) < 1e-8 and start @ down < 0:
            raise ValueError('upward start: specify an intermediate orientation first')
        axis = unit(cross) if np.linalg.norm(cross) >= 1e-8 else self.b
        return self._path(q, shift_mm, axis, rad, subdivisions)

    def level_shift_mm(self, q):
        """Base-frame TCP displacement keeping TCP height and endpoint flange XY.

        Assumes the measured TCP vector is parallel to the approach axis. This
        is a planning suggestion only; fixture clearance and FOV are unknown.
        """
        if np.linalg.norm(np.cross(self.offset, self.a)) > 1e-6:
            raise ValueError('level_shift_mm requires an axial TCP vector')
        _, r = self.pose(q)
        shift = -(r @ self.offset)
        shift[2] = 0.
        return shift

    def xy(self, q, dx_mm, dy_mm):
        return self._path(q, (dx_mm,dy_mm,0), self.a, 0)

    def z(self, q, dz_mm):
        return self._path(q, (0,0,dz_mm), self.a, 0)

    def _path(self, q, displacement, axis, radians, subdivisions=1):
        q = vector(q, 6)
        p0, r0 = self.pose(q)
        delta = vector(displacement, 3)
        steps = max(1, math.ceil(np.linalg.norm(delta)/2),
                    math.ceil(np.degrees(radians)/1)) * subdivisions
        plan = Plan([q.copy()], 0, 0, 0, np.inf, self.flange_only, self,
                    (p0, r0, delta, axis, radians), [0.])

        def inspect(candidate, fraction):
            self._inspect(plan, candidate, fraction)

        inspect(q, 0)
        for k in range(1, steps+1):
            f = k / steps
            r = rotation(axis, radians*f) @ r0
            result = self.model.ik((p0 + f*delta)/1000, axis=r@self.a,
                                   axis2=r@self.b, tool=self.offset/1000,
                                   tool_axis=self.a, tool_axis2=self.b,
                                   seeds=[q], max_starts=1, pos_tol=.00025,
                                   axis_tol_deg=.18, ranges=list(zip(self.lo+2,self.hi-2)))
            if not result.ok:
                raise ValueError(f'IK rejected at {k}/{steps}')
            next_q = vector(result.q_deg, 6)
            diff = next_q-q  # use physical joint travel; never wrap J6
            largest = np.max(np.abs(diff))
            if largest > 4:
                raise ValueError(f'segment {k}/{steps}: J{np.argmax(np.abs(diff))+1} '
                                 f'step {largest:.4f} deg exceeds 4 deg; '
                                 f'previous={q.tolist()}, candidate={next_q.tolist()}, '
                                 f'delta_deg={diff.round(4).tolist()}')
            count = max(2, math.ceil(largest/.25))
            for u in np.arange(1,count+1)/count:
                inspect(q+u*diff, (k-1+u)/steps)
            q = next_q
            plan.joints.append(q.copy())
            plan.fractions.append(f)
        return plan

    def _inspect(self, plan, candidate, fraction):
        p0, r0, delta, axis, radians = plan.path
        margin = min(np.min(candidate-self.lo), np.min(self.hi-candidate))
        condition = self.condition(candidate)
        p, r = self.pose(candidate)
        target_r = rotation(axis, fraction*radians) @ r0
        pe = np.linalg.norm(p - (p0 + fraction*delta))
        re = angle_deg(target_r.T @ r)
        if margin < 2 or not np.isfinite(condition) or condition > 100:
            raise ValueError(f'path fraction {fraction:.6f}, q_deg={candidate.round(4).tolist()}: '
                             f'joint margin {margin:.3f} deg, Jacobian condition {condition:.2f}')
        if pe > 0.35 or re > 0.25:
            raise ValueError(f'path error {pe:.3f} mm, {re:.3f} deg')
        plan.min_limit_margin_deg = min(plan.min_limit_margin_deg, margin)
        plan.max_condition = max(plan.max_condition, condition)
        plan.max_position_mm = max(plan.max_position_mm, pe)
        plan.max_rotation_deg = max(plan.max_rotation_deg, re)

    def commands(self, plan, *, max_step_deg=4.0):
        """Merge verified IK waypoints into drive commands of at most 4 deg.

        Validation spacing stays as planned; only the sent points change. Uses
        the fewest evenly spaced waypoints whose straight joint lines all pass
        the same screens (4 deg, condition 100, joint margin 2 deg, 0.35 mm /
        0.25 deg against the original Cartesian path at <=0.25 deg samples).
        Every command must move at least MIN_COMMAND_DEG on some joint.
        max_step_deg may only tighten the 4 deg limit.
        """
        if not MIN_COMMAND_DEG <= max_step_deg <= 4:
            raise ValueError(f'max_step_deg must be within {MIN_COMMAND_DEG}..4')
        if plan.owner is not self or plan.path is None or plan.commands:
            raise ValueError('need an unmerged plan from this planner')
        joints, fractions = plan.joints, plan.fractions
        last = len(joints) - 1
        total = np.max(np.abs(joints[-1] - joints[0]))
        if last < 1 or total < MIN_COMMAND_DEG:
            raise ValueError(f'total joint travel {total:.4f} deg below {MIN_COMMAND_DEG} deg: '
                             'no motion can be verified')
        reasons = []
        for n in range(max(1, math.ceil(total/max_step_deg)), last+1):
            picks = sorted({round(i*last/n) for i in range(n+1)})
            out = Plan([joints[0].copy()], 0, 0, 0, np.inf, plan.flange_only, self,
                       plan.path, [fractions[0]], True)
            try:
                self._inspect(out, joints[0], fractions[0])
                for a, b in zip(picks, picks[1:]):
                    diff = joints[b] - joints[a]
                    largest = np.max(np.abs(diff))
                    if largest > max_step_deg:
                        raise ValueError(f'command {a}->{b}: {largest:.4f} deg exceeds '
                                         f'{max_step_deg} deg')
                    if largest < MIN_COMMAND_DEG:
                        raise ValueError(f'command {a}->{b}: {largest:.4f} deg below '
                                         f'{MIN_COMMAND_DEG} deg')
                    count = max(2, math.ceil(largest/.25))
                    for u in np.arange(1, count+1)/count:
                        self._inspect(out, joints[a]+u*diff,
                                      fractions[a]+u*(fractions[b]-fractions[a]))
                    out.joints.append(joints[b].copy())
                    out.fractions.append(fractions[b])
            except ValueError as exc:
                reasons.append(f'{n} commands: {exc}')
                continue
            return out
        raise ValueError('no merged command set passes; ' + ' | '.join(reasons[-3:]))
