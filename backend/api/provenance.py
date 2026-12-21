"""Source is selected by deployment, never by a browser request or robot ID."""
from datetime import datetime, UTC
from urllib.parse import urlsplit
import time


def configured_source(env):
    source = env.get('FRYBOT_DATA_SOURCE')
    port = urlsplit(env.get('FRYBOT_ROS_WEB_URL', '')).port
    if source not in ('SIM', 'REAL'):
        raise RuntimeError('FRYBOT_DATA_SOURCE must be SIM or REAL')
    if port != {'SIM': 8080, 'REAL': 8180}[source]:
        raise RuntimeError('FryBot source and ROS web endpoint mismatch')
    if source == 'REAL' and (env.get('FRYBOT_SIM_ADMIN') == '1' or env.get('FRYBOT_WEB_SIMULATION') == '1'):
        raise RuntimeError('Simulation features cannot run as REAL')
    return source


def matches(state, source):
    run = (state.get('rest') or {}).get('run_id') or ''
    if source == 'REAL':
        return run.startswith('hardware73_') and not state.get('world')
    return source == 'SIM' and bool(state.get('world')) and not run.startswith('hardware73_') and bool(run)


def save_latest(cur, state, source):
    fms = state.get('fms') or {}
    ts = fms.get('now', 0)
    if not matches(state, source) or abs(time.time()-ts) > 5:
        return
    at = datetime.fromtimestamp(ts, UTC).replace(tzinfo=None)
    prefix = (source, state['rest']['run_id'], at)
    rows = [prefix + (r['id'], r['state'], r.get('battery'), r.get('charging'))
            for r in fms.get('robots', []) if r.get('online')]
    rows.extend(prefix + (rid, arm['state'], None, None)
                for rid, arm in fms.get('cooking', {}).get('arms', {}).items()
                if not arm.get('offline'))
    if rows:
        cur.executemany("""INSERT INTO robot_latest
            (data_source, run_id, observed_at_utc, robot_id, state, battery_pct, is_charging)
            VALUES (%s,%s,%s,%s,%s,%s,%s) AS new
            ON DUPLICATE KEY UPDATE
            run_id=IF(new.observed_at_utc>robot_latest.observed_at_utc,new.run_id,robot_latest.run_id),
            state=IF(new.observed_at_utc>robot_latest.observed_at_utc,new.state,robot_latest.state),
            battery_pct=IF(new.observed_at_utc>robot_latest.observed_at_utc,new.battery_pct,robot_latest.battery_pct),
            is_charging=IF(new.observed_at_utc>robot_latest.observed_at_utc,new.is_charging,robot_latest.is_charging),
            observed_at_utc=GREATEST(robot_latest.observed_at_utc,new.observed_at_utc)""", rows)
