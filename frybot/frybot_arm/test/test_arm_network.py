"""Launch isolated, installed ROS nodes. Default pytest uses Fast DDS only."""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
FAST = 'rmw_fastrtps_cpp'
CYCLONE = 'rmw_cyclonedds_cpp'


def probe(work, rmw, samples, wok=False):
    env = os.environ.copy()
    for name in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
                 'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                 'CYCLONEDDS_URI', 'ROS_SUPER_CLIENT'):
        env.pop(name, None)
    report = work/'report.json'
    env.update(ROS_DOMAIN_ID='92', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_HOME=str(work/'ros'), ROS_LOG_DIR=str(work/'logs'),
               RMW_IMPLEMENTATION=rmw, ARM_TEST_REPORT=str(report),
               ARM_TEST_SAMPLES=str(samples), ARM_TEST_WOK='1' if wok else '0')
    if rmw == FAST:
        profile = str(HERE/'fast_loopback.xml')
        env.update(FASTDDS_DEFAULT_PROFILES_FILE=profile, FASTRTPS_DEFAULT_PROFILES_FILE=profile)
    elif rmw == CYCLONE:
        env['CYCLONEDDS_URI'] = (HERE/'cyclone_loopback.xml').as_uri()
    else:
        raise ValueError(rmw)
    subprocess.run(['launch_test', str(HERE/'arm_network.py')], cwd=work, env=env,
                   check=True, timeout=65 + samples + (40 if wok else 0))
    return json.loads(report.read_text())


def test_installed_arm_network(tmp_path):
    probe(tmp_path, FAST, 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--compare', action='store_true', help='Also requires rmw_cyclonedds_cpp')
    parser.add_argument('--wok', action='store_true', help='Run WOK_COOP with two fake drivers')
    parser.add_argument('--samples', type=int, default=20)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.samples <= 100:
        parser.error('samples must be 1..100')
    results = []
    for rmw in ([FAST, CYCLONE] if args.compare else [FAST]):
        with tempfile.TemporaryDirectory() as tmp:
            report = probe(Path(tmp), rmw, args.samples, args.wok)
        results.append(report)
        for endpoint, times in report['response_ms'].items():
            p95 = sorted(times)[math.ceil(.95*len(times))-1]
            print(rmw, endpoint, len(times), 'median_ms', statistics.median(times), 'p95_ms', p95)
    args.output.write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    main()
