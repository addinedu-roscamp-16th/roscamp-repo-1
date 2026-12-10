"""Replay recorded trials through the RGB baseline and every alternative method.

    .venv/bin/python scripts/compare_trials.py                       # 평가용 녹화
    .venv/bin/python scripts/compare_trials.py --purpose calibration  # 보정용 녹화

Each variant runs in its own process so that CPU time and peak memory are its own.
The RGB baseline is the real SeatMonitor on a copy of the seats saved with the
recording. Other methods use the current thresholds, so they can be re-tuned and
replayed on calibration recordings.
"""
import argparse
import contextlib
import csv
import io
import json
import multiprocessing
import resource
import shutil
import sys
import tempfile
import time
from pathlib import Path

import cv2

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))
import algorithms
import compare_mode
from camera_dashboard import NUMBERED_SEAT, table_status

ROOT = SCRIPTS.parent
DECIDED = ("AVAILABLE", "OCCUPIED")


def variants():
    for anchors in (False, True):
        yield "rgb", "64", anchors
        for name in algorithms.VARIANTS:
            for resolution in ("64", "128", "original"):
                yield name, resolution, anchors


def replay(job):
    """Return per-frame statuses {seat: [...]} and the cost of one variant on one trial."""
    trial, (variant, resolution, anchors), settings_data = job
    trial = Path(trial)
    meta = json.loads((trial / "meta.json").read_text(encoding="utf-8"))
    rows = [json.loads(line) for line in (trial / "frames.jsonl").read_text().splitlines()]
    from project_mode import SeatMonitor
    with tempfile.TemporaryDirectory() as temp:
        directory = Path(temp) / "camera" / "size"
        shutil.copytree(trial / "snapshot", directory)
        monitor = SeatMonitor(directory, tuple(meta["size"]), meta["leave_seconds"],
                              enter_seconds=meta["enter_seconds"], recording_dir=Path(temp) / "log")
        seats = monitor.seats
        if not anchors:
            for seat in seats.values():
                seat.anchors = ()
        matchers, judges, settings = {}, {}, None
        if variant != "rgb":
            settings = compare_mode.VariantSettings.model_validate(settings_data)
            for number, seat in seats.items():
                reference = compare_mode.load_reference(directory / "compare", seat)
                if reference is not None:
                    try:
                        matchers[number] = algorithms.Matcher(variant, reference, compare_mode.seat_mask(seat), resolution)
                        judges[number] = compare_mode.Judge()
                    except ValueError:
                        pass
        wanted = [n for n in seats if (seats[n].ready if variant == "rgb" else n in matchers)]
        statuses = {number: [] for number in wanted}
        wall = cpu = 0.0
        previous = None
        for row in rows:
            # Like the baseline, restart confirmation after a gap in the frames.
            if previous is not None and row["time"] - previous >= 1:
                judges = {number: compare_mode.Judge() for number in judges}
            previous = row["time"]
            frame = cv2.imread(str(trial / "frames" / row["file"]))
            now = 1000.0 + row["time"]
            begin, begin_cpu = time.perf_counter(), time.process_time()
            if variant == "rgb":
                with contextlib.redirect_stdout(io.StringIO()):
                    monitor.update(frame, now)
                for number in wanted:
                    statuses[number].append(seats[number].status)
            else:
                for number in wanted:
                    seat, thresholds = seats[number], settings.thresholds(number)
                    measured = matchers[number].compare(compare_mode.seat_crop(seat, frame),
                                                        thresholds.cell_threshold, settings.brightness_weight)
                    hit = compare_mode.anchor_hit(seat, frame) if anchors else None
                    match, reason = compare_mode.classify(measured["score"], hit, thresholds)
                    statuses[number].append(judges[number].update(
                        match, reason, now, meta["enter_seconds"], meta["leave_seconds"]))
            wall += time.perf_counter() - begin
            cpu += time.process_time() - begin_cpu
        names = {n: seats[n].display_name for n in wanted}
    count = max(len(rows), 1)
    return dict(trial=trial.name, condition=meta["condition"], variant=variant, resolution=resolution,
                anchors=anchors, times=[r["time"] for r in rows], truth=[r["occupied"] for r in rows],
                statuses=statuses, names=names, warmup=max(meta["enter_seconds"], meta["leave_seconds"]) + 1,
                ms=1000 * wall / count, cpu_ms=1000 * cpu / count,
                memory_mb=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024)


def tally(results):
    """Pool the counts of several trials of one variant."""
    total = dict(empty=0, false_occupied=0, occupied=0, false_empty=0, frames=0, hold=0, correct=0,
                 table_frames=0, table_correct=0, missed_changes=0)
    holds, delays = [], {"OCCUPIED": [], "AVAILABLE": []}
    for result in results:
        times, truth = result["times"], result["truth"]
        if not times:
            continue
        # The first confirmations need the full confirmation time; leave them out of rates.
        start = times[0] + result["warmup"]
        for number, series in result["statuses"].items():
            expected = ["OCCUPIED" if number in occupied else "AVAILABLE" for occupied in truth]
            hold_since = None
            for i, status in enumerate(series):
                if times[i] < start:
                    continue
                total["frames"] += 1
                total["correct"] += status == expected[i]
                key = "occupied" if expected[i] == "OCCUPIED" else "empty"
                total[key] += 1
                if status in DECIDED and status != expected[i]:
                    total["false_empty" if key == "occupied" else "false_occupied"] += 1
                if status not in DECIDED:
                    total["hold"] += 1
                    hold_since = times[i] if hold_since is None else hold_since
                elif hold_since is not None:
                    holds.append(times[i] - hold_since)
                    hold_since = None
            if hold_since is not None:
                holds.append(times[-1] - hold_since)
            for i in range(1, len(series)):
                if expected[i] == expected[i - 1]:
                    continue
                end = next((j for j in range(i + 1, len(series)) if expected[j] != expected[i]), len(series))
                reached = next((j for j in range(i, end) if series[j] == expected[i]), None)
                if reached is None:
                    total["missed_changes"] += 1
                else:
                    delays[expected[i]].append(times[reached] - times[i])
        tables = {}
        for number, name in result["names"].items():
            match = NUMBERED_SEAT.fullmatch(name)
            if match:
                tables.setdefault(match[1], []).append(number)
        for members in tables.values():
            for i, moment in enumerate(times):
                if moment >= start:
                    total["table_frames"] += 1
                    expected = "OCCUPIED" if any(n in truth[i] for n in members) else "AVAILABLE"
                    total["table_correct"] += table_status([result["statuses"][n][i] for n in members]) == expected

    def percent(part, whole):
        return round(100 * total[part] / total[whole], 2) if total[whole] else None

    def mean(values):
        return round(sum(values) / len(values), 2) if values else None

    return {"오탐률%": percent("false_occupied", "empty"), "미탐률%": percent("false_empty", "occupied"),
            "보류율%": percent("hold", "frames"), "평균보류초": mean(holds),
            "최대보류초": round(max(holds), 2) if holds else None,
            "점유지연초": mean(delays["OCCUPIED"]), "빈자리지연초": mean(delays["AVAILABLE"]),
            "미반영변화": total["missed_changes"], "의자정확도%": percent("correct", "frames"),
            "테이블정확도%": percent("table_correct", "table_frames"), "판정프레임": total["frames"],
            "처리ms": round(mean([r["ms"] for r in results]), 2),
            "CPUms": round(mean([r["cpu_ms"] for r in results]), 2),
            "최대메모리MB": round(max(r["memory_mb"] for r in results))}


def main(argv=None):
    parser = argparse.ArgumentParser(description="녹화한 시험 영상으로 판정 방식을 비교합니다.")
    parser.add_argument("--trials", default=ROOT / "lab-data/trials", type=Path)
    parser.add_argument("--purpose", choices=["evaluation", "calibration"], default="evaluation")
    parser.add_argument("--output", type=Path, help="결과 폴더 (기본: <trials>/results/<시각>)")
    args = parser.parse_args(argv)

    trials = []
    for path in sorted(args.trials.glob("*/meta.json")):
        meta = json.loads(path.read_text(encoding="utf-8"))
        if meta["purpose"] == args.purpose and (path.parent / "frames.jsonl").exists():
            trials.append((path.parent, meta))
    if not trials:
        label = "평가용" if args.purpose == "evaluation" else "보정용"
        print(f"{label} 녹화가 없습니다: {args.trials}")
        return 1

    jobs, used = [], {}
    for trial, meta in trials:
        settings = compare_mode.load_settings(meta["camera_directory"])
        used[trial.name] = {k: v.model_dump() for k, v in settings.items()}
        for variant in variants():
            data = settings[variant[0]].model_dump() if variant[0] != "rgb" else None
            jobs.append((str(trial), variant, data))
    print(f"녹화 {len(trials)}개, 계산 {len(jobs)}건을 시작합니다.", flush=True)
    results = []
    with multiprocessing.get_context("spawn").Pool(1, maxtasksperchild=1) as pool:
        for done, result in enumerate(pool.imap(replay, jobs), 1):
            results.append(result)
            if done % 10 == 0 or done == len(jobs):
                print(f"  {done}/{len(jobs)}", flush=True)

    output = args.output or args.trials / "results" / time.strftime("%Y%m%d-%H%M%S")
    output.mkdir(parents=True, exist_ok=True)
    table = []
    for condition in ["전체", *dict.fromkeys(meta["condition"] for _, meta in trials)]:
        for variant, resolution, anchors in variants():
            group = [r for r in results if (r["variant"], r["resolution"], r["anchors"]) == (variant, resolution, anchors)
                     and condition in ("전체", r["condition"])]
            table.append({"조건": condition, "방식": algorithms.LABELS[variant], "해상도": resolution,
                          "확인점": "사용" if anchors else "미사용", "좌석수": max(len(r["statuses"]) for r in group),
                          **tally(group)})
    with (output / "results.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)
    columns = list(table[0])[1:]
    lines = ["# 판정 방식 비교 결과", "",
             f"- 용도: {'평가용' if args.purpose == 'evaluation' else '보정용'}, 녹화 {len(trials)}개",
             "- 오탐: 빈 의자를 점유로, 미탐: 점유 의자를 빈자리로 판정한 프레임 비율. 보류는 따로 셉니다.",
             "- 각 녹화의 처음 (확정 시간+1초)은 비율에서 제외합니다.",
             "- 좌석수가 0이면 그 방식의 빈 기준이 없었던 것입니다.", "",
             "## 전체", "", "|" + "|".join(columns) + "|", "|" + "---|" * len(columns)]
    lines += ["|" + "|".join("-" if row[c] is None else str(row[c]) for c in columns) + "|"
              for row in table if row["조건"] == "전체"]
    (output / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (output / "settings-used.json").write_text(json.dumps(used, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"결과 저장: {output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
