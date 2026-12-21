"""Local YOLO + Whisper -> restricted preview. Only label lists may go to Colab."""
import argparse
import json
import os
from pathlib import Path
from decide import LABELS, decide, target_for


def listen(audio, weights, language):
    import whisper
    model = whisper.load_model(str(weights.resolve()), device="cpu")
    return model.transcribe(str(audio.resolve()), language=language, temperature=0,
                            fp16=False, verbose=None)["text"].strip()


def scan(video, weights, start, end, count, previews=None):
    import cv2
    os.environ["YOLO_OFFLINE"] = "true"
    from ultralytics import YOLO
    detector = YOLO(str(weights.resolve()), task="detect")
    cap = cv2.VideoCapture(str(video.resolve()))
    frames = []
    try:
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        stop = total if end is None else end
        if not cap.isOpened() or not (0 <= start < stop <= total and
                                     3 <= count <= min(24, stop - start)):
            raise ValueError("invalid or incomplete video range")
        for i in range(count):
            index = start + i * (stop - start - 1) // (count - 1)
            if not cap.set(cv2.CAP_PROP_POS_FRAMES, index):
                raise ValueError("cannot seek frame")
            ok, image = cap.read()
            if not ok:
                raise ValueError("cannot read frame")
            result = detector(image, imgsz=480, conf=0.35, device="cpu", verbose=False)[0]
            labels = [result.names[int(c)] for c in result.boxes.cls.tolist()]
            frames.append([x for x in labels if x in LABELS or x == "person"])
            if previews:
                previews.mkdir(exist_ok=True, parents=True)
                if not cv2.imwrite(str(previews / f"frame-{index}.jpg"), result.plot()):
                    raise OSError("preview write failed")
    finally:
        cap.release()
    return frames


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--video", type=Path, required=True)
    p.add_argument("--yolo", type=Path, required=True)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument("--audio", type=Path)
    group.add_argument("--text")
    p.add_argument("--whisper", type=Path)
    p.add_argument("--language", choices=["ko", "en"], default="ko")
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--end", type=int)
    p.add_argument("--samples", type=int, default=5)
    p.add_argument("--previews", type=Path)
    backend = p.add_mutually_exclusive_group()
    backend.add_argument("--colab", dest="colab", action="store_true",
                         help="Use a disposable Colab CPU job (default)")
    backend.add_argument("--offline", dest="colab", action="store_false",
                         help="Local checks only, no Colab session")
    p.set_defaults(colab=True)
    a = p.parse_args()
    try:
        if a.audio and not a.whisper:
            raise ValueError("provide local Whisper weights")
        for path in (a.video, a.yolo, a.audio, a.whisper):
            if path is not None and not path.is_file():
                raise FileNotFoundError(path)
        text = listen(a.audio, a.whisper, a.language) if a.audio else a.text
        data = dict(target=target_for(text), frames=scan(
            a.video, a.yolo, a.start, a.end, a.samples, a.previews))
        backend = "offline"
        if a.colab and data["target"] is not None:
            from colab_job import run
            result = run(data)
            backend = "colab"
        else:
            result = decide(data)
        print(json.dumps(dict(observation=data, decision=result, backend=backend), ensure_ascii=False))
    except Exception as exc:
        print(json.dumps(dict(decision=dict(mode="SIM_ONLY", action="HOLD",
                                            reason=type(exc).__name__))))
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
