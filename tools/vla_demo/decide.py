"""Fixed vocabulary for recorded-video previews. No coordinates or robot commands."""
import json
import re

WORDS = {"컵": "cup", "그릇": "bowl", "숟가락": "spoon", "포크": "fork",
         "휴대폰": "cell phone", "휴대전화": "cell phone"}
LABELS = frozenset(WORDS.values())


def target_for(text):
    text = " ".join(text.lower().split()).rstrip(".!?")
    match = re.fullmatch(r"(컵|그릇|숟가락|포크|휴대폰|휴대전화)(?:을|를)? 찾아 ?(?:줘|주세요)", text)
    if match:
        return WORDS[match[1]]
    return next((label for label in LABELS if text == "find the " + label), None)


def decide(data):
    def hold(reason):
        return dict(mode="SIM_ONLY", action="HOLD", reason=reason)

    if not isinstance(data, dict) or set(data) != {"target", "frames"}:
        return hold("invalid_input")
    target, frames = data["target"], data["frames"]
    if not isinstance(target, str) or target not in LABELS:
        return hold("unsupported_instruction")
    if not isinstance(frames, list) or not 3 <= len(frames) <= 24:
        return hold("insufficient_frames")
    for frame in frames:
        if (not isinstance(frame, list) or len(frame) > 100 or
                not all(isinstance(x, str) and x in LABELS | {"person"} for x in frame)):
            return hold("invalid_frame")
    if any("person" in frame for frame in frames):
        return hold("person_detected")
    if any(frame.count(target) != 1 for frame in frames):
        return hold("missing_or_ambiguous")
    return dict(mode="SIM_ONLY", action="SHOW_TARGET", target=target)


if __name__ == "__main__":
    import sys
    print("FRYBOT_RESULT=" + json.dumps(decide(json.loads(sys.argv[1])), separators=(",", ":")))
