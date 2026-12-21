"""FryBot tabletop demo. Accept only scenes rendered by this simulator."""
import re
from PIL import Image, ImageDraw

COLORS = {"빨간": "#dc374d", "파란": "#2563eb"}
SLOTS = {"왼쪽": 120, "가운데": 360, "오른쪽": 600}
BLOCK = "#f59e0b"
SIZE = (720, 256)


def scene(objects, obstacle=False):
    image = Image.new("RGB", SIZE, "#0f2035")
    d = ImageDraw.Draw(image)
    for i, x in enumerate(SLOTS.values()):
        d.rounded_rectangle((x-106, 20, x+106, 235), 16, fill="#203951")
        d.text((x-12, 38), f"0{i+1}", fill="#b5cee0")
        d.ellipse((x-65, 74, x+65, 204), outline="#466580", width=2)
        color = objects.get(list(SLOTS)[i])
        if color:
            d.rounded_rectangle((x-40, 99, x+40, 179), 10, fill=COLORS[color])
    if obstacle:
        d.rounded_rectangle((222, 60, 258, 213), 6, fill=BLOCK)
    return image


def observe(image):
    if image.mode != "RGB" or image.size != SIZE:
        return None
    pixels = image.load()
    palette = {Image.new("RGB", (1, 1), c).getpixel((0, 0)): k for k, c in COLORS.items()}
    objects = {slot: palette[pixels[x, 139]] for slot, x in SLOTS.items()
               if pixels[x, 139] in palette}
    # Exact match rejects unknown objects, partial occlusions and real camera frames.
    if image.tobytes() != scene(objects).tobytes():
        return None
    return objects


def propose(image, instruction):
    def hold(reason):
        return {"mode": "SIM_ONLY", "action": "HOLD", "reason": reason}

    objects = observe(image)
    if objects is None:
        return hold("장애물 또는 인식할 수 없는 장면")
    match = re.fullmatch(
        r"(?:(왼쪽|가운데|오른쪽)(?:에 있는)? )?(빨간|파란) 블록(?:을)? "
        r"(왼쪽|가운데|오른쪽)(?:으로|로) (?:옮겨|이동해) ?줘[.!]?",
        " ".join(instruction.split()))
    if not match:
        return hold("지시를 해석할 수 없음")
    source, color, target = match.groups()
    hits = [s for s, c in objects.items() if c == color and (not source or source == s)]
    if len(hits) != 1:
        return hold("대상이 없거나 여러 개임")
    if target in objects:
        return hold("목적지가 이미 차 있음")
    if any(min(SLOTS[hits[0]], SLOTS[target]) < SLOTS[s] <
           max(SLOTS[hits[0]], SLOTS[target]) for s in objects):
        return hold("중간 칸에 물체가 있음")
    return {"mode": "SIM_ONLY", "action": "PICK_PLACE", "color": color,
            "source": hits[0], "target": target}


def preview(image, instruction):
    decision = propose(image, instruction)
    if decision["action"] == "HOLD":
        return decision, image.copy()
    objects = observe(image)
    objects[decision["target"]] = objects.pop(decision["source"])
    return decision, scene(objects)


if __name__ == "__main__":
    for blocked in (False, True):
        before = scene({"왼쪽": "빨간"}, blocked)
        result, after = preview(before, "왼쪽 빨간 블록을 오른쪽으로 옮겨줘")
        print(result)
