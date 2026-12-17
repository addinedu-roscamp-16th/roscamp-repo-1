"""LCD 그림(happy.gif, guide_follow.png, guide_arrive.png)을 PC 에서 만든다.

[수정 2026-12-16] 작업 지시 63: 신규. 로봇에서 매번 1000x750 을 줄이거나
한글 글꼴을 쓰지 않게 LCD 크기(가로로 본 320x240)로 미리 만들어 둔다.
설치되지 않으며, 그림이나 문구를 바꿀 때만 손으로 돌린다:

    python3 src/frybot/frybot_voice/lcd/make_images.py

필요: src/pinky_pro/pinky_emotion, Noto Sans CJK Bold(fonts-noto-cjk).
"""
from pathlib import Path

from PIL import Image
from PIL import ImageDraw
from PIL import ImageFont
from PIL import ImageSequence

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[2] / 'pinky_pro/pinky_emotion/emotion/happy.gif'
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
SIZE = (320, 240)
FRAME_SKIP = 2  # emotion_server 의 load_frame_skip 과 같음
FRAME_MS = 100  # robot_expression 의 재생 주기와 같음
# [수정 2026-12-16] 작업 지시 66: 자리 도착 문구 추가(파일 이름 -> 두 줄)
TEXTS = {'guide_follow': ('저를', '따라와주세요!'),
         'guide_arrive': ('좋은 시간', '보내세요!')}
MARGIN = 8  # 좌우 여백(픽셀)


def make_happy() -> int:
    """happy.gif 를 2장마다 1장, LCD 크기로 줄여 저장하고 장수를 준다."""
    with Image.open(SOURCE) as gif:
        frames = [f.convert('RGB').resize(SIZE, Image.LANCZOS)
                  for i, f in enumerate(ImageSequence.Iterator(gif))
                  if i % FRAME_SKIP == 0]
    frames[0].save(HERE / 'happy.gif', save_all=True,
                   append_images=frames[1:], duration=FRAME_MS, loop=0)
    return len(frames)


def make_text(name: str, lines: tuple[str, str]) -> None:
    """안내 문구를 화면 너비에 꽉 차는 글자 크기로 그려 저장한다.

    Args:
        name: 저장할 파일 이름(확장자 없이).
        lines: 문구 두 줄.
    """
    size = 10
    while True:
        font = ImageFont.truetype(FONT, size + 1, index=1)  # 1 = KR
        if max(font.getlength(x) for x in lines) > SIZE[0] - 2 * MARGIN:
            break
        size += 1
    font = ImageFont.truetype(FONT, size, index=1)
    image = Image.new('RGB', SIZE, 'black')
    ImageDraw.Draw(image).multiline_text(
        (SIZE[0] / 2, SIZE[1] / 2), '\n'.join(lines), font=font,
        fill='white', anchor='mm', align='center', spacing=size // 4)
    image.save(HERE / f'{name}.png', optimize=True)


if __name__ == '__main__':
    print('happy', make_happy(), '장')
    for item in TEXTS.items():
        make_text(*item)
