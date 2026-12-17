"""로봇 LCD 에 표정을 한 번 재생하거나 그림 한 장을 고정한다.

[수정 2026-12-16] 작업 지시 63: 신규. pinky_emotion 의 emotion_server 는
화면이 바뀌지 않아도 0.1초마다 그려 코어 하나의 절반을 썼다. 여기서는
재생하는 동안만 타이머를 돌리고, 고정 그림은 한 번만 보내며, 보일 것이
없으면 화면을 지우고 백라이트를 끈다. LCD 는 이 프로그램만 쓴다.
"""
from pathlib import Path

FRAME_SEC = 0.1


class LcdScreen:
    """LCD 한 개의 재생·고정·꺼짐. LCD 를 못 쓰면 아무 일도 하지 않는다."""

    def __init__(self, node, image_dir: Path,
                 timed: dict[str, float] | None = None):
        """그림을 읽고 LCD 를 열어 꺼 둔다.

        Args:
            node: 타이머와 로그를 쓸 rclpy 노드.
            image_dir: 320x240 그림 폴더(표정 *.gif, 고정 그림 *.png).
            timed: 정한 시간만 보일 그림(*.png 이름 -> 초). 표정처럼 한 번
                재생하는 것으로 다룬다.
        """
        self.log = node.get_logger()
        self.lcd = None
        self.gpio = self.pin = None  # 백라이트 핀
        self.lit = False  # 백라이트가 켜져 있는지
        self.still = None  # 지금 고정된 그림 이름
        self.playing = None  # 재생 중인 표정의 프레임 목록
        self.index = 0
        self.after = None  # 재생이 끝나면 고정할 그림 이름
        self.waiting = None  # 재생이 끝나면 보일 마지막 요청
        self.timer = node.create_timer(FRAME_SEC, self.on_timer)
        self.timer.cancel()
        # 넓게 받는 이유: LCD 모듈 없음(PC), GPIO·SPI 권한, 그림 오류가
        # 저마다 다른 예외를 내고, LCD 때문에 LED 까지 멈추면 안 됨
        try:
            self.clips, self.stills = _load(image_dir)
            # [수정 2026-12-16] 작업 지시 66: 같은 장을 시간만큼 되풀이한
            # 표정으로 만듦. 한 번만 보내고 시간이 되면 스스로 다음으로 감
            for name, sec in (timed or {}).items():
                self.clips[name] = ([self.stills[name]]
                                    * max(1, round(sec / FRAME_SEC)))
            from pinky_emotion import pinky_lcd
            self.gpio, self.pin = pinky_lcd.GPIO, pinky_lcd.BL_PIN
            self.lcd = pinky_lcd.LCD()
            # [수정 2026-12-16] 작업 지시 65, T-126: 로봇의 PWM 은 소프트웨어
            # 라 꺼 둬도 초당 1000번 깨어나 CPU 6.5 % 를 씀. 100 %·0 % 만
            # 쓰므로 멈추고 핀을 직접 바꿈(멈춘 뒤 set_backlight 는 안 들음)
            self.lcd.bl.stop()
            self._light(False)  # LCD() 가 화면은 이미 지움
        except Exception as exc:  # noqa: BLE001
            self._fail(exc)

    def show(self, clip: str | None, still: str | None,
             now: bool = False) -> None:
        """표정을 한 번 재생한 뒤 그림을 고정하거나 끈다.

        재생 중이면 끝날 때까지 미루고 마지막 요청만 남긴다.

        Args:
            clip: 한 번 재생할 표정 이름. None 이면 재생하지 않음.
            still: 이어서 고정할 그림 이름. None 이면 끔.
            now: True 면 재생 중이어도 바로 바꿈.
        """
        if self.lcd is None:
            return
        if self.playing and not now:
            self.waiting = (clip, still)
            return
        self._guard(self._start, clip, still)

    def on_timer(self) -> None:
        """다음 장을 그린다. 다 그렸으면 타이머를 멈추고 다음 화면으로."""
        if self.lcd is not None and self.playing:
            self._guard(self._next)

    def close(self) -> None:
        """화면을 끄고 LCD 를 놓는다."""
        self.timer.cancel()
        if self.lcd is not None:
            self._guard(self._off)
        if self.lcd is not None:
            self._guard(self.lcd.close)
            self.lcd = None

    def _start(self, clip, still) -> None:
        self.timer.cancel()
        self.waiting = self.playing = None
        if not clip:
            self._settle(still)
            return
        self.playing, self.index = self.clips[clip], 0
        self.after, self.still = still, None
        self._draw(self.playing[0])
        self.timer.reset()

    def _next(self) -> None:
        self.index += 1
        if self.index < len(self.playing):
            # 앞 장과 같은 그림이면 보내지 않음
            if self.playing[self.index] is not self.playing[self.index - 1]:
                self._draw(self.playing[self.index])
            return
        self._start(*(self.waiting or (None, self.after)))

    def _settle(self, still) -> None:
        if still is None:
            self._off()
        elif still != self.still:  # 이미 떠 있으면 다시 보내지 않음
            self._draw(self.stills[still])
            self.still = still

    def _draw(self, image) -> None:
        self.lcd.img_show(image)
        if not self.lit:  # 그린 뒤에 켜서 앞 화면이 비치지 않게 함
            self._light(True)
            self.lit = True

    def _off(self) -> None:
        self.still = None
        if self.lit:
            self._light(False)
            self.lcd.clear()
            self.lit = False

    def _light(self, on: bool) -> None:
        self.gpio.output(self.pin, self.gpio.HIGH if on else self.gpio.LOW)

    def _guard(self, func, *args) -> None:
        # 넓게 받는 이유는 __init__ 과 같음(실행 중 SPI·GPIO 오류)
        try:
            func(*args)
        except Exception as exc:  # noqa: BLE001
            self._fail(exc)

    def _fail(self, exc) -> None:
        self.timer.cancel()
        lcd, self.lcd = self.lcd, None
        self.playing = self.waiting = None
        # 켜진 채 남지 않게 백라이트(SPI 와 다른 핀)만 한 번 꺼 봄. 이것도
        # 실패할 수 있고 예외 종류를 정할 수 없어 넓게 받음
        if lcd is not None:
            try:
                self._light(False)
            except Exception as off:  # noqa: BLE001
                self.log.warning(f'LCD 백라이트를 끄지 못함: {off}')
        self.log.warning(f'LCD 를 쓰지 않음(LED 는 계속): '
                         f'{type(exc).__name__}: {exc}')


def _load(image_dir: Path) -> tuple[dict, dict]:
    """표정(이름 -> 프레임 목록)과 고정 그림(이름 -> 그림)을 읽는다."""
    from PIL import Image
    from PIL import ImageSequence
    clips, stills = {}, {}
    for path in image_dir.glob('*.gif'):
        clip = clips[path.stem] = []
        with Image.open(path) as gif:
            # GIF 는 이어진 같은 장을 하나로 합치고 시간을 늘려 저장하므로
            # 그 시간만큼 같은 그림을 되풀이해 원래 장수로 되돌림
            for frame in ImageSequence.Iterator(gif):
                count = round(frame.info['duration'] / 1000 / FRAME_SEC)
                clip += [frame.convert('RGB')] * max(1, count)
    for path in image_dir.glob('*.png'):
        with Image.open(path) as image:
            stills[path.stem] = image.convert('RGB')
    return clips, stills
