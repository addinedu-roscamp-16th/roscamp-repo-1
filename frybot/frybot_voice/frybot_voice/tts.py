# Korean text-to-speech in Python.
# Synthesis: edge-tts ko-KR-SunHiNeural (young female, needs internet); falls back to gTTS. Cached per sentence as mp3.
# Playback: pw-play / paplay (PipeWire / PulseAudio).
# Usage as a script:  python3 -m frybot_voice.tts "문장" [--no-play]
import argparse
import glob
import hashlib
import os
import shutil
import subprocess
import sys

DEFAULT_VENV = os.path.expanduser('~/addinedu/tools/tts_venv')
DEFAULT_CACHE = os.path.expanduser('~/.cache/frybot_voice')


VOICE = 'ko-KR-SunHiNeural'


def _add_venv(venv=DEFAULT_VENV):
    for site in glob.glob(os.path.join(venv, 'lib', 'python3*', 'site-packages')):
        if site not in sys.path:
            sys.path.append(site)


def _edge_tts_save(text, path, voice=VOICE):
    _add_venv()
    import asyncio
    import edge_tts
    asyncio.run(edge_tts.Communicate(text, voice).save(path))


def _import_gtts(venv=DEFAULT_VENV):
    # ROS nodes run on system python; gTTS lives in a separate venv (PEP 668 blocks system pip)
    try:
        from gtts import gTTS
    except ImportError:
        for site in glob.glob(os.path.join(venv, 'lib', 'python3*', 'site-packages')):
            if site not in sys.path:
                sys.path.append(site)
        from gtts import gTTS
    return gTTS


class KoreanTTS:
    def __init__(self, lang='ko', cache_dir=DEFAULT_CACHE, venv=DEFAULT_VENV):
        self.lang = lang
        self.cache_dir = cache_dir
        os.makedirs(cache_dir, exist_ok=True)
        self.venv = venv
        self.player = shutil.which('pw-play') or shutil.which('paplay')

    def synth(self, text):
        """Return the mp3 path for text; download only if not cached."""
        key = hashlib.sha1(f'{VOICE}:{text}'.encode()).hexdigest()[:16]
        path = os.path.join(self.cache_dir, f'{key}.mp3')
        if not os.path.exists(path):
            tmp = path + '.part'
            try:
                _edge_tts_save(text, tmp)
            # [수정 2026-12-15] 작업 지시 59(R09-13): edge-tts 는 선택
            # 설치라 예외 종류를 정할 수 없음. 무엇이든 gTTS 로 넘어감
            except Exception:  # noqa: BLE001
                _import_gtts(self.venv)(text, lang=self.lang).save(tmp)  # fallback voice
            os.replace(tmp, path)  # never leave a half-written file in the cache
        return path

    def play(self, path, wait=False):
        if self.player is None:
            raise RuntimeError('no audio player (pw-play/paplay) found')
        proc = subprocess.Popen([self.player, path])
        if wait:
            proc.wait()
        return proc

    def speak(self, text, wait=False):
        return self.play(self.synth(text), wait=wait)


def main():
    ap = argparse.ArgumentParser(description='Korean TTS (gTTS + cache)')
    ap.add_argument('text')
    ap.add_argument('--no-play', action='store_true', help='only create the mp3')
    args = ap.parse_args()
    tts = KoreanTTS()
    path = tts.synth(args.text)
    print(path)
    if not args.no_play:
        tts.play(path, wait=True)


if __name__ == '__main__':
    main()
