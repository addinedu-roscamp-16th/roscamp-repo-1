"""시험용 pinkylib 대역: 장마다 내용이 다른 화면과 마커 검출기.

[수정 2026-12-16] 작업 지시 64: 신규. 한 장의 모든 화소가 같은 값(장 번호)
이라, 두 장이 섞인 화면은 화소 값이 갈려 바로 드러난다.
FAKE_CAMERA_PERIOD 는 장 사이 시간(초, 기본 0.033). FAKE_CAMERA_MARKER 에
번호를 주면 그 AprilTag 36h11 을 화면 가운데에 그린다.
"""
import os
import time

import cv2
import numpy as np


class _NoMarkers:
    """마커를 찾지 못하는 검출기 대역(cv2 에 ArucoDetector 가 없을 때)."""

    def __init__(self, *args) -> None:
        """인자는 쓰지 않음."""

    def detectMarkers(self, gray) -> tuple:  # noqa: N802
        """빈 검출 결과."""
        return [], None, []


if not hasattr(cv2.aruco, 'ArucoDetector'):
    cv2.aruco.ArucoDetector = _NoMarkers
    cv2.aruco.DetectorParameters = _NoMarkers


class Camera:
    """장 번호로 칠한 화면을 주는 카메라 대역."""

    def start(self, width: int, height: int) -> None:
        """화면 크기를 정한다."""
        self._shape, self._n = (height, width, 3), 0

    def get_frame(self) -> np.ndarray:
        """다음 장. 실제 pinkylib 처럼 매번 새 배열."""
        time.sleep(float(os.environ.get('FAKE_CAMERA_PERIOD', '0.033')))
        self._n += 1
        frame = np.empty(self._shape, np.uint8)
        frame[:] = (self._n % 256, self._n // 256 % 256, 255 - self._n % 256)
        marker = os.environ.get('FAKE_CAMERA_MARKER')
        if marker:
            tag = cv2.aruco.generateImageMarker(
                cv2.aruco.getPredefinedDictionary(
                    cv2.aruco.DICT_APRILTAG_36h11), int(marker), 80)
            frame[180:300, 260:380] = 255
            frame[200:280, 280:360] = tag[:, :, None]
        return frame

    def close(self) -> None:
        """닫았음을 알린다(시험이 출력으로 확인)."""
        print('fake camera closed', flush=True)
