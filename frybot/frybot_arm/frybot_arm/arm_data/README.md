# arm_data: 팔별 카메라 보정 자료

[신규 2026-12-18] 손목 카메라 비전(`arm_vision.py`)과 카메라 송신기(`arm_camera_sender.py`)는 팔 공용이다. 보정값은 팔마다 달라서 팔 이름 폴더에 따로 둔다.

| 폴더 | 팔 | 쓰는 곳 |
|---|---|---|
| `jetcobot_aa1f/` | aa1f 접시 이송 팔 | 접시 옮기기 `MOTION_TRANSFER_PLATE`(`aa1f_motions.transfer_plate`, 단계는 `aa1f_transfer.py`). 설명은 폴더 안 `README.md` |
| `cook_arm_a/` (예정) | aa85 조리 팔 A | aa85 비전 |

- 폴더마다 `calib.json`을 둔다. 맨 위 `"arm"`이 폴더 이름과 같아야 한다(`arm_vision.calib`가 검사한다).
- `"camera"`에는 송신기 설정(장치, 주소, 포트)을 둔다.
- 같은 폴더의 사진은 `arm_vision.data_file(팔 이름, 파일 이름)`으로 읽는다.
- 설치 목록은 `setup.py`의 `package_data`에 있는 `arm_data/*/*`다.
