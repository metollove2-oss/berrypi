# 자율주행 아두이노 자동차

Arduino와 Raspberry Pi를 이용한 모터 실습, OpenCV 주행, 딥러닝 주행 프로젝트입니다.

## 디렉터리 구조

```text
src/
  arduino/                 # Arduino IDE로 업로드하는 스케치
    motor_serial/          # cv_lab, dl_lab, data_tools 공통 기본 스케치
    motor_serial_berrypi/   # 베리파이용 모터 스케치
    motor_safety_berrypi/   # 초음파·부저 충돌 방지 스케치
    motor_lab/             # 모터 제어 실습
    motor_lab_v2/          # 모터 실습 변형
  pi/                      # 파이 측 Python 코드
    cv_lab/                # OpenCV 자율주행·검사 코드
    dl_lab/                # 딥러닝 주행·모델·학습 노트북
    data_tools/            # 자동/수동 운전 데이터 수집·정리
    motor_lab/             # 모터 통신 실습·검사 코드
    backup_ext/            # 기존 확장 코드와 검사 코드
    reference/             # 기존 참고용 Python 코드
    recovery.py            # 공통 탈선 복귀
    fork.py                # 공통 갈림길 선택 (웹에서 왼쪽/오른쪽)
    grid_nav.py            # 트랙 최단 시간 경로 주행 · 색 마커 (cv_lab)
    speed_lcd.py           # 공통 LCD 출력
    check_recovery.py
    check_fork.py
    check_grid.py
    check_lcd.py
  rc-car/                  # 현재 주행·ONNX 학습과 독립적인 기존 프로젝트
    arduino/firmware/      # 기존 통합 프로젝트 펌웨어
    pi/                    # 파이용 통합 프로젝트 초안
    common/                # PilotNet 전처리
    train/                 # PC/Colab PilotNet 학습
    docs/                  # 설계·통신 규약·실험 기록
```

파일명 충돌과 실습별 의존성을 피하기 위해 파이 코드의 하위 폴더를 유지합니다. `src/rc-car`의 주행·수집 코드는 TODO가 남아 있는 초안입니다.

## 파이에서 실행

저장소 루트에서 필요한 프로그램의 폴더로 이동한 뒤 실행합니다. Raspberry Pi의 패키지 설치와 가상환경 설정은 [공통 준비](docs/README.md)를 참고하세요.

| 용도 | 저장소 루트 기준 명령 |
| --- | --- |
| OpenCV 자율주행 | `cd src/pi/cv_lab && python3 cv_lab.py` |
| 딥러닝 주행 (합성 모델) | `cd src/pi/dl_lab && python3 dl_lab.py --model models_synth/line_model.onnx` |
| 학습한 모델로 주행 | `cd src/pi/dl_lab && python3 dl_lab.py` |
| 자율주행 데이터 수집 | `cd src/pi/data_tools && python3 collect_cv.py` |
| 수동 운전 데이터 수집 | `cd src/pi/data_tools && python3 collect_manual.py` |
| 데이터 정리 | `cd src/pi/data_tools && python3 dataset_tool.py` |
| 모터 실습 | `cd src/pi/motor_lab && python3 motor_lab.py` |

공통 보정값 `motor_trim.json`, 복귀 설정 `recovery.json`, 갈림길 설정 `fork.json`은 이제 `src/pi/`에 저장됩니다. 모델과 수집 데이터는 각 프로그램 폴더 안의 기존 상대 구조를 유지합니다. 다른 장치에 기존 데이터·가상환경·설정이 있다면 데이터와 모델은 대응하는 새 폴더로, 루트의 두 설정 파일은 `src/pi/`로 옮기고 가상환경은 새 경로에서 다시 생성하세요.

## 상세 안내

[문서 모음·공통 설치](docs/README.md)

- [OpenCV 주행](docs/cv_lab.md)
- [트랙 경로 주행 (최단 시간)](docs/grid.md)
- [딥러닝 주행](docs/dl_lab.md)
- [데이터 수집 및 정리](docs/data_tools.md)
- [모터 실습](docs/arduino.md)
- [아두이노 스케치 선택](docs/arduino.md)
- [통합 프로젝트 및 학습](src/rc-car/README.md)

## 정리 기록 (2026-12-04)

- 중복 저장소 `berrypi/`의 작업 파일 71개가 기존 루트와 동일함을 확인하고 Git 이력과 함께 `.local-archive/berrypi/`에 로컬 보관했습니다. 리팩토링 이전 원본이며 현재 실행용 코드가 아닙니다.
- Python 캐시 6개를 삭제하고 캐시·가상환경·로컬 보관 폴더를 Git에서 제외했습니다.
- 파이 측 코드를 `src/pi/`, 아두이노 스케치를 `src/arduino/`로 이동했습니다. 내용이 같은 기본 `motor_serial.ino` 3개는 한 스케치로 통합했습니다.
- 현재 주행·ONNX 학습에서 사용하지 않는 기존 `rc-car` 파일들은 원래 내부 구조로 `src/rc-car/`에 다시 모았습니다.
- ZIP 파일은 이전 디렉터리 구조이므로 현재 소스 위에 풀어쓰지 마세요.
