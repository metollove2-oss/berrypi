# 주행·학습 문서

현재 사용하는 파이·아두이노 문서를 이 폴더에서 관리합니다. 경로는 별도 설명이 없으면 저장소 루트 기준이며, ~/berrypi는 실제 저장소 위치로 바꾸세요.

| 문서 | 내용 |
| --- | --- |
| [아두이노·모터 실습](arduino.md) | 스케치 선택, 배선, 보정, 통신 검사 |
| [OpenCV 주행](cv_lab.md) | 실행, 튜닝, 충돌 방지, 녹화 |
| [딥러닝 학습·주행](dl_lab.md) | Colab 학습, 모델 배치, ONNX 주행 |
| [데이터 수집·정리](data_tools.md) | 자동·수동 수집, 라벨 수정, 내보내기 |

## 공통 준비 (Raspberry Pi)

처음 설치할 때:

```bash
sudo apt update
sudo apt install -y git python3-venv python3-picamera2 python3-opencv python3-numpy python3-flask python3-serial
cd ~
git clone https://github.com/metollove2-oss/berrypi.git
cd ~/berrypi
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python3 -c "import cv2, numpy, flask, serial, picamera2; print('OK')"
```

새 터미널마다 `source ~/berrypi/.venv/bin/activate`를 실행합니다. 기존 실습별 가상환경이 있다면 그대로 활성화해도 됩니다. PC에서 데이터 정리 도구만 사용할 때는 Flask가 필요합니다.

## 공통 문제 해결

| 증상 | 확인 |
| --- | --- |
| ModuleNotFoundError | 가상환경 활성화, --system-site-packages 설정 |
| 카메라 Device or resource busy | 다른 카메라 프로그램 종료 |
| 아두이노 연결 실패 | USB, 시리얼 모니터 종료, `ls /dev/ttyACM*` |
| /dev/ttyACM0 권한 오류 | `sudo usermod -aG dialout $USER` 후 재로그인 |
| 포트 8000 사용 중 | 다른 주행·수집 프로그램 종료 |

카메라와 시리얼 포트는 한 프로그램에서 사용하고, 초기 모터 시험은 바퀴를 띄운 상태에서 진행합니다.
