# 베리파이 RC카 — 라즈베리파이 + 아두이노 라인트레이싱 자율주행

임베디드시스템설계 팀 프로젝트

## 팀원 및 역할 분담

박노현 : 라즈베리파이 소프트웨어: OpenCV 주행 튜닝, 충돌 방지 감속 및 정지 로직, 색 표지 정지, 탈선 복귀, 웹 화면 매개변수 조절, 데이터 수집 및 딥러닝 주행 연동, 검사 코드 작성

정민재 : RC카 하드웨어 제작과 아두이노: 차체 조립 및 배선, 모터 드라이버(L9110S) 제어, 초음파 센서 측정 및 비상 정지, 경고음 펌웨어. 트랙 주행 테스트와 오류 원인 분석, 발표 자료(PPT) 제작과 발표

## 프로젝트 개요

라즈베리파이 카메라로 바닥의 검은 선을 보고 따라가는 RC카입니다. 파이가 카메라 화면을 분석해 좌우 바퀴 세기를 정하고, 아두이노가 모터를 돌리면서 초음파 센서로 앞을 감시합니다. 선 따라가기는 OpenCV 방식과 딥러닝(CNN) 방식 두 가지로 만들었고, 주행 설정은 웹 화면에서 주행 중에 바꿀 수 있습니다.

### 주요 기능

| 기능 | 설명 | 위치 |
| --- | --- | --- |
| OpenCV 주행 | 흑백 이진화로 선 위치를 찾고 PD 제어로 조향 | `src/pi/cv_lab` |
| 딥러닝 주행 | 카메라 화면 → CNN(ONNX) → 왼쪽 · 직진 · 오른쪽 3분류로 조향, 선을 잠깐 놓치면 하던 조향 유지 | `src/pi/dl_lab` |
| 충돌 방지 | 초음파 거리 25 cm 이하 감속, 15 cm 미만 정지 (파이 정지 명령 + 아두이노가 파이 명령과 상관없이 정지), 18 cm 넘게 멀어지면 재출발 | `src/arduino/motor_safety_berrypi` |
| 경고음 · 화면 경고 | 거리 구간별 부저 소리, 웹 화면 경고 띠 | 아두이노 + 웹 |
| 색 표지 정지 | 핑크 = 정지(도착), 하늘색 = 5초 멈춘 뒤 출발 | `src/pi/color_stop.py` |
| 탈선 복귀 | 선을 놓치면 정해진 각도 · 길이로 후진해 다시 찾음 | `src/pi/recovery.py` |
| 직진 보정 | 좌우 모터 차이(trim)와 카메라 중심을 웹에서 보정 | 웹 화면 |
| 데이터 수집 · 학습 | 자동 · 수동 운전 녹화, 라벨 정리, Colab 학습 → ONNX 변환 | `src/pi/data_tools`, `src/pi/dl_lab` |
| 웹 화면 | 카메라 · 이진화 화면, 출발/정지, 매개변수 슬라이더 (자동 저장) | 각 프로그램 `:8000` |

## 시스템 구성도

### 하드웨어

```mermaid
flowchart LR
  CAM[Pi Camera<br>IMX219] -->|CSI| PI[Raspberry Pi 5]
  PI <-->|USB 시리얼<br>115200bps| UNO[Arduino Uno]
  UNO -->|PWM D3 D11 / D9 D10| DRV[L9110S 모터 드라이버]
  DRV --> ML[왼쪽 모터]
  DRV --> MR[오른쪽 모터]
  US[HC-SR04 초음파] -->|Trig D7 · Echo D8| UNO
  UNO -->|D4| BZ[능동 부저]
  PC[PC · 폰 브라우저] <-->|Wi-Fi :8000| PI
```

### 소프트웨어

```mermaid
flowchart TB
  subgraph Pi[Raspberry Pi — Python]
    C[카메라 320x240] --> M[이진화 · 관심 영역]
    M --> L{주행 방식}
    L -->|cv_lab| PD[선 위치 → PD 조향]
    L -->|dl_lab| NN[CNN ONNX → 조향]
    C --> CS[색 표지 정지<br>color_stop]
    PD --> MIX[좌우 바퀴 세기 계산]
    NN --> MIX
    CS --> MIX
    D[초음파 거리] --> SAFE[감속 · 정지 판단]
    SAFE --> MIX
    MIX --> REC[탈선 복귀<br>recovery]
    W[Flask 웹 화면] <--> MIX
  end
  subgraph Uno[Arduino Uno — C++]
    CMD[명령 해석<br>M · TH · ARM] --> PWM[모터 PWM]
    SR[초음파 측정 60 ms] --> EM[비상 정지 15 cm]
    SR --> BEEP[경고음]
    EM --> PWM
  end
  REC -->|M,좌,우| CMD
  SR -->|R,거리mm · E,1/0| D
```

통신 규약 (USB 시리얼 115200bps, 한 줄씩)

| 방향 | 메시지 | 뜻 |
| --- | --- | --- |
| 파이 → 아두이노 | `M,<좌>,<우>` | 바퀴 세기 −255~255, 0.5초 안 오면 정지 |
| 파이 → 아두이노 | `TH,<주의>,<위험>,<비상>` | 충돌 방지 구간 거리 (mm) |
| 파이 → 아두이노 | `ARM,0/1` · `MUTE` · `S` · `PING` | 경고음 켜기 · 끄기 · 즉시 정지 · 연결 확인 |
| 아두이노 → 파이 | `READY` · `R,<mm>` · `E,1/0` | 부팅 · 거리(100 ms마다) · 비상 정지 시작/해제 |

## 빌드 · 실행 방법

### 1. 아두이노

Arduino IDE로 `src/arduino/motor_safety_berrypi/motor_safety_berrypi.ino`를 Uno에 업로드합니다.

### 2. 라즈베리파이 준비 (처음 한 번)

```bash
sudo apt update
sudo apt install -y git python3-venv python3-picamera2 python3-opencv python3-numpy python3-flask python3-serial
git clone https://github.com/metollove2-oss/berrypi.git ~/berrypi
cd ~/berrypi
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
```

### 3. 검사 (카메라 · 모터 없이)

```bash
cd ~/berrypi/src/pi/cv_lab && python3 check_cv.py && python3 check_safety.py
cd ~/berrypi/src/pi && python3 check_color.py && python3 check_recovery.py
```

### 4. 주행

새 터미널마다 `source ~/berrypi/.venv/bin/activate`를 먼저 실행합니다. 명령은 저장소 루트(`~/berrypi`) 기준입니다.

| 용도 | 명령 |
| --- | --- |
| OpenCV 자율주행 | `cd src/pi/cv_lab && python3 cv_lab.py` |
| 딥러닝 주행 (합성 모델) | `cd src/pi/dl_lab && python3 dl_lab.py --model models_synth/line_model.onnx` |
| 학습한 모델로 주행 | `cd src/pi/dl_lab && python3 dl_lab.py` |
| 자율주행 데이터 수집 | `cd src/pi/data_tools && python3 collect_cv.py` |
| 수동 운전 데이터 수집 | `cd src/pi/data_tools && python3 collect_manual.py` |
| 데이터 정리 | `cd src/pi/data_tools && python3 dataset_tool.py` |
| 모터 실습 | `cd src/pi/motor_lab && python3 motor_lab.py` |

실행 후 PC나 폰 브라우저에서 `http://<파이 IP>:8000`에 접속해 '출발'(Space)을 누릅니다. 파이 IP는 `hostname -I`로 확인하고, 종료는 터미널에서 Ctrl+C입니다.

## 시연 영상

https://drive.google.com/drive/folders/1wC1vWgKLC_GauKzYFh9kt7xR7CgPs7Qu?usp=drive_link

