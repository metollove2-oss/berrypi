#!/usr/bin/env python3
"""
dl_lab.py - 딥러닝 선 따라가기 실습: 학습한 모델로 달리기 [학생]

Colab에서 학습한 분류 모델(line_model.onnx)이 카메라 사진을 보고 왼쪽 / 직진 / 오른쪽을 고르면,
그 단계의 조향값으로 차를 움직인다. 선이 보이는지는 OpenCV(cv_lab의 C1 · C2)로 확인한다 = 하이브리드.

  [P1] to_blob()          카메라 사진 → 모델 입력 (Colab D1과 같은 전처리 + (1, 3, 66, 200) float32)
  [P2] choose_steering()  모델 출력(단계별 확률) → 조향값
  [P3] hybrid()           선이 보이면 모델, 잠깐 놓치면 하던 조향(HOLD), 계속 놓치면 정지
  [제공] C1 make_mask, C2 find_line_x (cv_lab 정답), 모델 불러오기 · 실행, 카메라, 웹 화면, 모터, 주행 반복
  [추가] 충돌 방지: 아두이노가 보내는 거리(R,<mm>)로 감속 · 정지 · 웹 화면 경고 (경고음은 아두이노, cv_lab과 같음)

준비 (Pi 5, 한 번만) - 자세한 내용은 ../../../docs/dl_lab.md:
  sudo apt install -y python3-venv python3-picamera2 python3-opencv python3-numpy python3-flask python3-serial
  python3 -m venv --system-site-packages venv      # dl_lab 폴더에서
  아두이노에는 ../../arduino/motor_serial/motor_serial.ino 업로드

실행 (Pi 5, 카메라 + 아두이노 USB + 모터 배터리):
  source venv/bin/activate
  python3 check_dl.py                                   # 먼저 카메라 · 모터 없이 P1 ~ P3 확인
  python3 dl_lab.py --model models_synth/line_model.onnx  # 합성 데이터로 미리 학습해 둔 모델
  python3 dl_lab.py                                     # Colab에서 받은 models/line_model.onnx
  브라우저: http://<Pi IP>:8000  →  '출발'
"""
import argparse
import glob
import json
import os
import threading
import time

import cv2
import numpy as np

# ================= 설정 =================
SIZE = (320, 240)          # 카메라 해상도 (가로, 세로) - 학습 데이터와 같아야 함
ROTATE_180 = True          # 카메라를 거꾸로 달았으면 True (화면이 뒤집혀 보이면 반대로)
PORT = 8000
CAM_STALL = 2.0            # [추가] 카메라가 이 시간(초) 넘게 사진을 안 주면 경고
SETTINGS = {               # 웹 화면 슬라이더로 바꾸는 값 (처음 값)
    "speed": 0.3,          # 속도 (처음엔 느리게)
    "thresh": 80,          # 선 확인용 (C1): 이보다 어두우면 선
    "roi_top": 0.45,       # 선 확인용 (C1): 위쪽에서 버리는 비율
    "look": 0.6,           # 선 확인용 (C2): 살펴볼 띠 위치
    "trim": 0.0,           # [추가] 직진 보정 (시작할 때 motor_trim.json 값으로 바뀜, cv_lab에서 맞춘 값)
    "turn": 1.0,           # [추가] 커브 세기 배율 (시작할 때 motor_trim.json 값으로 바뀜)
}
SLOWDOWN = 0.4             # 꺾을 때 속도 줄이기: 실제 속도 = 속도 × (1 − SLOWDOWN × |조향|)
LOST_STOP = 6              # 선을 놓친 동안 이 프레임 수 전까지는 하던 조향 그대로 (HOLD),
                           # 이만큼 연속으로 못 찾으면 정지 (20fps에서 약 0.3초)
# [추가] 충돌 방지 (거리 단위 cm). 아두이노 경고음 구간과 같게 맞춘다 (시작할 때 TH 명령으로 보냄)
SAFETY = True              # False면 거리를 화면에만 보여 주고 감속 · 정지는 안 함
CAUTION_CM = 20            # 주의: 이보다 가까우면 감속 (20cm → 100%, 15cm → SLOW_MIN)
DANGER_CM = 15             # 위험: 이보다 가까우면 정지 (18cm 넘게 멀어지면 다시 출발)
EMERG_CM = 8               # 비상: 아두이노가 스스로 바퀴를 멈춤 (파이 명령과 상관없이)
HYST_CM = 3                # 구간에서 나올 때 여유 (경계에서 깜빡임 방지)
SLOW_MIN = 0.4             # 위험 경계 바로 앞에서의 속도 비율
SENSOR_STALE = 0.5         # 이 시간(초) 동안 거리 보고가 없으면 '센서 없음'


# [추가] 속도계 LCD (src/pi speed_lcd.py, 파이 UART에 연결한 Serial LCD 1602)
SPEED_LCD = True           # False면 LCD를 쓰지 않음


def open_speed_lcd():
    if not SPEED_LCD:
        return None
    try:
        import sys
        sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        import speed_lcd
        return speed_lcd.open_lcd()
    except Exception as e:
        print("속도계 LCD 사용 안 함:", e)
        return None


# [추가] 탈선 복귀 (src/pi recovery.py): 선을 계속 놓치면 정지 대신 후진해서 다시 찾기
def load_recovery():
    try:
        import sys
        sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        import recovery
        return recovery
    except Exception as e:
        print("탈선 복귀 사용 안 함 (recovery.py 없음):", e)
        return None


# [추가] 갈림길 선택 (src/pi fork.py): 웹에서 왼쪽 / 오른쪽을 골라 두면 갈림길에서 그쪽 선을 따라감
def load_fork():
    try:
        import sys
        sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        import fork
        return fork
    except Exception as e:
        print("갈림길 선택 사용 안 함 (fork.py 없음):", e)
        return None

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, "models", "line_model.onnx")


# ---------------------------------------------------------------------
# [제공] 선 확인용: cv_lab의 C1 · C2 정답
# ---------------------------------------------------------------------
def make_mask(bgr, roi_top, thresh):
    y0 = int(bgr.shape[0] * roi_top)
    gray = cv2.GaussianBlur(cv2.cvtColor(bgr[y0:], cv2.COLOR_BGR2GRAY), (5, 5), 0)
    _, mask = cv2.threshold(gray, int(thresh), 255, cv2.THRESH_BINARY_INV)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)), y0


def find_line_x(mask, look, band=0.16):
    h = mask.shape[0]
    b0 = int(np.clip(h * look - h * band / 2, 0, h - 2))
    b1 = int(np.clip(b0 + h * band, b0 + 2, h))
    cols = np.where((mask[b0:b1] > 0).sum(axis=0) >= max(2, (b1 - b0) // 4))[0]
    return None if len(cols) == 0 else float(cols.mean())


# =====================================================================
# [P1] 카메라 사진 → 모델 입력
#   1) Colab D1과 똑같이: 위쪽 crop_top_ratio 비율 자르기 → size(가로, 세로)로 줄이기 (cv2.INTER_AREA)
#   2) (세로, 가로, 3) → (3, 세로, 가로)  : transpose(2, 0, 1)   (색 채널을 맨 앞으로)
#   3) 맨 앞에 '사진 개수' 차원 추가 → (1, 3, 세로, 가로)  : [np.newaxis]
#   4) float32로  : .astype(np.float32)    값은 0 ~ 255 그대로 (−1 ~ 1 바꾸기는 모델 안에서 함)
#   예: (240, 320, 3) uint8, crop 0.4, size (200, 66) → (1, 3, 66, 200) float32
#   BGR 순서 그대로 (학습할 때도 cv2.imread의 BGR로 학습함)
# =====================================================================
def to_blob(bgr, crop_top_ratio, size):
    y = int(bgr.shape[0] * crop_top_ratio)                          # 위쪽 자르기
    small = cv2.resize(bgr[y:], size, interpolation=cv2.INTER_AREA)  # (66, 200, 3)
    return small.transpose(2, 0, 1)[np.newaxis].astype(np.float32)  # (1, 3, 66, 200), 0 ~ 255 그대로


# =====================================================================
# [P2] 모델 출력 → 조향값
#   probs: 단계별 확률 [왼쪽, 직진, 오른쪽]  (합 = 1, 모델이 softmax까지 해서 내보냄)
#   class_steering: 단계별 조향값 (model_config.json, 예: [-0.55, 0.0, 0.55])
#   가장 확률이 큰 단계를 고르고, 그 단계의 조향값을 씀
#   반환: (조향값 float, 고른 단계 번호 int, 그 확률 float)
#   예: probs [0.1, 0.2, 0.7] → (0.55, 2, 0.7)
# =====================================================================
def choose_steering(probs, class_steering):
    i = int(np.argmax(probs))
    return float(class_steering[i]), i, float(probs[i])


# =====================================================================
# [P3] 하이브리드: 모델 조향 + OpenCV 선 확인
#   model_steer: 이번 프레임 모델의 조향값,  line_x: C2 결과 (선이 없으면 None)
#   lost: 지금까지 연속으로 선을 놓친 프레임 수,  last_steer: 마지막으로 선을 보며 쓴 조향 (없으면 None)
#   반환: (steer, lost, last_steer, mode)
#     선이 보임            → (model_steer, 0, model_steer, "model")
#     안 보임: lost + 1 하고
#       last_steer가 있고 lost < LOST_STOP → (last_steer, lost, last_steer, "hold")   하던 대로
#       아니면                             → (None, lost, last_steer, "stop")         정지
#   (cv_lab 주행 반복의 HOLD와 같은 규칙. 왜? 모델은 선이 없는 사진을 배운 적이 없어 그때 출력을 믿을 수 없음)
# =====================================================================
def hybrid(model_steer, line_x, lost, last_steer):
    if line_x is not None:
        return model_steer, 0, model_steer, "model"
    lost += 1
    if last_steer is not None and lost < LOST_STOP:
        return last_steer, lost, last_steer, "hold"
    return None, lost, last_steer, "stop"


# ---------------------------------------------------------------------
# [제공] 모델 불러오기 · 실행 (Pi에는 PyTorch가 없어도 됨: OpenCV DNN으로 ONNX 실행)
# ---------------------------------------------------------------------
def load_model(model_path):
    cfg_path = os.path.join(os.path.dirname(model_path), "model_config.json")
    for p in (model_path, cfg_path):
        if not os.path.isfile(p):
            raise SystemExit(f"모델 파일이 없음: {p}\n  Colab 마지막 셀에서 받은 line_model.onnx, model_config.json을 "
                             f"models/ 에 넣거나, 합성 모델로 먼저: python3 dl_lab.py --model models_synth/line_model.onnx")
    with open(cfg_path, encoding="utf-8") as f:
        cfg = json.load(f)
    if cfg.get("model_type") != "classification":
        raise SystemExit("dl_lab은 분류 모델만 실행합니다 (model_config.json의 model_type)")
    return cv2.dnn.readNetFromONNX(model_path), cfg


def run_model(net, blob):
    net.setInput(blob)
    return np.ravel(net.forward())          # (1, 3) → [왼쪽, 직진, 오른쪽] 확률


# ---------------------------------------------------------------------
# [제공] 모터 (motor_lab과 같음)
# ---------------------------------------------------------------------
def mix(speed, steer):
    left, right = speed * (1 + steer), speed * (1 - steer)
    m = max(abs(left), abs(right), 1.0)
    return left / m, right / m


def to_command(left, right):
    l = int(round(max(-1.0, min(1.0, left)) * 255))
    r = int(round(max(-1.0, min(1.0, right)) * 255))
    return f"M,{l},{r}\n"


# ---------------------------------------------------------------------
# [추가] 직진 보정 (trim): 두 바퀴 세기가 달라 직선에서 한쪽으로 쏠리는 것을 바로잡는 조향 오프셋
#   모터 명령에만 더하고 라벨(학습 데이터)에는 넣지 않음. 웹 화면 trim 슬라이더로 맞추면
#   src/pi motor_trim.json에 저장 → cv_lab · data_tools · dl_lab이 같은 값을 씀
#   + = 오른쪽으로 보정 (왼쪽으로 쏠릴 때), − = 왼쪽으로 보정 (오른쪽으로 쏠릴 때)
#   center (카메라 중심 보정): 차를 직선 선 한가운데 두었을 때 빨간 점이 있는 위치 (−1 ~ 1). 같은 파일에 저장
#     카메라가 살짝 돌아가 달려 있으면 똑바로 가는데도 선이 화면 가운데가 아닌 곳에 보이므로, 그 위치를 오차 0으로 본다
TRIM_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "motor_trim.json")


def load_calib():
    """motor_trim.json 전체 (trim: 직진 보정, center: 카메라 중심 보정)"""
    try:
        with open(TRIM_FILE, encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except Exception:
        return {}


def load_trim():
    return float(load_calib().get("trim", 0.0))


def load_center():
    return float(load_calib().get("center", 0.0))


def save_calib(key, value):
    d = load_calib()
    d[key] = round(float(value), 3)
    try:
        with open(TRIM_FILE, "w", encoding="utf-8") as f:
            json.dump(d, f)
    except OSError as e:
        print(f"{key} 저장 실패:", e)


def save_trim(value):
    save_calib("trim", value)


def trimmed(steer, trim):
    """주행용 조향 = 조향 + trim (−1 ~ 1)"""
    return max(-1.0, min(1.0, steer + trim))


def load_turn():
    return float(load_calib().get("turn", 1.0))


def drive_steer(steer, s):
    """[추가] 바퀴에 보낼 조향 = 조향 × turn + trim (−1 ~ 1). 라벨(학습 데이터)에는 안 들어감
    turn: 커브에서 바퀴 속도 차이를 키우는 배율 (1 = 그대로, 1.5 = 1.5배 더 꺾음). 같은 파일에 저장"""
    return max(-1.0, min(1.0, steer * s.get("turn", 1.0) + s.get("trim", 0.0)))


# ---------------------------------------------------------------------
# [추가] 충돌 방지 판단 (순수 함수, check_safety.py로 확인)
# ---------------------------------------------------------------------
ZONES = ["SAFE", "CAUTION", "DANGER", "EMERG", "NOSENSOR"]


def safety_zone(dist_cm, prev_zone, emerg=False):
    """거리(cm, None = 센서 없음) → 구간. 들어갈 때는 기준 거리, 나올 때는 기준 + HYST_CM"""
    if emerg:
        return "EMERG"                                   # 아두이노가 비상 정지 중
    if dist_cm is None:
        return "NOSENSOR"
    rank = {"SAFE": 0, "CAUTION": 1, "DANGER": 2, "EMERG": 3}.get(prev_zone, 0)
    if dist_cm < EMERG_CM:
        return "EMERG"
    if dist_cm < DANGER_CM or (dist_cm < DANGER_CM + HYST_CM and rank >= 2):
        return "DANGER"
    if dist_cm < CAUTION_CM or (dist_cm < CAUTION_CM + HYST_CM and rank >= 1):
        return "CAUTION"
    return "SAFE"


def safety_scale(dist_cm, zone):
    """구간 → 속도 비율 0 ~ 1. 주의 구간은 거리에 따라 1 → SLOW_MIN 으로 줄인다"""
    if zone in ("DANGER", "EMERG"):
        return 0.0
    if zone == "CAUTION" and dist_cm is not None:
        t = (dist_cm - DANGER_CM) / (CAUTION_CM - DANGER_CM)    # 위험 경계 → 0, 주의 경계 → 1
        return SLOW_MIN + (1 - SLOW_MIN) * max(0.0, min(1.0, t))
    return 1.0                                           # SAFE, NOSENSOR (센서 없음은 화면 경고만)


class MotorLink:
    def __init__(self, port=None, baud=115200):
        import serial                                   # sudo apt install python3-serial
        ports = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
        self.port = port or (ports[0] if ports else None)
        if self.port is None:
            raise SystemExit("아두이노를 찾을 수 없음: USB 연결 확인")
        self.ser = serial.Serial(self.port, baud, timeout=0.5)
        time.sleep(2)                                   # 포트를 열면 아두이노가 재시작됨
        self.ser.reset_input_buffer()
        self.dist_mm, self.dist_t, self.emerg = None, 0.0, False   # [추가] 아두이노가 보낸 거리
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        """[추가] 아두이노 → 파이 줄 읽기: R,<mm> (100ms마다, -1 = 센서 오류), E,1 / E,0 (비상 정지)"""
        while True:
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
            except Exception:
                return                                  # 포트가 닫힘
            if line.startswith("R,"):
                try:
                    mm = int(line[2:])
                except ValueError:
                    continue
                self.dist_mm, self.dist_t = (mm if mm > 0 else None), time.time()
            elif line in ("E,1", "E,0"):
                self.emerg = line == "E,1"

    def distance_cm(self):
        """최근 거리(cm). 보고가 끊겼거나 센서 오류면 None"""
        if self.dist_mm is None or time.time() - self.dist_t > SENSOR_STALE:
            return None
        return self.dist_mm / 10

    def send(self, text):
        if not self.ser.is_open:                        # [추가] Ctrl + C로 끌 때 포트를 닫은 뒤에 오는 전송은 무시
            return
        try:
            self.ser.write(text.encode())
        except Exception as e:                          # USB가 빠지는 등: 한 번만 알리고 계속
            if not getattr(self, "_warned", False):
                print("아두이노로 보내기 실패:", e)
                self._warned = True

    def close(self):
        try:
            self.send("M,0,0\n")
        finally:
            self.ser.close()


# ---------------------------------------------------------------------
# [제공] 화면 그리기: 왼쪽 = 카메라 + 모델이 고른 단계 확률 막대, 오른쪽 = 선 확인용 mask
# ---------------------------------------------------------------------
MODE_COLOR = {"model": (0, 200, 0), "hold": (0, 200, 255), "stop": (0, 0, 255), "-": (160, 160, 160),
              "fork": (255, 0, 255)}                     # [추가] 갈림길에서 고른 쪽 선을 따라가는 중


def draw(frame, y0, mask, look, line_x, probs, names, steer, mode, moving, note):
    view = frame.copy()
    h, w = view.shape[:2]
    cv2.line(view, (0, y0), (w, y0), (255, 255, 0), 1)
    if mask is not None:
        mh = mask.shape[0]
        b0, b1 = y0 + int(mh * look - mh * 0.08), y0 + int(mh * look + mh * 0.08)
        cv2.rectangle(view, (0, b0), (w - 1, b1), (0, 200, 0), 1)
        if line_x is not None:
            cv2.circle(view, (int(line_x), (b0 + b1) // 2), 5, (0, 0, 255), -1)
    if probs is not None:                                          # 단계별 확률 막대 (아래쪽)
        bw = w // len(probs)
        for i, p in enumerate(probs):
            x0 = i * bw + 4
            cv2.rectangle(view, (x0, h - 22), (x0 + int((bw - 8) * p), h - 6),
                          (0, 165, 255) if i == int(np.argmax(probs)) else (120, 120, 120), -1)
            cv2.putText(view, f"{names[i][:5]} {p:.0%}", (x0, h - 26), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    if steer is not None:
        tip = (int(w / 2 + steer * w * 0.4), int(h * 0.5))
        cv2.arrowedLine(view, (w // 2, h - 40), tip, (0, 255, 0) if moving else (0, 165, 255), 3, tipLength=0.2)
    cv2.putText(view, note, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, MODE_COLOR.get(mode, (255, 255, 255)), 1)
    right = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) if mask is not None else np.zeros((1, w, 3), np.uint8)
    right = cv2.copyMakeBorder(right, h - right.shape[0], 0, 0, 0, cv2.BORDER_CONSTANT, value=(40, 40, 40))
    return cv2.hconcat([view, right])


ZONE_STYLE = {                                          # [추가] 화면 경고: (글자, 색 BGR)
    "SAFE": ("SAFE", (0, 170, 0)), "CAUTION": ("CAUTION - SLOW", (0, 200, 255)),
    "DANGER": ("DANGER - STOP", (0, 0, 255)), "EMERG": ("EMERGENCY STOP", (0, 0, 200)),
    "NOSENSOR": ("NO SENSOR", (128, 128, 128)),
}


def draw_safety(view, zone, dist_cm, cam_w):
    """[추가] 카메라 화면 위쪽(상태 글자 아래)에 거리 · 구간 띠, 위험 이상이면 테두리 (아래쪽은 확률 막대)"""
    text, color = ZONE_STYLE[zone]
    h = view.shape[0]
    cv2.rectangle(view, (0, 24), (cam_w - 1, 44), color, -1)
    d = f"{dist_cm:.0f}cm" if dist_cm is not None else "--"
    cv2.putText(view, f"{text}  {d}", (6, 39), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    if zone in ("DANGER", "EMERG"):
        cv2.rectangle(view, (0, 0), (cam_w - 1, h - 1), color, 4)
    return view


def full_view_size(cam):
    """센서 전체(가장 넓은 화각)를 쓰는 센서 모드 중 가장 작은 것 (cv_lab과 같음, 학습 데이터와 같은 화각)"""
    try:
        area = lambda m: m["crop_limits"][2] * m["crop_limits"][3]
        widest = max(area(m) for m in cam.sensor_modes)
        full = [m for m in cam.sensor_modes if area(m) >= widest * 0.99]
        return tuple(min(full, key=lambda m: m["size"][0] * m["size"][1])["size"])
    except Exception:
        return None


# ---------------------------------------------------------------------
# [제공] 카메라 + 주행 반복 + 웹 화면
# ---------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="dl_lab: 학습한 모델로 선 따라가기")
    ap.add_argument("--model", default=MODEL_PATH, help="ONNX 파일 (같은 폴더에 model_config.json)")
    args = ap.parse_args()
    net, cfg = load_model(args.model)
    names = cfg.get("classes", ["left", "straight", "right"])
    crop, size = cfg["crop_top_ratio"], (cfg["input_width"], cfg["input_height"])
    print(f"모델: {args.model} · 단계별 조향값 {cfg['class_steering']} · 검증 정확도 {cfg.get('val_accuracy')}")

    from flask import Flask, Response, jsonify, request
    from libcamera import Transform
    from picamera2 import Picamera2

    cam = Picamera2()
    raw = full_view_size(cam)
    print(f"카메라: 센서 모드 {raw or '기본'} → 화면 {SIZE}")
    cam.configure(cam.create_video_configuration(
        main={"size": SIZE, "format": "RGB888"}, **({"raw": {"size": raw}} if raw else {}),
        transform=Transform(hflip=1, vflip=1) if ROTATE_180 else Transform()))
    cam.start()
    time.sleep(1)
    link = MotorLink()
    lcd = open_speed_lcd()                                   # [추가] 속도계 LCD (없으면 None)
    rmod = load_recovery()                                   # [추가] 탈선 복귀
    BP = rmod.load_params() if rmod else {}                  #   후진 매개변수 (웹 '탈선 복귀' 칸, recovery.json)
    recov = rmod.Recovery() if rmod else None
    fmod = load_fork()                                       # [추가] 갈림길 선택
    FP = fmod.load_params() if fmod else {}                  #   갈림길 매개변수 (웹 '갈림길' 칸, fork.json)
    chooser = fmod.ForkChooser() if fmod else None
    link.send(f"TH,{CAUTION_CM * 10},{DANGER_CM * 10},{EMERG_CM * 10}\n")   # [추가] 경고음 구간을 파이 설정과 맞춤
    S = dict(SETTINGS)
    S["trim"], S["turn"] = load_trim(), load_turn()          # [추가]
    st = {"auto": False, "beat": 0.0, "view": None, "info": {}}
    lock = threading.Lock()

    def loop():
        """[추가] 주행 반복이 오류로 죽으면 (예전엔 화면 · 바퀴가 그대로 멈춤) 오류를 터미널에 보이고 다시 시작"""
        import traceback
        while not st.get("stop"):
            try:
                loop_body()
                return
            except Exception:
                traceback.print_exc()
                print("주행 반복 오류 → 1초 뒤 다시 시작 (위 메시지를 확인)")
                time.sleep(1)

    def watchdog():
        """[추가] 카메라가 사진을 안 주면 터미널에 알림 (웹 화면 글자에도 표시)"""
        warned = False
        while not st.get("stop"):
            stall = time.time() - st.get("frame_t", time.time())
            if stall > CAM_STALL and not warned:
                print(f"[경고] 카메라가 {stall:.0f}초째 사진을 안 줌: 전원 부족 · 카메라 케이블 · 과열 확인 (vcgencmd get_throttled, dmesg)")
                warned = True
            elif stall <= CAM_STALL and warned:
                print("[알림] 카메라 다시 동작")
                warned = False
            time.sleep(0.5)

    def loop_body():
        lost, last_steer = 0, None
        last_x = None                                        # [추가] 갈림길 '자동'용: 따라가던 선 위치
        zone, armed = "SAFE", None                           # [추가] 충돌 방지 구간, 경고음 켜짐 상태
        while True:
            frame = cam.capture_array("main")
            st["frame_t"] = time.time()                  # [추가] 카메라 마지막 사진 시각 (멈춤 감시)
            now = time.time()
            with lock:
                s = dict(S)
                if now - st["beat"] > 0.5:
                    st["auto"] = False                       # 웹 화면 신호가 끊김 → 정지
                auto = st["auto"]
            mask, y0 = make_mask(frame, s["roi_top"], s["thresh"])
            line_x = find_line_x(mask, s["look"])
            probs = steer = None
            mode, note = "-", ""
            t0 = time.time()
            try:
                probs = run_model(net, to_blob(frame, crop, size))                 # P1 + 모델
                ms = (time.time() - t0) * 1000
                model_steer, idx, p = choose_steering(probs, cfg["class_steering"])  # P2
                steer, lost, last_steer, mode = hybrid(model_steer, line_x, lost, last_steer)   # P3
                note = f"{mode.upper()}  {names[idx]} {p:.0%} -> steer {model_steer:+.2f}  ({ms:.0f}ms)"
                if mode != "model":
                    note = f"{mode.upper()} {lost}  " + ("steer {:+.2f}".format(steer) if steer is not None else "line lost")
            except NotImplementedError as e:
                note = f"{e} 아직"
            except cv2.error as e:
                note = "모델 입력 오류: P1의 모양 (1, 3, 66, 200) float32 확인"
                print(e)
            # [추가] 갈림길: 두 갈래 이상 + 왼쪽/오른쪽 선택이면 모델 대신 고른 선 위치로 조향 (모델은 방향을 모름)
            if chooser:
                segs = fmod.find_segments(mask, s["look"], FP["fork_gap"], FP["fork_min_w"])
                fx = chooser.pick(segs, frame.shape[1], last_x, now, FP)
                if fx is not None and chooser.choice != "none":
                    w2 = frame.shape[1] / 2
                    steer = max(-1.0, min(1.0, FP["fork_kp"] * (fx - w2) / w2))
                    line_x, mode, lost, last_steer = fx, "fork", 0, steer
                    note = f"FORK {chooser.choice.upper()}  x {fx:.0f} -> steer {steer:+.2f}"
                if line_x is not None:
                    last_x = line_x
            seen = mode in ("model", "fork")                 # [추가] 탈선 복귀: 선을 보고 정한 조향인가
            rmode = recov.update(seen, steer if seen else None, mode == "stop", auto, now, BP) if recov else "none"
            # [추가] 충돌 방지: 거리 → 구간 → 속도 비율
            dist = link.distance_cm()
            zone = safety_zone(dist, zone, link.emerg)
            scale = safety_scale(dist, zone) if SAFETY else 1.0
            if auto != armed:                                # 출발했을 때만 경고음 (정지 중엔 조용히)
                link.send(f"ARM,{int(auto)}\n")
                armed = auto
            moving = auto and steer is not None and scale > 0   # 선을 계속 놓치거나 위험 구간이면 정지
            if auto and not moving and rmode == "back":     # [추가] 탈선 복귀: 정해진 각도로 후진
                left, right = mix(-BP["back_speed"], recov.steer)
                note = recov.note(rmode, BP)
            elif moving:
                left, right = mix(s["speed"] * scale * (1 - SLOWDOWN * abs(steer)), drive_steer(steer, s))
            else:
                left = right = 0.0
                if rmode in ("pause", "fail"):
                    note = recov.note(rmode, BP)
            cmd = to_command(left, right)
            link.send(cmd)                                   # 매 프레임 전송 = 하트비트
            if lcd:
                lcd.update(left, right, zone, dist)          # [추가] 속도계 LCD
            view = draw(frame, y0, mask, s["look"], line_x, probs, names, steer, mode, moving, note)
            view = draw_safety(view, zone, dist, frame.shape[1])        # [추가]
            if chooser:
                view = fmod.draw_fork(view, y0, mask.shape[0], s["look"], chooser)   # [추가] 갈림길 표시
            with lock:
                st["view"] = view
                st["info"] = {"note": note, "cmd": cmd.strip(), "mode": mode, "moving": moving,
                              "probs": None if probs is None else [round(float(v), 3) for v in probs],
                              "zone": zone, "dist": dist, "scale": round(scale, 2),   # [추가]
                              "back": rmode, "tries": recov.tries if recov else 0,       # [추가] 탈선 복귀
                              **(chooser.status() if chooser else {})}                    # [추가] 갈림길

    threading.Thread(target=loop, daemon=True).start()
    threading.Thread(target=watchdog, daemon=True).start()   # [추가]
    app = Flask(__name__)

    def stream():
        while True:
            with lock:
                v = st["view"]
            if v is not None:
                ok, jpg = cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 75])
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n"
            time.sleep(0.07)

    @app.route("/")
    def index():
        return PAGE.replace("__S__", json.dumps(S)).replace("<!--RECOVERY-->", rmod.panel_html(BP) if rmod else "") \
            .replace("<!--FORK-->", fmod.panel_html(FP) if fmod else "")

    @app.route("/frame")
    def frame_jpg():
        """[추가] 최신 화면 한 장. 브라우저가 한 장 받을 때마다 다음 장을 요청 → 쌓이는 지연 없음"""
        with lock:
            v = st["view"]
        if v is None:
            return Response(status=503)
        ok, jpg = cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 70])
        return Response(jpg.tobytes(), mimetype="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.route("/stream")
    def video():
        return Response(stream(), mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/api", methods=["POST"])
    def api():
        d = request.get_json(silent=True) or {}
        if rmod:
            rmod.apply_web(BP, d.get("b"))                   # [추가] 탈선 복귀 매개변수 (따로 받음)
        if fmod:
            fmod.apply_web(FP, d.get("f"))                   # [추가] 갈림길 매개변수 (따로 받음)
            if d.get("fc"):
                chooser.set_choice(d["fc"])                  #   방향 버튼을 누른 순간
        with lock:
            st["auto"], st["beat"] = bool(d.get("auto")), time.time()
            for k, v in (d.get("s") or {}).items():
                if k in S:
                    if k in ("trim", "center", "turn") and float(v) != S[k]:
                        save_calib(k, v)                     # [추가] trim · center는 파일에 저장
                    S[k] = float(v)
            info = dict(st["info"])
            stall = time.time() - st.get("frame_t", time.time())
            if stall > CAM_STALL:                            # [추가] 카메라 멈춤 표시
                info["note"] = f"카메라 응답 없음 {stall:.0f}초째 (터미널 메시지 확인)"
                info["cam_stall"] = round(stall, 1)
            return jsonify(info)

    print(f"http://<Pi IP>:{PORT}")
    try:
        import logging
        logging.getLogger("werkzeug").setLevel(logging.ERROR)   # [추가] 요청마다 찍히는 로그 끄기 (경고 · 오류 메시지가 묻히지 않게)
        app.run(host="0.0.0.0", port=PORT, threaded=True)
    finally:
        link.close()
        if lcd:
            lcd.close()
        cam.stop()


PAGE = r"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>dl_lab</title>
<style>
 body{margin:0;padding:12px;background:#111;color:#eee;font-family:sans-serif}
 img{width:100%;max-width:640px;border-radius:8px;background:#000;display:block}
 button{font-size:18px;padding:10px 18px;margin:8px 6px 8px 0;border:0;border-radius:8px;color:#fff;background:#1e8e3e}
 button.on{background:#d93025}
 .sl{display:grid;grid-template-columns:80px 1fr 50px;gap:6px;align-items:center;max-width:640px;font-size:14px}
 .info{font-family:monospace;font-size:15px;color:#f6ad55;margin:8px 0}
 /* [추가] 충돌 경고 */
 #warn{max-width:640px;box-sizing:border-box;padding:12px 16px;margin:0 0 8px;border-radius:8px;font-size:24px;font-weight:bold;background:#1e8e3e;color:#fff;transition:background .2s}
 #warn small{display:block;font-size:14px;font-weight:normal;opacity:.9}
 #warn.CAUTION{background:#f9ab00;color:#111} #warn.DANGER,#warn.EMERG{background:#d93025;animation:blink .5s infinite}
 #warn.NOSENSOR{background:#555} @keyframes blink{50%{opacity:.45}}
 #cam{position:relative;max-width:640px} #cam img{border:4px solid transparent;box-sizing:border-box}
 #cam.CAUTION img{border-color:#f9ab00} #cam.DANGER img,#cam.EMERG img{border-color:#d93025;animation:blink .5s infinite}
</style></head><body>
<h3>dl_lab: 왼쪽 = 카메라 (아래 막대 = 모델의 단계별 확률), 오른쪽 = 선 확인용 mask</h3>
<div id="warn" class="NOSENSOR">초음파 대기 중<small>아두이노에서 거리 정보를 기다리는 중</small></div>
<div id="cam"><img id="video" alt="카메라 화면"></div>
<div><button id="go">출발 (Space)</button></div>
<div class="info" id="info">-</div>
<div id="sliders"></div>
<p style="color:#999;font-size:13px">MODEL = 모델로 주행 · HOLD = 선을 잠깐 놓쳐 하던 조향 · STOP = 선을 계속 놓쳐 정지 · 창을 닫으면 0.5초 안에 정지 · 20cm 안 감속, 15cm 안 정지, 8cm 안 아두이노 비상 정지</p>
<!--FORK-->
<!--RECOVERY-->
<script>
 const S = __S__, R = {speed:[0.05,0.7,0.05], thresh:[0,255,5], roi_top:[0,0.8,0.05], look:[0.1,0.9,0.05], trim:[-0.3,0.3,0.01], turn:[1,3,0.1]};
 let auto=false; const $=id=>document.getElementById(id);
 $('sliders').innerHTML = Object.keys(R).map(k=>`<div class="sl"><span>${k}</span><input id="${k}" type="range" min="${R[k][0]}" max="${R[k][1]}" step="${R[k][2]}" value="${S[k]}"><b id="${k}v">${S[k]}</b></div>`).join('');
 Object.keys(R).forEach(k=>$(k).oninput=()=>{S[k]=Number($(k).value); $(k+'v').textContent=S[k];});
 const render=()=>{$('go').textContent=auto?'정지 (Space)':'출발 (Space)'; $('go').classList.toggle('on',auto);};
 $('go').onclick=()=>{auto=!auto;render()};
 document.onkeydown=e=>{if(e.key===' '){e.preventDefault();auto=!auto;render()}};
 (async function poll(){try{const r=await(await fetch('/api',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({auto,s:S,b:(typeof B!=='undefined'?B:{}),f:(typeof F!=='undefined'?F:{}),fc:(window.takeFC?takeFC():null)})})).json();
   $('info').textContent=`${r.note||''}  ·  명령 ${r.cmd||'-'}`;
   showWarn(r); window.showBack&&showBack(r); window.showFork&&showFork(r);}catch(e){showWarn(null);} setTimeout(poll,100);})();   // [추가] 응답을 받은 뒤 다음 요청 (요청이 밀리지 않게)
 // [추가] 화면: 한 장씩 받아 바로 다음 장 요청 (스트림처럼 버퍼에 쌓여 늦어지지 않음)
 (function(){const v=$('video'); const next=()=>{v.src='/frame?'+Date.now()};
   v.onload=()=>setTimeout(next,40); v.onerror=()=>setTimeout(next,300); next();})();
 // [추가] 충돌 경고 표시 (경고음은 아두이노)
 const T={SAFE:['안전','앞에 장애물 없음'], CAUTION:['주의 · 감속','앞에 물체가 있어 속도를 줄이는 중'],
          DANGER:['위험 · 정지','너무 가까워 정지, 멀어지면 다시 출발'], EMERG:['비상 정지','아두이노가 바퀴를 멈춤'],
          NOSENSOR:['초음파 센서 응답 없음','배선 · 아두이노 스케치 확인 (감속 · 정지 안 함)'], OFF:['연결 끊김','파이와 웹 연결 확인']};
 function showWarn(r){
   const z = r ? (r.zone||'NOSENSOR') : 'OFF';
   const d = r && r.dist!=null ? `  ${Math.round(r.dist)} cm` : '';
   const sp = z==='CAUTION' ? `  ·  속도 ${Math.round(r.scale*100)}%` : '';
   $('warn').className = z==='OFF' ? 'NOSENSOR' : z; $('cam').className = z;
   $('warn').innerHTML = `${T[z][0]}${d}${sp}<small>${T[z][1]}</small>`;
 }
 render();
</script></body></html>"""


if __name__ == "__main__":
    main()
