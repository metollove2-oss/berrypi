#!/usr/bin/env python3
"""
cv_lab.py - OpenCV 선 따라가기 짝 프로그래밍 실습

할 일: [C1] ~ [C5] 함수의 TODO 작성 (둘이 함께, 분담은 자유)
함수 하나를 끝낼 때마다  python3 check_cv.py  로 확인

카메라 사진에서 검은 선을 찾아 조향을 계산하고, 실제로 차를 움직인다.
텀 프로젝트의 OpenCV 자율주행과 자동 데이터 수집의 기초가 되는 함수들.

  [C1] make_mask()     위쪽 자르기 → 흑백 → 흐리게 → 이진화 (검은 선 → 흰색)
  [C2] find_line_x()   띠(가로 줄) 하나에서 선의 x 위치
  [C3] line_error()    선 위치 → 오차 -1 ~ 1
  [C4] pd_steer()      오차 → 조향 (PD 제어)
  [C5] save_sample()   사진 + labels.csv 한 줄 (학습 데이터)
  [제공] 카메라, 웹 화면, 모터(motor_lab의 mix, to_command, MotorLink), 주행 반복
  [추가] 충돌 방지: 아두이노가 보내는 거리(R,<mm>)로 감속 · 정지 · 화면 경고 (경고음은 아두이노가 냄)

준비 (Pi 5, 한 번만) - 자세한 내용은 ../../../docs/cv_lab.md:
  sudo apt install -y python3-venv python3-picamera2 python3-opencv python3-numpy python3-flask python3-serial
  python3 -m venv --system-site-packages venv      # cv_lab 폴더에서
  아두이노에는 ../../arduino/motor_serial/motor_serial.ino 업로드 (MIN_PWM · RIGHT_BOOST는 자기 차에 맞게)
  충돌 방지를 쓰려면 초음파 · 부저가 들어간 스케치(motor_safety_berrypi.ino)를 업로드

실행 (Pi 5, 카메라 + 아두이노 USB + 모터 배터리):
  source venv/bin/activate
  python3 check_cv.py     # 먼저 카메라·모터 없이 C1 ~ C5 확인
  python3 cv_lab.py       # http://<Pi IP>:8000  →  '출발'
"""
import csv
import glob
import json
import os
import threading
import time

import cv2
import numpy as np

# ================= 설정 =================
SIZE = (320, 240)          # 카메라 해상도 (가로, 세로)
ROTATE_180 = True          # 카메라를 거꾸로 달았으면 True (화면이 뒤집혀 보이면 반대로)
PORT = 8000
CAM_STALL = 2.0            # [추가] 카메라가 이 시간(초) 넘게 사진을 안 주면 경고
SETTINGS = {               # 웹 화면 슬라이더로 바꾸는 값 (처음 값)
    "thresh": 80,          # 밝기 문턱: 이보다 어두우면 선
    "roi_top": 0.45,       # 위쪽에서 버리는 비율
    "look": 0.6,           # 살펴볼 띠 위치 (자른 영역 안, 0 = 위, 1 = 아래)
    "kp": 1.0,
    "kd": 0.5,
    "speed": 0.35,
    "trim": 0.0,           # [추가] 직진 보정 (시작할 때 motor_trim.json 값으로 바뀜)
    "turn": 1.0,           # [추가] 커브 세기 배율: 바퀴 속도 차이 × turn (시작할 때 motor_trim.json 값)
    "center": 0.0,         # [추가] 카메라 중심 보정 (시작할 때 motor_trim.json 값으로 바뀜)
}
STRAIGHT_TEST = 2.0        # [추가] '직진 시험' 버튼: 카메라 무시하고 조향 0(+ trim)으로 이 시간(초)만큼 달림
SLOWDOWN = 0.4             # 꺾을 때 속도 줄이기: 실제 속도 = 속도 × (1 − SLOWDOWN × |조향|)
LOST_STOP = 6              # 선을 놓친 동안 이 프레임 수 전까지는 하던 조향 그대로 (HOLD, 녹화 안 함),
                           # 이만큼 연속으로 못 찾으면 정지 (20fps에서 약 0.3초)
RECORD_FPS = 10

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


# [추가] 격자 경로 (src/pi grid_nav.py): 세로선 3 × 가로선 4 격자에서 출발 → 도착 최단 시간 경로로 주행
def load_grid_nav():
    try:
        import sys
        sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        import grid_nav
        return grid_nav
    except Exception as e:
        print("격자 경로 사용 안 함 (grid_nav.py 없음):", e)
        return None

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "data", time.strftime("%Y%m%d_%H%M%S") + "_lab")


# =====================================================================
# [C1] 선만 흰색으로 남긴 흑백 이미지
#   bgr: 카메라 사진 (세로, 가로, 3)
#   1) 위쪽 roi_top 비율을 잘라냄 (y0 = 자른 줄)
#   2) 흑백 → 흐리게(5 × 5) → 이진화: thresh보다 어두우면 255, 밝으면 0
#   3) 작은 점 지우기 (3 × 3 열림 연산)
#   반환: (mask, y0)   mask 크기 = (세로 − y0, 가로), 값은 0 또는 255
# =====================================================================
def make_mask(bgr, roi_top, thresh):
    y0 = int(bgr.shape[0] * roi_top)                                  # 1) 위쪽 자르기
    gray = cv2.cvtColor(bgr[y0:], cv2.COLOR_BGR2GRAY)                 # 2) 흑백
    gray = cv2.GaussianBlur(gray, (5, 5), 0)                          #    흐리게
    _, mask = cv2.threshold(gray, thresh, 255, cv2.THRESH_BINARY_INV) #    어두운 선 → 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))   # 3) 작은 점 지우기
    return mask, y0


# =====================================================================
# [C2] 띠 하나에서 선의 x 위치
#   띠: mask에서 세로 위치 look(0 ~ 1)을 가운데로, 높이의 band 비율만큼
#   띠 안에서 열(세로 줄)마다 흰 점 개수를 세고, 띠 높이의 1/4 이상인 열을 '선'으로 봄
#   반환: 선인 열들의 x 평균 (float),  선이 없으면 None
#   예: 띠 안 x = 194 ~ 206 이 흰색 → 200.0
# =====================================================================
def find_line_x(mask, look, band=0.16):
    h = mask.shape[0]
    b0 = max(0, int(h * look - h * band / 2))                         # 띠 위 줄
    b1 = min(h, int(h * look + h * band / 2))                         # 띠 아래 줄
    if b1 <= b0:
        return None
    counts = (mask[b0:b1] > 0).sum(axis=0)                            # 열마다 흰 점 개수
    cols = np.where(counts >= (b1 - b0) / 4)[0]                       # 띠 높이의 1/4 이상 = 선
    return float(cols.mean()) if len(cols) else None


# =====================================================================
# [C3] 선 위치 → 오차
#   오차 = (선 x − 화면 중심) ÷ (화면 폭의 절반)
#   예: 폭 320에서 x 160 → 0,  x 240 → +0.5 (선이 오른쪽),  x 0 → −1
# =====================================================================
def line_error(x, width):
    return (x - width / 2) / (width / 2)


# =====================================================================
# [C4] PD 제어: 오차 → 조향 (−1 ~ 1)
#   변화 = (오차 − 이전 오차) ÷ dt × 0.1        (0.1초 동안의 변화, dt가 0 이하면 0)
#   조향 = kp × 오차 + kd × 변화,  −1 ~ 1로 자르기
#   예: pd_steer(0.5, 0.5, 0.05, 1.0, 0.5) → 0.5
#       pd_steer(0.5, 0.4, 0.1, 1.0, 0.5)  → 0.5 + 0.5 × 0.1 = 0.55
# =====================================================================
def pd_steer(error, prev_error, dt, kp, kd):
    change = (error - prev_error) / dt * 0.1 if dt > 0 else 0.0       # 0.1초 동안의 변화
    return max(-1.0, min(1.0, kp * error + kd * change))


# =====================================================================
# [C5] 학습 데이터 한 장 저장
#   folder/images/000001.jpg 로 사진 저장 (index 6자리, JPEG 품질 90)
#   folder/labels.csv 에 한 줄 추가: image, steering, throttle, time
#   (파일이 없으면 먼저 머리줄 image,steering,throttle,time 을 씀)
#   반환: "images/000001.jpg"
# =====================================================================
def save_sample(folder, index, frame, steering, throttle):
    os.makedirs(os.path.join(folder, "images"), exist_ok=True)
    name = f"images/{index:06d}.jpg"
    cv2.imwrite(os.path.join(folder, name), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
    path = os.path.join(folder, "labels.csv")
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["image", "steering", "throttle", "time"])
        w.writerow([name, steering, throttle, time.time()])
    return name


# ---------------------------------------------------------------------
# [제공] 모터 (motor_lab 실습에서 만든 함수와 같음)
# ---------------------------------------------------------------------
def mix(speed, steer):
    left, right = speed * (1 + steer), speed * (1 - steer)
    m = max(abs(left), abs(right), 1.0)
    return left / m, right / m


def to_command(left, right):
    l = int(round(max(-1.0, min(1.0, left)) * 255))
    r = int(round(max(-1.0, min(1.0, right)) * 255))
    return f"M,{l},{r}\n"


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
# [추가] info.json: dl_lab 노트북 · dataset_tool이 '이미 바로 선 사진'으로 알게 함
#   (없으면 노트북이 사진을 180도 돌려서 학습 → 실제 주행에서 반대로 꺾음). data_tools와 같은 형식
# ---------------------------------------------------------------------
def write_info(folder, settings):
    d = {"version": "data_tools v0", "rotate180": ROTATE_180, "already_upright": True,
         "size": list(SIZE), "created": time.strftime("%Y-%m-%d %H:%M:%S"),
         "label_source": "opencv", "collect": {"tool": "cv_lab", "bands": 1, "settings": settings}}
    with open(os.path.join(folder, "info.json"), "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=2)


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
# [제공] 화면에 그리기
# ---------------------------------------------------------------------
def draw(frame, y0, mask, look, x, steer, moving, note):
    view = frame.copy()
    h, w = view.shape[:2]
    cv2.line(view, (0, y0), (w, y0), (255, 255, 0), 1)                     # 자르는 경계 (하늘색)
    if mask is not None:
        mh = mask.shape[0]
        b0 = y0 + int(mh * look - mh * 0.08)
        b1 = y0 + int(mh * look + mh * 0.08)
        cv2.rectangle(view, (0, b0), (w - 1, b1), (0, 200, 0), 1)          # 살펴보는 띠 (초록)
        cv2.line(view, (w // 2, b0), (w // 2, b1), (255, 255, 255), 1)     # 화면 중심
        if x is not None:
            cv2.circle(view, (int(x), (b0 + b1) // 2), 6, (0, 0, 255), -1)  # 찾은 선 (빨강)
    if steer is not None:
        tip = (int(w / 2 + steer * w * 0.4), int(h * 0.55))
        cv2.arrowedLine(view, (w // 2, h - 8), tip, (0, 255, 0) if moving else (0, 165, 255), 3, tipLength=0.2)
    cv2.putText(view, note, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    right = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) if mask is not None else np.zeros((1, w, 3), np.uint8)
    right = cv2.copyMakeBorder(right, h - right.shape[0], 0, 0, 0, cv2.BORDER_CONSTANT, value=(40, 40, 40))
    return cv2.hconcat([view, right])


def draw_center(view, y0, center, cam_w):
    """[추가] 카메라 중심 보정선 (노랑): 선이 여기 있으면 오차 0 = 똑바로"""
    if abs(center) > 1e-3:
        cx = int(cam_w / 2 * (1 + center))
        cv2.line(view, (cx, y0), (cx, view.shape[0] - 1), (0, 255, 255), 1)
    return view


ZONE_STYLE = {                                          # [추가] 화면 경고: (글자, 색 BGR)
    "SAFE": ("SAFE", (0, 170, 0)), "CAUTION": ("CAUTION - SLOW", (0, 200, 255)),
    "DANGER": ("DANGER - STOP", (0, 0, 255)), "EMERG": ("EMERGENCY STOP", (0, 0, 200)),
    "NOSENSOR": ("NO SENSOR", (128, 128, 128)),
}


def draw_safety(view, zone, dist_cm, cam_w):
    """[추가] 카메라 화면 아래에 거리 · 구간 띠, 위험 이상이면 테두리"""
    text, color = ZONE_STYLE[zone]
    h = view.shape[0]
    cv2.rectangle(view, (0, h - 22), (cam_w - 1, h - 1), color, -1)
    d = f"{dist_cm:.0f}cm" if dist_cm is not None else "--"
    cv2.putText(view, f"{text}  {d}", (6, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    if zone in ("DANGER", "EMERG"):
        cv2.rectangle(view, (0, 0), (cam_w - 1, h - 23), color, 4)
    return view


# ---------------------------------------------------------------------
# [제공] 카메라 + 주행 반복 + 웹 화면
# ---------------------------------------------------------------------
def full_view_size(cam):
    """센서 전체(가장 넓은 화각)를 쓰는 센서 모드 중 가장 작은 것의 크기. 예: Camera Module 2 → (1640, 1232)
    작은 화면(320 x 240)만 요청하면 카메라가 센서 가운데만 잘라 쓰는 모드를 골라 화면이 확대(좁게)되기 때문"""
    try:
        area = lambda m: m["crop_limits"][2] * m["crop_limits"][3]          # 센서에서 실제로 쓰는 넓이
        widest = max(area(m) for m in cam.sensor_modes)
        full = [m for m in cam.sensor_modes if area(m) >= widest * 0.99]
        return tuple(min(full, key=lambda m: m["size"][0] * m["size"][1])["size"])
    except Exception:
        return None                                                          # 못 찾으면 카메라 기본 모드


def main():
    from flask import Flask, Response, jsonify, request
    from libcamera import Transform
    from picamera2 import Picamera2

    cam = Picamera2()
    raw = full_view_size(cam)
    print(f"카메라: 센서 모드 {raw or '기본'} → 화면 {SIZE}")
    cam.configure(cam.create_video_configuration(
        main={"size": SIZE, "format": "RGB888"},
        **({"raw": {"size": raw}} if raw else {}),                         # 센서 전체 사용 (넓은 화각)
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
    gmod = load_grid_nav()                                   # [추가] 격자 경로
    nav = gmod.GridNav() if gmod else None
    link.send(f"TH,{CAUTION_CM * 10},{DANGER_CM * 10},{EMERG_CM * 10}\n")   # [추가] 경고음 구간을 파이 설정과 맞춤
    S = dict(SETTINGS)
    S["trim"], S["center"], S["turn"] = load_trim(), load_center(), load_turn()   # [추가]
    st = {"auto": False, "rec": False, "beat": 0.0, "view": None, "info": {}, "frames": 0, "test_until": 0.0}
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
        prev_err, prev_t, lost, last_save = 0.0, time.time(), 0, 0.0
        last_x = None                                        # [추가] 갈림길 '자동'용: 따라가던 선 위치
        last_steer = None                                    # 마지막으로 선을 보고 계산한 조향
        zone, armed = "SAFE", None                           # [추가] 충돌 방지 구간, 경고음 켜짐 상태
        while True:
            frame = cam.capture_array("main")
            st["frame_t"] = time.time()                  # [추가] 카메라 마지막 사진 시각 (멈춤 감시)
            now = time.time()
            with lock:
                s = dict(S)
                if now - st["beat"] > 0.5:
                    st["auto"] = False                       # 웹 화면 신호가 끊김 → 정지
                auto, rec = st["auto"], st["rec"]
                testing = now < st["test_until"]                 # [추가] 직진 시험 중
            mask = x = err = steer = None
            note = ""
            try:
                mask, y0 = make_mask(frame, s["roi_top"], s["thresh"])
                x = find_line_x(mask, s["look"])
                if chooser and not (nav and nav.mode != "idle"):   # [추가] 갈림길 (격자 경로 중에는 끔)
                    segs = fmod.find_segments(mask, s["look"], FP["fork_gap"], FP["fork_min_w"])
                    fx = chooser.pick(segs, frame.shape[1], last_x, now, FP)
                    if fx is not None:
                        x = fx
                if x is not None:
                    last_x = x
                    err = line_error(x, frame.shape[1]) - s["center"]   # [추가] 카메라 중심 보정
                    dt = now - prev_t if lost == 0 else 0.0  # 놓쳤다가 다시 찾은 첫 프레임: D 생략 (dt 0 → 변화 0)
                    steer = pd_steer(err, prev_err, dt, s["kp"], s["kd"])
                    prev_err = err
            except NotImplementedError as e:
                note = f"{e} 아직"
                y0 = int(frame.shape[0] * s["roi_top"])
            prev_t = now
            lost = 0 if steer is not None else lost + 1
            seen, seen_steer = steer is not None, steer      # [추가] 탈선 복귀용 (HOLD 전 값)
            holding = False
            if steer is not None:
                last_steer = steer
            elif last_steer is not None and lost < LOST_STOP:
                steer, holding = last_steer, True            # 잠깐 놓침: 하던 조향 그대로
            rmode = recov.update(seen, seen_steer, steer is None, auto, now, BP) if recov else "none"   # [추가]
            # [추가] 충돌 방지: 거리 → 구간 → 속도 비율
            dist = link.distance_cm()
            zone = safety_zone(dist, zone, link.emerg)
            scale = safety_scale(dist, zone) if SAFETY else 1.0
            if (auto or testing) != armed:                   # 출발했을 때만 경고음 (정지 중엔 조용히)
                armed = auto or testing
                link.send(f"ARM,{int(armed)}\n")
            moving = auto and steer is not None and scale > 0   # 계속 놓치거나 위험 구간이면 정지
            # [추가] 격자 경로: 교차로에서 직진 유지 · 진입 · 제자리 회전 · 도착 정지 (None이면 원래 주행)
            if nav:
                nav.see_markers(frame[y0:])                  # [추가] 색 마커: 핑크 = 출발, 하늘색 = 도착
            nav_out = nav.step(mask, frame.shape[1], x, steer, now, auto, s["speed"], s["look"]) if nav else None
            if nav_out is not None:
                rmode = "none"                               # 회전 중 선이 안 보이는 건 정상 → 탈선 복귀 끔
                moving = False                               # 교차로 장면은 녹화하지 않음
                note = nav_out.get("note", "")
            if nav_out is not None and "left" in nav_out:    # 회전 · 정지
                left, right = nav_out["left"], nav_out["right"]
            elif nav_out is not None:                        # 하던 조향 유지하며 앞으로
                hs = nav_out.get("steer", last_steer) or 0.0  # 가로선이 보이기 전의 조향
                left, right = mix(s["speed"] * scale * (1 - SLOWDOWN * abs(hs)), drive_steer(hs, s)) if auto else (0.0, 0.0)
            elif testing and scale > 0:                        # [추가] 직진 시험: 선과 상관없이 조향 0 + trim
                left, right = mix(s["speed"] * scale, trimmed(0.0, s["trim"]))
                note = f"STRAIGHT TEST  trim {s['trim']:+.2f}"
            elif auto and rmode == "back":                   # [추가] 탈선 복귀: 정해진 각도로 후진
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
            clear = zone in ("SAFE", "NOSENSOR")             # [추가] 앞에 물체가 찍힌 장면은 학습 데이터에서 뺌
            if rec and moving and not holding and clear and now - last_save >= 1.0 / RECORD_FPS:   # 선을 본 장면만 저장
                last_save = now
                try:
                    with lock:
                        st["frames"] += 1
                        n = st["frames"]
                    save_sample(DATA_DIR, n, frame, steer, s["speed"])
                    if n == 1:
                        write_info(DATA_DIR, s)              # [추가] info.json (노트북이 사진을 돌리지 않게)
                except NotImplementedError:
                    note = "C5 아직"
            note = note or (f"HOLD {lost} steer {steer:+.2f}" if holding else
                            "LOST" if x is None else f"x {x:.0f} err {err:+.2f} steer {steer:+.2f}")
            view = draw(frame, y0, mask, s["look"], x, steer, moving, note)
            view = draw_center(view, y0, s["center"], frame.shape[1])   # [추가]
            if chooser and mask is not None:
                view = fmod.draw_fork(view, y0, mask.shape[0], s["look"], chooser)   # [추가] 갈림길 표시
            if nav:
                view = gmod.draw_grid_status(view, nav, y0)  # [추가] 격자 경로 상태 · 색 마커 상자
            view = draw_safety(view, zone, dist, frame.shape[1])        # [추가]
            with lock:
                st["view"] = view
                st["info"] = {"x": x, "err": err, "steer": steer, "cmd": cmd.strip(), "moving": moving,
                              "lost": lost, "frames": st["frames"], "note": note,
                              "zone": zone, "dist": dist, "scale": round(scale, 2),   # [추가]
                              "back": rmode, "tries": recov.tries if recov else 0,       # [추가] 탈선 복귀
                              **(chooser.status() if chooser else {}),                    # [추가] 갈림길
                              **(nav.status() if nav else {})}                            # [추가] 격자 경로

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
            .replace("<!--FORK-->", fmod.panel_html(FP) if fmod else "") \
            .replace("<!--GRID-->", gmod.panel_html(nav) if gmod else "")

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
        if nav and d.get("g"):
            nav.set_params(d["g"].get("params"))             # [추가] 격자 경로 매개변수
            for c in d["g"].get("cmds") or []:
                nav.command(c)                               #   출발 · 도착 · 선 · 경로 계산 · 주행 · 중지
        with lock:
            st["auto"], st["rec"], st["beat"] = bool(d.get("auto")), bool(d.get("rec")), time.time()
            for k, v in (d.get("s") or {}).items():
                if k in S:
                    if k in ("trim", "center", "turn") and float(v) != S[k]:
                        save_calib(k, v)                     # [추가] trim · center는 파일에 저장
                    S[k] = float(v)
            if d.get("test"):                                # [추가] 직진 시험 버튼
                st["test_until"] = time.time() + STRAIGHT_TEST
            info = dict(st["info"])
            stall = time.time() - st.get("frame_t", time.time())
            if stall > CAM_STALL:                            # [추가] 카메라 멈춤 표시
                info["note"] = f"카메라 응답 없음 {stall:.0f}초째 (터미널 메시지 확인)"
                info["cam_stall"] = round(stall, 1)
        if nav:
            info["grid"] = nav.view()                        # [추가] 격자 그림용 (조작 직후 상태를 바로 보냄)
        return jsonify(info)

    print(f"http://<Pi IP>:{PORT}  ·  저장 위치 {DATA_DIR}")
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
<meta name="viewport" content="width=device-width, initial-scale=1"><title>cv_lab</title>
<style>
 body{margin:0;padding:12px;background:#111;color:#eee;font-family:sans-serif}
 img{width:100%;max-width:640px;border-radius:8px;background:#000;display:block}
 button{font-size:18px;padding:10px 18px;margin:8px 6px 8px 0;border:0;border-radius:8px;color:#fff;background:#1e8e3e}
 button.on{background:#d93025} #rec{background:#1a73e8} #rec.on{background:#d93025}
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
<h3>cv_lab: 왼쪽 = 카메라 (빨간 점 = 찾은 선), 오른쪽 = 이진화</h3>
<div id="warn" class="NOSENSOR">초음파 대기 중<small>아두이노에서 거리 정보를 기다리는 중</small></div>
<div id="cam"><img id="video" alt="카메라 화면"></div>
<div><button id="go">출발 (Space)</button><button id="rec">녹화 (R)</button><button id="test" style="background:#8e24aa">직진 시험 2초 (T)</button></div>
<div class="info" id="info">-</div>
<div id="sliders"></div>
<p style="color:#999;font-size:13px">창을 닫거나 연결이 끊기면 0.5초 안에 정지 · 선을 잠깐 놓치면 하던 대로(HOLD), 6프레임 연속 놓치면 후진해서 다시 찾기 (아래 탈선 복귀 칸, 끄면 정지) · 20cm 안 감속, 15cm 안 정지, 8cm 안 아두이노 비상 정지<br>
직진 보정: 차를 바닥에 놓고 '직진 시험' → 왼쪽으로 쏠리면 trim을 + 쪽, 오른쪽으로 쏠리면 − 쪽으로 (자동 저장, 다른 도구도 같은 값)<br>
커브 세기(turn): 화살표만큼 안 꺾이면 올리기 (1.5 = 바퀴 속도 차이 1.5배, 라벨은 그대로) · 지그재그가 생기면 내리기<br>
카메라 중심 보정: 차를 직선 선 한가운데 똑바로 두고 err가 0 근처가 되도록 center를 움직이기 (노란 선이 빨간 점에 오면 됨)</p>
<!--GRID-->
<!--FORK-->
<!--RECOVERY-->
<script>
 const S = __S__, R = {thresh:[0,255,5], roi_top:[0,0.8,0.05], look:[0.1,0.9,0.05], kp:[0,3,0.1], kd:[0,3,0.1], speed:[0.05,0.7,0.05], trim:[-0.3,0.3,0.01], turn:[1,3,0.1], center:[-0.5,0.5,0.01]};
 let auto=false, rec=false, test=false; const $=id=>document.getElementById(id);
 $('sliders').innerHTML = Object.keys(R).map(k=>`<div class="sl"><span>${k}</span><input id="${k}" type="range" min="${R[k][0]}" max="${R[k][1]}" step="${R[k][2]}" value="${S[k]}"><b id="${k}v">${S[k]}</b></div>`).join('');
 Object.keys(R).forEach(k=>$(k).oninput=()=>{S[k]=Number($(k).value); $(k+'v').textContent=S[k];});
 const render=()=>{$('go').textContent=auto?'정지 (Space)':'출발 (Space)'; $('go').classList.toggle('on',auto); $('rec').classList.toggle('on',rec); $('rec').textContent=rec?'녹화 중지 (R)':'녹화 (R)';};
 $('go').onclick=()=>{auto=!auto;render()}; $('rec').onclick=()=>{rec=!rec;render()}; $('test').onclick=()=>{test=true};
 document.onkeydown=e=>{if(e.key===' '){e.preventDefault();auto=!auto;render()} if(e.key==='r'||e.key==='R'){rec=!rec;render()} if(e.key==='t'||e.key==='T'){test=true}};
 (async function poll(){try{const r=await(await fetch('/api',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({auto,rec,test,s:S,b:(typeof B!=='undefined'?B:{}),f:(typeof F!=='undefined'?F:{}),fc:(window.takeFC?takeFC():null),g:(window.takeGrid?takeGrid():null)})})).json(); test=false;
   $('info').textContent=`${r.note||''}  ·  명령 ${r.cmd||'-'}  ·  저장 ${r.frames||0}장`;
   showWarn(r); window.showBack&&showBack(r); window.showFork&&showFork(r); window.showGrid&&showGrid(r);}catch(e){showWarn(null);} setTimeout(poll,100);})();   // [추가] 응답을 받은 뒤 다음 요청 (요청이 밀리지 않게)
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
