"""
common.py - 데이터 수집 도구 공용 부품 (collect_cv.py · collect_manual.py가 같이 씀)

  카메라      open_camera()            Pi 카메라 (센서 전체 화각, 180도 회전)
  모터        MotorLink, mix, to_command   motor_lab · cv_lab과 같음
  저장        Recorder                 data/<날짜_시간>_<종류>/images/*.jpg + labels.csv + info.json
  웹 화면     mjpeg(), heartbeat       화면이 닫히면 0.5초 안에 정지

저장 형식은 cv_lab과 같고, dl_lab Colab 노트북이 그대로 읽는다.
  labels.csv : image, steering, throttle, time
  info.json  : 사진이 이미 바로 서 있음(회전 필요 없음) · 수집 방법 · 설정
"""
import csv
import glob
import json
import os
import time

import cv2

SIZE = (320, 240)          # 카메라 해상도 (가로, 세로) - dl_lab 노트북 · 모델과 같아야 함
ROTATE_180 = True          # 카메라를 거꾸로 달았으면 True (화면이 뒤집혀 보이면 반대로)
HERE = os.path.dirname(os.path.abspath(__file__))
DATA_ROOT = os.path.join(HERE, "data")
LABEL_COLUMNS = ["image", "steering", "throttle", "time"]


# ---------------------------------------------------------------- 모터
def mix(speed, steer):
    """속도 · 조향 → 왼쪽 · 오른쪽 바퀴 (−1 ~ 1). 조향 +면 오른쪽으로 (왼쪽 바퀴가 더 빠름)"""
    left, right = speed * (1 + steer), speed * (1 - steer)
    m = max(abs(left), abs(right), 1.0)
    return left / m, right / m


def to_command(left, right):
    l = int(round(max(-1.0, min(1.0, left)) * 255))
    r = int(round(max(-1.0, min(1.0, right)) * 255))
    return f"M,{l},{r}\n"


class MotorLink:
    """아두이노(motor_serial.ino)에 'M,왼,오' 보내기. 0.5초 동안 명령이 없으면 아두이노가 스스로 정지"""
    def __init__(self, port=None, baud=115200):
        import serial                                   # sudo apt install python3-serial
        ports = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
        self.port = port or (ports[0] if ports else None)
        if self.port is None:
            raise SystemExit("아두이노를 찾을 수 없음: USB 연결 확인")
        self.ser = serial.Serial(self.port, baud, timeout=0.5)
        time.sleep(2)                                   # 포트를 열면 아두이노가 재시작됨
        self.ser.reset_input_buffer()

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


# ---------------------------------------------------------------- 카메라
def full_view_size(cam):
    """센서 전체(가장 넓은 화각)를 쓰는 센서 모드 중 가장 작은 것. 예: Camera Module 2 → (1640, 1232)"""
    try:
        area = lambda m: m["crop_limits"][2] * m["crop_limits"][3]
        widest = max(area(m) for m in cam.sensor_modes)
        full = [m for m in cam.sensor_modes if area(m) >= widest * 0.99]
        return tuple(min(full, key=lambda m: m["size"][0] * m["size"][1])["size"])
    except Exception:
        return None


class Camera:
    """read() → BGR 사진 (240, 320, 3). 이미 바로 선 사진 (ROTATE_180이면 카메라에서 돌림)"""
    def __init__(self):
        from libcamera import Transform
        from picamera2 import Picamera2
        self.cam = Picamera2()
        raw = full_view_size(self.cam)
        print(f"카메라: 센서 모드 {raw or '기본'} → 화면 {SIZE}")
        self.cam.configure(self.cam.create_video_configuration(
            main={"size": SIZE, "format": "RGB888"},       # picamera2의 RGB888 = 메모리상 BGR 순서 (OpenCV와 같음)
            **({"raw": {"size": raw}} if raw else {}),
            transform=Transform(hflip=1, vflip=1) if ROTATE_180 else Transform()))
        self.cam.start()
        time.sleep(1)

    def read(self):
        return self.cam.capture_array("main")

    def close(self):
        self.cam.stop()


def open_camera():
    return Camera()


def open_motor():
    return MotorLink()


# ---------------------------------------------------------------- 직진 보정
# [추가] 직진 보정 (trim): 두 바퀴 세기가 달라 직선에서 한쪽으로 쏠리는 것을 바로잡는 조향 오프셋
#   모터 명령에만 더하고 라벨(학습 데이터)에는 넣지 않음. 웹 화면 trim 슬라이더로 맞추면
#   저장소 맨 위 motor_trim.json에 저장 → cv_lab · data_tools · dl_lab이 같은 값을 씀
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

# ---------------------------------------------------------------- 저장
class Recorder:
    """세션 폴더 하나에 사진 + labels.csv + info.json 저장.
    폴더는 첫 장을 저장할 때 만든다 (녹화를 켰다 끄기만 하면 빈 폴더가 생기지 않음)."""
    def __init__(self, kind, info):
        self.folder = os.path.join(DATA_ROOT, time.strftime("%Y%m%d_%H%M%S") + "_" + kind)
        self.info = info
        self.count = 0

    def save(self, frame, steering, throttle):
        if self.count == 0:
            os.makedirs(os.path.join(self.folder, "images"), exist_ok=True)
            self.write_info()
            with open(os.path.join(self.folder, "labels.csv"), "w", newline="") as f:
                csv.writer(f).writerow(LABEL_COLUMNS)
        self.count += 1
        name = f"images/{self.count:06d}.jpg"
        cv2.imwrite(os.path.join(self.folder, name), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        with open(os.path.join(self.folder, "labels.csv"), "a", newline="") as f:
            csv.writer(f).writerow([name, f"{steering:.3f}", f"{throttle:.3f}", f"{time.time():.3f}"])
        return name

    def write_info(self, **extra):
        """info.json: 노트북이 '이미 바로 선 사진'으로 알고 그대로 씀 (없으면 180도 돌려서 학습 → 거꾸로 꺾음)"""
        self.info.update(extra)
        d = {"version": "data_tools v0", "rotate180": ROTATE_180, "already_upright": True,
             "size": list(SIZE), "created": time.strftime("%Y-%m-%d %H:%M:%S"), **self.info}
        with open(os.path.join(self.folder, "info.json"), "w", encoding="utf-8") as f:
            json.dump(d, f, ensure_ascii=False, indent=2)


# ---------------------------------------------------------------- 웹 화면
def mjpeg(get_view, fps=15):
    """Flask Response용 MJPEG 스트림"""
    while True:
        v = get_view()
        if v is not None:
            ok, jpg = cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n"
        time.sleep(1.0 / fps)


HEARTBEAT = 0.5            # 웹 화면 신호가 이 시간(초) 동안 없으면 정지
