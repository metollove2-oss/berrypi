#!/usr/bin/env python3
"""
motor_lab.py - 모터 인터페이스 짝 코딩 실습 [파이썬 담당]

할 일: [B1] mix   [B2] to_command   [B5] drive_for
나머지 [제공] 부분은 고치지 않음. 함수 하나를 끝낼 때마다  python3 check_python.py  로 확인.

약속 (Pi ↔ Arduino)
  115200bps, 한 명령 = 한 줄, 끝은 '\\n'
  M,<왼쪽>,<오른쪽>   두 바퀴 세기 -255 ~ 255 (음수 = 후진, 0 = 정지)
  PING → PONG
  0.5초 동안 M 명령이 없으면 아두이노가 자동 정지 → 0.1초마다 다시 보내야 함

매개변수 타입
  mix() 결과 · to_command() 입력 : float, -1.0 ~ 1.0
  M 명령의 <왼쪽>, <오른쪽>       : int, -255 ~ 255 (10진수 정수, 소수점 없이)
  send()로 보내는 것             : str → bytes ("M,94,78\n")

실행 (바퀴를 띄운 상태에서):  python3 motor_lab.py
  w / a / d / s = 직진 / 왼쪽 / 오른쪽 / 후진 (1초),  + / - = 속도,  q = 종료
"""
import glob
import time

SPEED = 0.35          # 처음 속도 (0 ~ 1)
STEER = 0.5           # a / d 의 조향 크기
MIN_PWM = 120         # 아두이노 스케치의 MIN_PWM과 같게 (예상 PWM 계산용)
LEFT_BOOST = 0        # 아두이노 스케치의 LEFT_BOOST와 같게 (전진 시 약한 쪽 보정)
RIGHT_BOOST = 0       # 아두이노 스케치의 RIGHT_BOOST와 같게


# =====================================================================
# [B1] 속도와 조향 → 두 바퀴 값
#   왼쪽 = 속도 × (1 + 조향),  오른쪽 = 속도 × (1 − 조향)
#   둘 중 하나라도 1을 넘으면, 큰 쪽이 1이 되도록 두 값을 같은 비율로 줄임
#   예: mix(0.35, 0)   → (0.35, 0.35)
#       mix(0.35, 0.5) → (0.525, 0.175)
#       mix(0.8, 1.0)  → (1.0, 0.0)      (1.6, 0 → 1.6으로 나눔)
# =====================================================================
def mix(speed, steer):
    left, right = speed * (1 + steer), speed * (1 - steer)
    m = max(abs(left), abs(right), 1.0)                 # 1을 넘으면 큰 쪽이 1이 되도록
    return left / m, right / m


# =====================================================================
# [B2] 두 바퀴 값(-1 ~ 1) → 아두이노로 보낼 글자
#   -1 ~ 1로 자르고, ×255, 반올림해서 정수로, "M,왼쪽,오른쪽\n"
#   예: to_command(0.3678, 0.3070) → "M,94,78\n"
#       to_command(1.2, -2.0)      → "M,255,-255\n"
# =====================================================================
def to_command(left, right):
    l = int(round(max(-1.0, min(1.0, left)) * 255))
    r = int(round(max(-1.0, min(1.0, right)) * 255))
    return f"M,{l},{r}\n"


# =====================================================================
# [B5] seconds 동안 같은 명령을 0.1초마다 계속 보내고, 끝나면 정지 명령
#   link.send(글자) 로 보냄.  마지막에는 반드시 to_command(0, 0)
# =====================================================================
def drive_for(link, left, right, seconds):
    cmd = to_command(left, right)
    end = time.time() + seconds
    while time.time() < end:
        link.send(cmd)                                  # 0.1초마다 다시 보냄 (하트비트)
        time.sleep(0.1)
    link.send(to_command(0, 0))                         # 끝나면 반드시 정지


# ---------------------------------------------------------------------
# [제공] 아두이노가 계산할 PWM 예상 (스케치의 toPwm과 같은 수식)
#   반환: ("F" | "B" | "S", pwm)
# ---------------------------------------------------------------------
def expected_pwm(cmd, min_pwm=MIN_PWM, boost=0):
    cmd = max(-255, min(255, int(cmd)))
    if cmd == 0:
        return "S", 0
    effective_min = min(255, min_pwm + (boost if cmd > 0 else 0))
    pwm = effective_min + (abs(cmd) - 1) * (255 - effective_min) // 254     # map(|cmd|, 1, 255, MIN_PWM+boost, 255)
    return ("F" if cmd > 0 else "B"), pwm


# ---------------------------------------------------------------------
# [제공] 시리얼 연결
# ---------------------------------------------------------------------
class MotorLink:
    def __init__(self, port=None, baud=115200):
        import serial                                   # sudo apt install python3-serial
        ports = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
        self.port = port or (ports[0] if ports else None)
        if self.port is None:
            raise SystemExit("아두이노를 찾을 수 없음: USB 연결 확인 (ls /dev/ttyACM* /dev/ttyUSB*)")
        self.ser = serial.Serial(self.port, baud, timeout=0.5)
        time.sleep(2)                                   # 포트를 열면 아두이노가 재시작됨
        self.ser.reset_input_buffer()

    def send(self, text):
        self.ser.write(text.encode())

    def ask(self, text):
        """한 줄 보내고 한 줄 받기 (PING, D 명령용)"""
        self.ser.reset_input_buffer()
        self.send(text)
        return self.ser.readline().decode(errors="replace").strip()

    def close(self):
        try:
            self.send("M,0,0\n")
        finally:
            self.ser.close()


# ---------------------------------------------------------------------
# [제공] 키 입력으로 시험
# ---------------------------------------------------------------------
def main():
    link = MotorLink()
    print(f"연결: {link.port}   PING → {link.ask('PING' + chr(10)) or '(응답 없음)'}")
    print("w/a/d/s = 직진/왼쪽/오른쪽/후진,  +/- = 속도,  q = 종료  (입력 후 Enter)")
    speed = SPEED
    actions = {"w": ("직진", 0.0), "a": ("왼쪽", -STEER), "d": ("오른쪽", STEER)}
    try:
        while True:
            key = input(f"\n[속도 {speed:.2f}] > ").strip().lower()
            if key == "q":
                break
            if key in ("+", "="):
                speed = min(1.0, round(speed + 0.05, 2)); continue
            if key == "-":
                speed = max(0.05, round(speed - 0.05, 2)); continue
            if key in actions:
                name, steer = actions[key]
                left, right = mix(speed, steer)
            elif key == "s":
                name, steer, left, right = "후진", 0.0, -speed, -speed
            else:
                continue
            cmd = to_command(left, right)
            l, r = (int(v) for v in cmd.strip()[2:].split(","))
            print(f"  {name}: mix({speed:.2f}, {steer:+.2f}) = ({left:+.2f}, {right:+.2f})"
                  f"  →  {cmd.strip()}  →  예상 PWM {expected_pwm(l, MIN_PWM, LEFT_BOOST)} / {expected_pwm(r, MIN_PWM, RIGHT_BOOST)}")

            drive_for(link, left, right, 1.0)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


if __name__ == "__main__":
    main()
