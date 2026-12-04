"""speed_lcd.py - Serial LCD 1602 속도계 (라즈베리파이에서 직접 출력)

  수업 실습 7의 Serial LCD 1602 v3.0을 '파이'의 UART에 연결해 속도 · 바퀴 세기 · 충돌 구간을 보여 준다.
  cv_lab.py · dl_lab.py · data_tools/collect_cv.py가 이 파일을 불러 쓴다 (저장소 맨 위에 둠).

  왜 아두이노가 아니라 파이에 연결하나
    수업 예제는 LCD Rx를 아두이노 D1(TX)에 꽂는데, D1은 파이와 USB로 통신하는 선과 같은 선이다.
    → LCD가 파이로 가는 R,<거리> 메시지를 받아 버리고, 속도도 115200 ≠ LCD 9600이라 맞지 않는다.
    SoftwareSerial로 다른 핀을 쓰면 글자를 보내는 동안 인터럽트가 꺼져 파이가 보내는 M 명령을 잃어버린다.
    그래서 아두이노 스케치는 그대로 두고, LCD는 파이의 남는 UART로 따로 보낸다.

  배선 (파이 4 / 5 공통, 40핀 번호)
    LCD +   → 2번 핀 (5V)
    LCD −   → 6번 핀 (GND)
    LCD Rx  → 8번 핀 (GPIO14, TXD)
    LCD Tx  → 연결하지 않음 (5V 신호가 파이 3.3V 핀에 들어가면 고장)
  파이 설정 (한 번만)
    sudo raspi-config → Interface Options → Serial Port
      → "login shell over serial?" No → "serial port hardware enabled?" Yes → 재부팅
    확인: ls -l /dev/serial0

  화면 (16 x 2)
    SPD 35% ###         ← 지금 바퀴에 보내는 평균 세기(%) + 막대 8칸 (FULL_CM_S를 재 두면 cm/s)
    L  94 R  78 SAFE    ← 왼쪽 · 오른쪽 바퀴 명령(−255~255)과 충돌 구간 (SAFE/SLOW/STOP/EMRG/----)

  주의: 바퀴 회전을 재는 센서(엔코더)가 없어서 '실제로 잰 속도'가 아니라 '보내는 명령 기준 속도'다.
        cm/s로 보고 싶으면 FULL_CM_S에 '명령 100%로 달릴 때의 속도'를 재서 넣는다 (아래 설명).
"""
import threading
import time

LCD_PORT = "/dev/serial0"   # 파이 UART (GPIO14). USB-시리얼 변환기를 쓰면 "/dev/ttyUSB0"
LCD_BAUD = 9600             # Serial LCD 1602 v3.0 기본값 (수업 실습 7)
LCD_PERIOD = 0.3            # 화면 갱신 간격 (초). 9600bps는 초당 960글자라 너무 자주 보내지 않는다
FULL_CM_S = None            # 명령 100%일 때의 실제 속도 (cm/s). None이면 % 로 표시
#   재는 법: cv_lab에서 speed를 1.0이 아닌 평소 값(예: 0.35)으로 두고 '직진 시험 2초' → 간 거리(cm)를 자로 잰다
#           FULL_CM_S = 간 거리 / 2 / speed   (예: 0.35로 2초에 42cm → 42 / 2 / 0.35 = 60)

ZONE_SHORT = {"SAFE": "SAFE", "CAUTION": "SLOW", "DANGER": "STOP", "EMERG": "EMRG", "NOSENSOR": "----"}


def speed_lines(left, right, zone=None, dist_cm=None, full_cm_s=FULL_CM_S):
    """바퀴 명령(−1~1) → LCD 두 줄 (각 16글자). 순수 함수라 check_lcd.py로 확인
    1줄: "SPD 35% ###     "  평균 세기 % (또는 cm/s) + 막대 8칸
    2줄: "L  94 R  78 SAFE"  바퀴 명령 0~255 + 충돌 구간 (거리는 웹 화면에)"""
    pct = min(100.0, (abs(left) + abs(right)) / 2 * 100)      # 평균 세기 %
    bars = int(round(pct / 100 * 8))                          # 막대 0 ~ 8칸
    if full_cm_s:
        head = f"{pct / 100 * full_cm_s:3.0f}cm/s "           # " 21cm/s " (8글자)
    else:
        head = f"SPD{pct:3.0f}% "                             # "SPD 35% " (8글자)
    line1 = head + "#" * bars
    l, r = int(round(left * 255)), int(round(right * 255))
    tail = ZONE_SHORT.get(zone, "") if zone else ""
    line2 = f"L{l:4d} R{r:4d} {tail}"
    return line1[:16].ljust(16), line2[:16].ljust(16)


class SpeedLcd:
    """백그라운드에서 최신 값만 LCD에 씀. 포트를 못 열면 한 번 알리고 아무것도 안 함 (주행에는 영향 없음)"""

    def __init__(self, port=LCD_PORT, baud=LCD_BAUD, period=LCD_PERIOD, full_cm_s=FULL_CM_S):
        self.ser, self.period, self.full = None, period, full_cm_s
        self.state, self.shown = None, [None, None]
        self.lock, self.stop = threading.Lock(), False
        try:
            import serial
            self.ser = serial.Serial(port, baud, timeout=0, write_timeout=1)
            self._cmd("$CLEAR")
            time.sleep(0.05)
            print(f"속도계 LCD: {port} ({baud}bps)")
        except Exception as e:
            print(f"속도계 LCD 없음 ({port}: {e}) → LCD 없이 계속. 배선 · raspi-config Serial Port 확인")
            self.ser = None
            return
        threading.Thread(target=self._run, daemon=True).start()

    def _cmd(self, text):
        self.ser.write((text + "\r\n").encode("ascii", "replace"))

    def update(self, left, right, zone=None, dist_cm=None):
        """주행 반복에서 매 프레임 불러도 됨 (실제 전송은 LCD_PERIOD마다)"""
        with self.lock:
            self.state = (left, right, zone, dist_cm)

    def _run(self):
        while not self.stop:
            time.sleep(self.period)
            with self.lock:
                st = self.state
            if st is None:
                continue
            lines = speed_lines(*st, full_cm_s=self.full)
            try:
                for i, text in enumerate(lines):
                    if text != self.shown[i]:                 # 바뀐 줄만 다시 씀 (깜빡임 · 전송량 줄이기)
                        self._cmd(f"$GO {i + 1} 1")
                        self._cmd(f"$PRINT {text}")
                        self.shown[i] = text
            except Exception as e:
                print("속도계 LCD 쓰기 실패 → LCD 끔:", e)
                return

    def close(self):
        self.stop = True
        if self.ser:
            try:
                time.sleep(self.period)
                self._cmd("$CLEAR")
                self._cmd("$GO 1 1")
                self._cmd("$PRINT STOPPED")
                self.ser.close()
            except Exception:
                pass


def open_lcd():
    """저장소 어디서 실행해도 같은 방법으로 쓰기 위한 도우미"""
    return SpeedLcd()
