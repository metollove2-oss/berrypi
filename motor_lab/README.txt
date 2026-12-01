모터 인터페이스 짝 코딩 실습 ( 2인 1조)

A: 아두이노 담당  motor_lab/motor_lab.ino   [A1] toPwm, setMotor  [A3] handleLine  [A4] 안전 장치
B: 파이썬 담당    motor_lab.py              [B1] mix  [B2] to_command  [B5] drive_for

순서
 1. 약속표 (인터페이스)를 함께 읽고 역할 정하기. 차는 바퀴가 바닥에 닿지 않게 띄우기.
 2. 혼자 시험
    A: Arduino IDE로 업로드 → 시리얼 모니터(115200, 새 줄)에서 PING, D,94,78 ... 입력
    B: python3 check_python.py   (아두이노 없이, 12개 모두 통과할 때까지)
 3. 합치기 (시리얼 모니터는 닫고, Pi에 아두이노 USB 연결)
       python3 check_pair.py
 4. 바퀴 시험
       python3 motor_lab.py      → w / a / d / s, + / -, q

준비: sudo apt install python3-serial
값 맞추기 (MIN_PWM, BOOST):
  - MIN_PWM은 양쪽 파일(motor_lab.ino, motor_lab.py) 모두 기본 120.
  - 한쪽 바퀴가 약해 직진이 휘면 전진 시 약한 쪽에 BOOST(5~15)를 더해 보정 (기본 0).
  - 값을 바꾸면 두 파일을 같이 수정하고 아래처럼 옵션을 주어 확인:
      python3 check_pair.py --min-pwm 125 --right-boost 10

실습이 끝나면
  linecar의 pi/test_motor.py 와 arduino/motor_serial/motor_serial.ino 를 열어 보세요.
  이 실습에서 만든 함수들이 그 파일의 어디에 들어 있는지 슬라이드의 대응표로 확인합니다.
