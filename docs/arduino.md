# 아두이노·모터 실습

## 스케치 선택

폴더명과 같은 이름의 .ino 파일을 Arduino IDE로 열어 업로드합니다.

| 스케치 | 용도 |
| --- | --- |
| [motor_serial](../src/arduino/motor_serial/motor_serial.ino) | cv_lab·dl_lab·data_tools 기본 제어 |
| [motor_serial_berrypi](../src/arduino/motor_serial_berrypi/motor_serial_berrypi.ino) | 베리파이 모터 제어 변형 |
| [motor_safety_berrypi](../src/arduino/motor_safety_berrypi/motor_safety_berrypi.ino) | 초음파·부저 충돌 방지 |
| [motor_lab](../src/arduino/motor_lab/motor_lab.ino) | TODO를 작성하는 모터 실습 |
| [motor_lab_v2](../src/arduino/motor_lab_v2/motor_lab_v2.ino) | 모터 실습 변형 |


## 배선·보정

기본 motor_serial의 모터 핀은 왼쪽 D3·D11, 오른쪽 D9·D10입니다. MIN_PWM은 출발 최소값, LEFT_BOOST/RIGHT_BOOST는 전진 보정, LEFT_DIR/RIGHT_DIR은 방향 보정입니다. 적용값은 선택한 스케치에서 확인하세요.

충돌 방지 스케치는 HC-SR04의 VCC→5V, GND→GND, Trig→D7, Echo→D8, 피에조→D5/GND를 사용합니다. 능동형 부저는 ACTIVE_BUZZER를 확인합니다. 거리·경고음 통신은 [OpenCV 주행](cv_lab.md)에 정리했습니다.

업로드 후 시리얼 모니터를 닫습니다. 기본 스케치는 115200bps로 PING/PONG, `M,<왼쪽>,<오른쪽>` 명령을 사용합니다. 값은 -255~255이며 음수는 후진입니다.
