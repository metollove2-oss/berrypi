/*
 * motor_lab.ino - 모터 인터페이스 짝 코딩 실습 [아두이노 담당]
 *
 * 할 일: [A1] toPwm, setMotor   [A3] handleLine   [A4] loop의 안전 장치
 * 나머지 [제공] 부분은 고치지 않음. 함수 하나를 끝낼 때마다 업로드해서 시리얼 모니터로 시험.
 *
 * 약속 (Pi ↔ Arduino)
 *   115200bps, 한 명령 = 한 줄, 끝은 '\n'
 *   M,<왼쪽>,<오른쪽>   두 바퀴 세기 -255 ~ 255 (음수 = 후진, 0 = 정지)
 *   PING                → PONG
 *   D,<왼쪽>,<오른쪽>   (시험용) 모터는 돌리지 않고 계산한 방향·PWM만 출력  예: D F 169 F 160
 *   0.5초 동안 M 명령이 없으면 자동 정지
 *
 * 매개변수 (M, D 공통)
 *   <왼쪽>, <오른쪽> : 정수(int, 10진수, +/- 부호 가능), 유효 범위 -255 ~ 255
 *                      범위 밖은 ±255로 잘라서 처리, 소수 · 16진수 · 숫자 1개뿐인 줄은 무시
 *   명령 글자는 대문자 M / D / PING, 줄 맨 앞에 공백 없이, 한 줄 최대 31글자
 *
 * 배선 (L9110S) : 주파수가 같은 핀 사용 (490Hz)
 *   D3 = A-IA, D11 = A-IB (왼쪽)    D9 = B-IA, D10 = B-IB (오른쪽)    GND 공통
 */

const int L_IA = 3,  L_IB = 11;    // 왼쪽 바퀴
const int R_IA = 9,  R_IB = 10;    // 오른쪽 바퀴
const int MIN_PWM = 120;           // 바퀴가 출발하는 PWM (test_motor.py --pwm으로 측정한 값 + 여유)
const unsigned long TIMEOUT_MS = 500;
const int LEFT_DIR = 1, RIGHT_DIR = 1;     // 바퀴가 반대로 돌면 -1
const int LEFT_BOOST = 0, RIGHT_BOOST = 0; // 전진 시 한쪽 모터가 약하면 5~15로 보정

char buf[32];
int len = 0;
unsigned long lastCmd = 0;   // 마지막 M 명령을 받은 시각 (ms)
bool stopped = true;         // 지금 두 바퀴가 멈춰 있는지

// =====================================================================
// [A1] 명령 크기(0 ~ 255) → 실제 PWM  (한쪽 모터가 약할 때 boost로 출발점 보정)
//   0이면 0 (정지), 1 ~ 255이면 (MIN_PWM + boost) ~ 255로 옮김
//   예 (MIN_PWM = 120):
//     toPwm(0, 0)   = 0
//     toPwm(1, 0)   = 120,  toPwm(94, 0)   = 169,  toPwm(255, 0)   = 255  (기본)
//     toPwm(1, 10)  = 130,  toPwm(94, 10)  = 175,  toPwm(255, 10)  = 255  (boost = 10 적용 시)
// =====================================================================
int toPwm(int mag, int boost = 0) {
  // TODO A1: map() 사용 가능. map(값, 입력최소, 입력최대, 출력최소, 출력최대)
  //          0일 때는 어떻게 해야 할지 생각해 보기 (출력최소는 MIN_PWM + boost, 255 넘지 않게)
  return 0;
}

// =====================================================================
// [A1] 바퀴 하나 돌리기: speed -255 ~ 255
//   speed > 0  전진: IA = PWM,  IB = LOW  (전진일 때만 boost 적용)
//   speed < 0  후진: IA = LOW,  IB = PWM  (후진은 boost 없이 0 적용)
//   speed = 0  정지: IA = LOW,  IB = LOW
// =====================================================================
void setMotor(int ia, int ib, int speed, int boost = 0) {
  // TODO A1: speed를 -255 ~ 255로 자르고, toPwm으로 세기를 구한 뒤
  //          부호에 따라 analogWrite / digitalWrite
  //          (힌트: constrain, abs, 전진일 때만 boost 전달)
}

// [제공] 두 바퀴 돌리기
void drive(int left, int right) {
  setMotor(L_IA, L_IB, left * LEFT_DIR, LEFT_BOOST);
  setMotor(R_IA, R_IB, right * RIGHT_DIR, RIGHT_BOOST);
  stopped = (left == 0 && right == 0);
}

// =====================================================================
// [A3] 한 줄 명령 처리
//   "M,94,78" → drive(94, 78) 하고 lastCmd에 지금 시각 기록
//   "PING"    → "PONG" 출력
//   그 밖의 줄은 무시
// =====================================================================
void handleLine(char *line) {
  // TODO A3: "M,%d,%d" 형식이면 두 숫자를 꺼내 drive, 그리고 lastCmd = millis()
  //          "PING"이면 Serial.println("PONG")
  //          (힌트: sscanf는 꺼낸 숫자의 개수를 돌려줌, 글자 비교는 strcmp)
}

// ---------------------------------------------------------------------
// [제공] 시험용 D 명령: 모터를 돌리지 않고 toPwm 결과만 출력
//   D,94,78  →  "D F 169 F 160"   (F 전진, B 후진, S 정지)
// ---------------------------------------------------------------------
void printWheel(int s, int boost = 0) {
  s = constrain(s, -255, 255);
  if (s > 0)      { Serial.print("F "); Serial.print(toPwm(s, boost)); }
  else if (s < 0) { Serial.print("B "); Serial.print(toPwm(-s, 0)); }
  else            { Serial.print("S "); Serial.print(toPwm(0)); }   // 0이면 toPwm(0)도 0이어야 함
}

bool debugLine(char *line) {
  int l, r;
  if (sscanf(line, "D,%d,%d", &l, &r) != 2) return false;
  Serial.print("D ");
  printWheel(l * LEFT_DIR, LEFT_BOOST);
  Serial.print(" ");
  printWheel(r * RIGHT_DIR, RIGHT_BOOST);
  Serial.println();
  return true;
}

// [제공] 글자를 모아 한 줄이 되면 true (A2)
bool readLine() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      buf[len] = '\0';
      len = 0;
      return true;
    } else if (c != '\r' && len < (int)sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
  return false;
}

void setup() {
  int pins[] = {L_IA, L_IB, R_IA, R_IB};
  for (int i = 0; i < 4; i++) pinMode(pins[i], OUTPUT);
  drive(0, 0);
  Serial.begin(115200);
  Serial.println("READY");
}

void loop() {
  if (readLine()) {
    if (!debugLine(buf)) handleLine(buf);
  }

  // ===================================================================
  // [A4] 안전 장치: 움직이는 중에 TIMEOUT_MS 동안 M 명령이 없으면 정지
  // ===================================================================
  // TODO A4: (힌트: stopped, millis(), lastCmd, TIMEOUT_MS)

}
