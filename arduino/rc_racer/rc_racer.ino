// =====================================================================
//  RC Racer — Arduino Uno (ATmega328P) 저수준 제어기   fw 2
//
//  두 가지 차체를 지원한다 (컴파일 옵션 DRIVE_DIFF):
//   * DRIVE_DIFF 1 (기본): 4륜 스키드 스티어 키트. 왼쪽/오른쪽 바퀴 속도 차로 회전.
//       L298N 2채널: 왼쪽 모터 2개 = OUT1/OUT2, 오른쪽 모터 2개 = OUT3/OUT4 (같은 쪽은 병렬)
//   * DRIVE_DIFF 0: 앞바퀴 서보 조향 RC카. 서보 1개 + 구동 모터 1채널 (H-bridge 또는 ESC)
//
//  * Pi 에서 10바이트 바이너리 명령 수신 — 논블로킹, String 미사용 (protocol.h)
//  * 100Hz 고정 주기 제어 (micros 스케줄러, 밀림 감지 시 overrun 카운트)
//  * 엔코더가 있으면 바퀴별 속도 PI + 피드포워드, 없으면 피드포워드(개루프) + 속도 모델 추정
//  * 엔코더 고장 감지: 출력을 내는데 300ms 동안 펄스가 없으면 모터 차단 (폭주 방지)
//  * 배터리 전압 보상 (HAS_VBAT 1 일 때 A0 실측, 0 이면 공칭 전압 고정)
//  * 50Hz 상태 회신 (Pi 의 첫 명령을 받은 뒤부터)
//  * Failsafe: 250ms 동안 유효 패킷 없으면 정지 (+ 서보 중앙)
//  * 시리얼 모니터 테스트 모드: Pi 명령을 받기 전에는 한 글자 명령(f/b/l/r/c/s/p/h)으로 단독 테스트
//
//  타이머 ISR 대신 loop() 의 micros 스케줄러를 쓰는 이유:
//   Servo 라이브러리가 Timer1 을 쓰고, 제어를 ISR 에서 돌리면 그동안 UART RX 인터럽트가
//   막혀 1Mbps 수신 바이트를 잃을 수 있다. loop 에는 블로킹 코드가 없으므로 지터 < 100us.
// =====================================================================
#include <Servo.h>
#include "protocol.h"

#define FW_VERSION 2

// ======================= 1) 차체 / 부품 선택 (먼저 이것부터 맞출 것) =======================
#define BAUD 1000000UL        // config.yaml serial.baud 와 같아야 함. 통신 오류가 나면 둘 다 115200
#define DRIVE_DIFF 1          // 1: 스키드 스티어(4륜 키트, L298N 2채널)  0: 서보 조향 + 모터 1채널
#define HAS_ENCODER 0         // 1: 휠 엔코더 있음 (폐루프).  ★ 엔코더가 없으면 반드시 0 ★
#define ENC_QUADRATURE 0      // 1: 엔코더 A/B 2채널로 방향 판별, 0: A 채널만 (방향은 명령 부호)
#define HAS_VBAT 0            // 1: A0 에 배터리 분압 회로(10k/4.7k) 연결함, 0: 없음 → 공칭 전압 사용  ★ 분압 회로를 빼면 0 ★
#define MOTOR_ESC 0           // (DRIVE_DIFF 0 일 때만) 1: ESC(서보 펄스), 0: H-bridge
#define INVERT_LEFT 0         // 앞으로 명령했는데 왼쪽 바퀴가 뒤로 돌면 1 (또는 모터 선 두 가닥을 바꿈)
#define INVERT_RIGHT 0        // 오른쪽 바퀴 반대 회전 시 1

// ======================= 2) 핀 (docs/01_HARDWARE_WIRING.md 배선표와 동일) =======================
// 모터 채널 0 = 왼쪽 (DRIVE_DIFF 0 이면 유일한 구동 모터)
const uint8_t PIN_PWM_L = 6;  // L298N ENA (점퍼 제거!) — Timer0 PWM 980Hz
const uint8_t PIN_L1 = 10;     // L298N IN1
const uint8_t PIN_L2 = 11;     // L298N IN2
// 모터 채널 1 = 오른쪽 (DRIVE_DIFF 1 일 때만)
const uint8_t PIN_PWM_R = 5;  // L298N ENB (점퍼 제거!) — Timer0 PWM 980Hz
const uint8_t PIN_R1 = 8;    // L298N IN3
const uint8_t PIN_R2 = 9;    // L298N IN4
// 서보 조향 차체 전용 (DRIVE_DIFF 0)
const uint8_t PIN_SERVO = 9;  // 조향 서보 신호
const uint8_t PIN_ESC = 10;   // ESC 신호 (MOTOR_ESC 1)
// 엔코더 (HAS_ENCODER 1)
const uint8_t PIN_ENC_L = 2;  // INT0: 왼쪽(또는 유일한) 엔코더 A
const uint8_t PIN_ENC_R = 3;  // INT1: 오른쪽 엔코더 A (DRIVE_DIFF 1)
const uint8_t PIN_ENC_LB = 4; // 왼쪽 B (ENC_QUADRATURE 1)
const uint8_t PIN_ENC_RB = A1;// 오른쪽 B (ENC_QUADRATURE 1)
const uint8_t PIN_VBAT = A0;  // 배터리 분압 (HAS_VBAT 1)

// ======================= 3) 물리 상수 (실측해서 바꿀 것) =======================
const float VBAT_DIVIDER = (10.0f + 4.7f) / 4.7f;   // 분압 저항 비 (최대 15.6V 측정)
const float VREF = 5.0f;
const float VBAT_NOMINAL = 9.0f;                     // HAS_VBAT 0 일 때 쓰는 전압 (AA 알카라인 6개 = 9V)
const float MM_PER_TICK = 2.5f;                      // 바퀴 둘레(mm) / (엔코더 PPR × 기어비)
const uint16_t SERVO_MIN = 1000, SERVO_MAX = 2000, SERVO_CENTER = 1500;

// ======================= 4) 제어 파라미터 =======================
const uint32_t PERIOD_US = 10000;     // 100Hz
const uint16_t FAILSAFE_MS = 250;
// 모터 모델: V = KV*v + KS*sign(v)  (피드포워드).  tools/calibrate_drive.py speed/fit 으로 측정
float KV = 0.0090f;    // V per mm/s    (TT 기어모터 + 65mm 바퀴 기준 초기값 — 실측 필요)
float KS = 4.5f;       // 정지마찰 보상 V (2026-12-23 실차: 43% 출력은 윙 소리만, 78% 에서 회전 → 저속에서도 약 75% 가 나오게)
float KP = 0.004f, KI = 0.02f;        // 엔코더 폐루프 이득
const float V_MAX_OUT = 8.0f;         // 모터 최대 인가 전압
const float BRAKE_V = 3.0f;           // 감속 시 역전압 제동 한계 (V)
const float TAU_OPEN = 0.15f;         // 엔코더 없을 때 속도 추정용 모터 시정수 (s)
const float ENC_FAULT_V = 2.0f;       // 이 전압 이상을 내는데
const uint32_t ENC_FAULT_US = 300000; // 이 시간 동안 엔코더 펄스가 없으면 고장
const int TEST_PWM = 150;             // 시리얼 모니터 테스트 출력 (0~255)
const uint16_t TEST_MS = 1500;        // 테스트 명령 유지 시간 → 자동 정지

#if DRIVE_DIFF
#define NS 2
#else
#define NS 1
#endif
const float DT = PERIOD_US * 1e-6f;

// ---------------- 상태 ----------------
#if !DRIVE_DIFF
Servo servo;
#if MOTOR_ESC
Servo esc;
#endif
#endif
CmdParser parser;
Cmd cmd = {0, SERVO_CENTER, 0, 0};
uint32_t last_rx_ms = 0;
uint16_t timeouts = 0;
uint8_t overruns = 0;
bool failsafe = true;
bool pi_mode = false;        // 첫 유효 바이너리 명령을 받으면 true → 테스트 모드 종료, 상태 회신 시작
bool enc_fault = false;

volatile int32_t enc_ticks[2] = {0, 0};
volatile uint32_t enc_last_us[2] = {0, 0};
volatile int8_t enc_dir[2] = {1, 1};

const uint8_t PWM_PIN[2] = {PIN_PWM_L, PIN_PWM_R};
const uint8_t IN_A[2] = {PIN_L1, PIN_R1};
const uint8_t IN_B[2] = {PIN_L2, PIN_R2};
const bool INVERT[2] = {INVERT_LEFT, INVERT_RIGHT};

float vbat = VBAT_NOMINAL;
float v_meas[2] = {0, 0};      // mm/s
float integ[2] = {0, 0};
int32_t ticks_prev[2] = {0, 0};
uint32_t tick_t_prev[2] = {0, 0};
uint32_t hi_since_ms[2] = {0, 0};
float odom_open[2] = {0, 0};   // 엔코더 없을 때 추정 오도메트리 (mm)
uint8_t fb_div = 0;
uint8_t fb_buf[FB_LEN];

// 시리얼 모니터 테스트 모드
char test_cmd = 0;
uint32_t test_until_ms = 0;
uint8_t ascii_prev = '\n';

// ---------------- 엔코더 ISR ----------------
void encL() {
#if ENC_QUADRATURE
  enc_ticks[0] += digitalRead(PIN_ENC_LB) ? -1 : 1;
#else
  enc_ticks[0] += enc_dir[0];
#endif
  enc_last_us[0] = micros();
}
void encR() {
#if ENC_QUADRATURE
  enc_ticks[1] += digitalRead(PIN_ENC_RB) ? -1 : 1;
#else
  enc_ticks[1] += enc_dir[1];
#endif
  enc_last_us[1] = micros();
}

// ---------------- 모터 출력 ----------------
float vbatEff() { return vbat > 5.0f ? vbat : 5.0f; }

// 채널 i 에 전압 u (부호 = 방향) 인가. 배터리 전압으로 나눠 duty 로 바꾼다.
void setSideVolts(uint8_t i, float u) {
  float duty = u / vbatEff();
  if (duty > 1.0f) duty = 1.0f;
  if (duty < -1.0f) duty = -1.0f;
  if (INVERT[i]) duty = -duty;
#if !DRIVE_DIFF && MOTOR_ESC
  esc.writeMicroseconds(1500 + (int)(duty * 500));
#else
  int pwm = (int)(fabs(duty) * 255.0f + 0.5f);
  if (pwm == 0) {                       // 단락 제동 (정지 유지)
    digitalWrite(IN_A[i], HIGH); digitalWrite(IN_B[i], HIGH); analogWrite(PWM_PIN[i], 255);
  } else {
    digitalWrite(IN_A[i], duty > 0 ? HIGH : LOW);
    digitalWrite(IN_B[i], duty > 0 ? LOW : HIGH);
    analogWrite(PWM_PIN[i], pwm);
  }
#endif
}

void allStop() {
  for (uint8_t i = 0; i < NS; i++) { integ[i] = 0; hi_since_ms[i] = 0; setSideVolts(i, 0); }
}

void readBattery() {
#if HAS_VBAT
  float v = analogRead(PIN_VBAT) * (VREF / 1023.0f) * VBAT_DIVIDER;
  if (v < 5.5f || v > 13.0f) v = VBAT_NOMINAL;  // 분압 회로 이상(빠짐·단선) → 공칭값 (출력 폭주 방지)
  vbat += 0.05f * (v - vbat);                   // 저역통과 (모터 전류 리플 제거)
#endif
}

// ---------------- 속도 추정 ----------------
void estimateSpeed(uint8_t i) {
  (void)i;
#if HAS_ENCODER
  noInterrupts();
  int32_t t = enc_ticks[i];
  uint32_t tl = enc_last_us[i];
  interrupts();
  int32_t dt_ticks = t - ticks_prev[i];
  if (dt_ticks != 0) {
    // M/T 방식: 틱 수 / (마지막 틱 시각 차) → 저속에서도 분해능 확보
    uint32_t dtu = tl - tick_t_prev[i];
    if (dtu > 0) v_meas[i] = dt_ticks * MM_PER_TICK * 1e6f / (float)dtu;
    tick_t_prev[i] = tl;
    ticks_prev[i] = t;
  } else {
    uint32_t since = micros() - tl;
    if (since > 100000UL) v_meas[i] = 0.0f;                    // 100ms 무펄스 = 정지
    else {
      float bound = MM_PER_TICK * 1e6f / (float)since;         // 다음 틱이 아직 안 왔다 = 이보다 느림
      if (fabs(v_meas[i]) > bound) v_meas[i] = (v_meas[i] > 0 ? bound : -bound);
    }
  }
#endif
}

// 엔코더 없을 때: 실제 인가 전압으로 모터 모델을 돌려 속도를 추정 (명령값을 그대로 믿지 않음 →
// 배터리가 약해 목표 속도에 못 미치면 오도메트리도 그만큼 덜 늘어난다)
void openLoopModel(uint8_t i, float u) {
  float ua = fabs(u);
  if (ua > vbatEff()) ua = vbatEff();
  float vm = ua > KS ? (ua - KS) / KV : 0.0f;
  if (u < 0) vm = -vm;
  v_meas[i] += (vm - v_meas[i]) * (DT / TAU_OPEN);
  odom_open[i] += v_meas[i] * DT;
}

// 채널 i 속도 제어 → 인가 전압
void driveSide(uint8_t i, float target) {
  enc_dir[i] = target >= 0 ? 1 : -1;
  float ff = (target == 0.0f) ? 0.0f : KV * target + (target > 0 ? KS : -KS);
#if HAS_ENCODER
  float e = target - v_meas[i];
  float u = ff + KP * e + KI * integ[i];
  bool sat_hi = u > V_MAX_OUT, sat_lo = u < -V_MAX_OUT;
  if (!((sat_hi && e > 0) || (sat_lo && e < 0))) integ[i] += e * DT;   // 안티와인드업
  if (target == 0.0f && fabs(v_meas[i]) < 30.0f) { integ[i] = 0; u = 0; }  // 정지 유지 = 단락제동
  // 같은 방향 주행 중 감속은 제한된 역전압 제동
  if (target >= 0) { if (u > V_MAX_OUT) u = V_MAX_OUT; if (u < -BRAKE_V) u = -BRAKE_V; }
  else { if (u < -V_MAX_OUT) u = -V_MAX_OUT; if (u > BRAKE_V) u = BRAKE_V; }
  // 엔코더 고장 감지: 큰 출력을 내는데 펄스가 계속 없음 → 측정 속도 0 이 적분을 키워 폭주하는 것을 막는다
  uint32_t now_ms = millis();
  if (fabs(u) > ENC_FAULT_V) {
    if (!hi_since_ms[i]) hi_since_ms[i] = now_ms | 1;
    noInterrupts();
    uint32_t tl = enc_last_us[i];
    interrupts();
    if (now_ms - hi_since_ms[i] > ENC_FAULT_US / 1000 && micros() - tl > ENC_FAULT_US) enc_fault = true;
  } else {
    hi_since_ms[i] = 0;
  }
  setSideVolts(i, u);
#else
  float u = ff;
  if (u > V_MAX_OUT) u = V_MAX_OUT;
  if (u < -V_MAX_OUT) u = -V_MAX_OUT;
  setSideVolts(i, u);
  openLoopModel(i, u);
#endif
}

// ---------------- 시리얼 모니터 테스트 모드 ----------------
void printHelp() {
  Serial.println(F("RC_RACER test mode (Pi not connected). Line ending: Newline"));
  Serial.println(F(" f=forward b=backward l=left r=right c=center/straight s=stop p=status h=help"));
  Serial.println(F(" each motion command stops by itself after 1.5 s (timeout check)"));
}

void printStatus() {
  Serial.print(F("fw=")); Serial.print(FW_VERSION);
  Serial.print(F(" drive=")); Serial.print(DRIVE_DIFF ? F("DIFF") : F("SERVO"));
  Serial.print(F(" enc=")); Serial.print(HAS_ENCODER);
  Serial.print(F(" vbat=")); Serial.print(vbat, 2); Serial.print(HAS_VBAT ? F("V(meas)") : F("V(nominal)"));
  Serial.print(F(" ticksL=")); Serial.print(enc_ticks[0]);
  Serial.print(F(" ticksR=")); Serial.print(enc_ticks[1]);
  Serial.print(F(" enc_fault=")); Serial.println(enc_fault);
}

void asciiFeed(uint8_t b) {
  if ((b == '\n' || b == '\r') && ascii_prev >= 'a' && ascii_prev <= 'z') {
    char c = (char)ascii_prev;
    if (c == 'h') printHelp();
    else if (c == 'p') printStatus();
    else if (c == 's') { test_until_ms = 0; allStop(); Serial.println(F("stop")); }
    else if (c == 'f' || c == 'b' || c == 'l' || c == 'r' || c == 'c') {
      test_cmd = c;
      test_until_ms = millis() + TEST_MS;
      Serial.print(F("test ")); Serial.println(c);
    }
  }
  ascii_prev = b;
}

void testStep() {
  uint32_t now = millis();
  if (!test_cmd && !test_until_ms) return;
  if ((int32_t)(now - test_until_ms) >= 0) {
    if (test_cmd) Serial.println(F("auto stop (timeout)"));
    test_cmd = 0; test_until_ms = 0;
    allStop();
#if !DRIVE_DIFF
    servo.writeMicroseconds(SERVO_CENTER);
#endif
    return;
  }
  float vt = TEST_PWM / 255.0f * vbatEff();
#if DRIVE_DIFF
  float l = 0, r = 0;
  if (test_cmd == 'f') { l = vt; r = vt; }
  else if (test_cmd == 'b') { l = -vt; r = -vt; }
  else if (test_cmd == 'l') { l = vt * 0.3f; r = vt; }     // 왼쪽으로 돈다 = 오른쪽 바퀴가 빠름
  else if (test_cmd == 'r') { l = vt; r = vt * 0.3f; }
  setSideVolts(0, l); setSideVolts(1, r);
#else
  if (test_cmd == 'l') servo.writeMicroseconds(SERVO_CENTER - 300);
  else if (test_cmd == 'r') servo.writeMicroseconds(SERVO_CENTER + 300);
  else if (test_cmd == 'c') servo.writeMicroseconds(SERVO_CENTER);
  float u = test_cmd == 'f' ? vt : test_cmd == 'b' ? -vt : 0.0f;
  setSideVolts(0, u);
#endif
}

// ---------------- 100Hz 제어 ----------------
void controlStep() {
  readBattery();
  for (uint8_t i = 0; i < NS; i++) estimateSpeed(i);
  if (!pi_mode) { testStep(); return; }

  uint32_t now_ms = millis();
  bool fs = (now_ms - last_rx_ms) > FAILSAFE_MS;
  if (fs && !failsafe) timeouts++;
  failsafe = fs;

#if !DRIVE_DIFF
  uint16_t us = failsafe ? SERVO_CENTER : constrain(cmd.steer_us, SERVO_MIN, SERVO_MAX);
  servo.writeMicroseconds(us);
#endif
  if (failsafe) { allStop(); return; }

  bool diff_cmd = (cmd.flags & F_DIFF) != 0;
  if (diff_cmd != (bool)DRIVE_DIFF) { allStop(); return; }   // Pi config 와 펌웨어 모드 불일치 → 구동 안 함
  int16_t d = (int16_t)cmd.steer_us;                         // 차동: 좌우 속도차 (mm/s 또는 PWM)
  (void)d;

  if (cmd.flags & F_RAW) {                  // 캘리브레이션: PWM 직접
#if DRIVE_DIFF
    setSideVolts(0, (cmd.speed - d) / 255.0f * vbatEff());
    setSideVolts(1, (cmd.speed + d) / 255.0f * vbatEff());
#else
    setSideVolts(0, cmd.speed / 255.0f * vbatEff());
#endif
    return;
  }
  if (!(cmd.flags & F_ENABLE)) { enc_fault = false; allStop(); return; }   // ENABLE 끈 명령 = 고장 해제
  if (enc_fault) { allStop(); return; }

#if DRIVE_DIFF
  driveSide(0, (float)cmd.speed - d);
  driveSide(1, (float)cmd.speed + d);
#else
  driveSide(0, (float)cmd.speed);
#endif
  if (enc_fault) allStop();
}

void sendFeedback() {
  float v = 0, od = 0;
  for (uint8_t i = 0; i < NS; i++) {
    v += v_meas[i];
#if HAS_ENCODER
    noInterrupts();
    int32_t t = enc_ticks[i];
    interrupts();
    od += t * MM_PER_TICK;
#else
    od += odom_open[i];
#endif
  }
  v /= NS; od /= NS;                        // 차체 중심 = 좌우 평균
  uint8_t fl = 0;
  if (HAS_ENCODER) fl |= FB_ENCODER;
  if (DRIVE_DIFF) fl |= FB_DIFF;
  if (HAS_VBAT) fl |= FB_VBAT;
  if (failsafe) fl |= FB_FAILSAFE;
  if (enc_fault) fl |= FB_ENC_FAULT;
  build_fb(fb_buf, cmd.seq, (int16_t)v, (int32_t)od, (uint16_t)(vbat * 1000), parser.crc_errors, timeouts, fl,
           overruns);
  if (Serial.availableForWrite() >= FB_LEN) Serial.write(fb_buf, FB_LEN);   // 버퍼 부족 시 건너뜀(블로킹 방지)
}

void setup() {
  Serial.begin(BAUD);
  for (uint8_t i = 0; i < NS; i++) {
    pinMode(IN_A[i], OUTPUT); pinMode(IN_B[i], OUTPUT); pinMode(PWM_PIN[i], OUTPUT);
  }
#if !DRIVE_DIFF
  servo.attach(PIN_SERVO);
  servo.writeMicroseconds(SERVO_CENTER);
#if MOTOR_ESC
  esc.attach(PIN_ESC);
  esc.writeMicroseconds(1500);
#endif
#endif
#if HAS_ENCODER
  pinMode(PIN_ENC_L, INPUT_PULLUP);
  pinMode(PIN_ENC_LB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), encL, RISING);
#if DRIVE_DIFF
  pinMode(PIN_ENC_R, INPUT_PULLUP);
  pinMode(PIN_ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), encR, RISING);
#endif
#endif
#if HAS_VBAT
  for (int i = 0; i < 20; i++) { float v = analogRead(PIN_VBAT) * (VREF / 1023.0f) * VBAT_DIVIDER;
    vbat = (v < 5.5f || v > 13.0f) ? VBAT_NOMINAL : v; }
#endif
  allStop();
  printStatus();
  printHelp();
}

void loop() {
  // 1) 수신: 들어온 바이트만 처리하고 바로 반환 (논블로킹)
  int n = Serial.available();
  while (n-- > 0) {
    uint8_t b = (uint8_t)Serial.read();
    Cmd c;
    if (parser.feed(b, c)) {
      if (!pi_mode) { pi_mode = true; test_cmd = 0; test_until_ms = 0; allStop(); }
      cmd = c;
      last_rx_ms = millis();
    } else if (!pi_mode) {
      asciiFeed(b);
    }
  }
  // 2) 100Hz 고정 주기 제어
  static uint32_t next_us = micros();
  uint32_t now = micros();
  if ((int32_t)(now - next_us) >= 0) {
    if ((int32_t)(now - next_us) > (int32_t)PERIOD_US) {   // 한 주기 이상 밀림
      if (overruns < 255) overruns++;
      next_us = now;
    }
    next_us += PERIOD_US;
    controlStep();
    if (pi_mode && ++fb_div >= 2) { fb_div = 0; sendFeedback(); }   // 50Hz 회신
  }
}
