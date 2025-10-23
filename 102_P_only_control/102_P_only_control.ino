#include <util/atomic.h> // For the ATOMIC_BLOCK macro

// ⚠️ GPIO 셋팅: 위 코드와 동일
#define ENCA 2 // YELLOW (엔코더 A 채널 핀)
#define ENCB 3 // WHITE (엔코더 B 채널 핀)
#define PWM 9  // 모터 PWM 핀
#define IN2 6  // 모터 제어 핀 2
#define IN1 5  // 모터 제어 핀 1

// =======================================================
// 목표 위치 설정 (엔코더 펄스 수)
// =======================================================
const int TARGET_POS_LOW = 500;  // 90도에 해당하는 엔코더 값 (추정치)
const int TARGET_POS_HIGH = 1000; // 150도에 해당하는 엔코더 값 (추정치)

// 목표 위치 전환 관련 변수
long lastTargetChangeT = 0;
const long CHANGE_INTERVAL = 4000; // 4000ms (4초) 마다 목표 위치를 전환
int target = TARGET_POS_HIGH; // 초기 목표 위치

// PID 및 엔코더 변수
volatile int posi = 0; // 엔코더 위치
long prevT = 0;

void setup() {
  Serial.begin(115200);
  pinMode(ENCA, INPUT);
  pinMode(ENCB, INPUT);
  // ENCA 핀의 RISING 엣지에서 readEncoder 함수 호출
  attachInterrupt(digitalPinToInterrupt(ENCA), readEncoder, RISING);

  pinMode(PWM, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  // 초기 시간 설정
  prevT = micros();
  lastTargetChangeT = millis();

  Serial.println("Starting P-Only position control...");
  Serial.println("Target,Position"); // 시리얼 플로터 출력을 위한 헤더
}

void loop() {
  // =======================================================
  // 1. 주기적인 목표 위치 전환 로직
  // =======================================================
  if (millis() - lastTargetChangeT >= CHANGE_INTERVAL) {
    if (target == TARGET_POS_LOW) {
      target = TARGET_POS_HIGH;
    } else {
      target = TARGET_POS_LOW;
    }
    lastTargetChangeT = millis();
    Serial.print("Target changed to: ");
    Serial.println(target);
  }

  // =======================================================
  // 2. P-Only 제어 상수
  // =======================================================
  float kp = 2; // ⚠️ P 제어 성능에 따라 조정 필요. (너무 크면 진동 발생)
  // Ki = 0.0, Kd = 0.0

  // 엔코더 위치 원자적으로 읽기
  int pos = 0;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    pos = posi;
  }

  // 오류(Error) 계산
  int e = target - pos; // 목표 - 현재 위치

  // =======================================================
  // 3. P-Only 제어 신호 계산
  // =======================================================
  float u = kp * e; // P 제어만 적용!

  // 모터 파워(PWM 값)
  float pwr = fabs(u);
  if (pwr > 255) {
    pwr = 255;
  }

  // 모터 방향
  int dir = 1; // 1: 정방향, -1: 역방향
  if (u < 0) {
    dir = -1;
  }
  
  // 4. 모터에 신호 전달
  setMotor(dir, (int)pwr, PWM, IN1, IN2);

  // 시리얼 모니터로 목표 위치와 현재 위치 출력
  Serial.print(target);
  Serial.print(","); // 시리얼 플로터를 위해 콤마로 구분
  Serial.println(pos);
}

/**
 * 모터에 PWM 신호를 전달하고 방향을 설정하는 함수
 */
void setMotor(int dir, int pwmVal, int pwm, int in1, int in2) {
  // 모터 제어 로직 (위 코드와 동일)
  if (dir == 1) {
    digitalWrite(in1, LOW);
    analogWrite(in2, pwmVal);
  } else if (dir == -1) {
    analogWrite(in1, pwmVal);
    digitalWrite(in2, LOW);
  } else {
    // 모터 정지
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

/**
 * 엔코더 인터럽트 서비스 루틴 (ISR)
 * 엔코더의 펄스를 읽어 posi 변수를 증가/감소시킵니다.
 */
void readEncoder() {
  int b = digitalRead(ENCB);
  // A 채널 상승 시 B 채널 상태를 확인하여 회전 방향 결정
  if (b > 0) {
    posi++;
  } else {
    posi--;
  }
}