#include <util/atomic.h> // For the ATOMIC_BLOCK macro

// ⚠️ GPIO 셋팅: 이전 코드와 동일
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
float eprev = 0; // P-Only 코드에서는 필요 없었지만, D 계산을 위한 변수를 초기화하여 안정성 확보
float eintegral = 0; // 적분항 누적 변수

void setup() {
  Serial.begin(115200);
  pinMode(ENCA, INPUT);
  pinMode(ENCB, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCA), readEncoder, RISING);

  pinMode(PWM, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  prevT = micros();
  lastTargetChangeT = millis();

  Serial.println("Starting PI-Only position control...");
  Serial.println("Target,Position"); // 시리얼 플로터 출력을 위한 헤더
}

void loop() {
  // 1. 주기적인 목표 위치 전환 로직 (이전 코드와 동일)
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
  // 2. PI-Only 제어 상수 (튜닝 필요)
  // =======================================================
  float kp = 1.5; // 비례 게인
  float ki = 0.05; // 적분 게인 (적절한 값으로 설정하여 잔류 오차 제거 효과 관찰)
  // Kd = 0.0

  // 시간차 계산
  long currT = micros();
  float deltaT = ((float)(currT - prevT)) / (1.0e6);
  prevT = currT;

  // 엔코더 위치 원자적으로 읽기
  int pos = 0;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    pos = posi;
  }

  // 오류(Error) 계산
  int e = target - pos; // 목표 - 현재 위치

  // =======================================================
  // 3. 적분항 누적 (Integral Term)
  // =======================================================
  eintegral = eintegral + e * deltaT;
  
  // ⚠️ 적분항 포화 방지 (Anti-windup): 선택적으로 추가
  // 적분항이 과도하게 커지는 것을 방지하여 시스템 안정성을 높임
  /*
  const float integral_limit = 500.0; 
  if (eintegral > integral_limit) {
    eintegral = integral_limit;
  } else if (eintegral < -integral_limit) {
    eintegral = -integral_limit;
  }
  */

  // 4. PI 제어 신호 계산
  float u = kp * e + ki * eintegral; // P 제어와 I 제어만 적용!

  // 모터 파워(PWM 값)와 방향 결정 (이전 코드와 동일)
  float pwr = fabs(u);
  if (pwr > 255) {
    pwr = 255;
  }

  int dir = 1; 
  if (u < 0) {
    dir = -1;
  }
  
  // 5. 모터에 신호 전달
  setMotor(dir, (int)pwr, PWM, IN1, IN2);

  // 이전 오류 저장 (D 계산에 사용되지는 않지만, 구조 유지를 위해 남겨둠)
  eprev = e;

  // 시리얼 모니터로 목표 위치와 현재 위치 출력
  Serial.print(target);
  Serial.print(",");
  Serial.println(pos);
}

// 모터 제어 함수 (이전 코드와 동일)
void setMotor(int dir, int pwmVal, int pwm, int in1, int in2) {
  if (dir == 1) {
    digitalWrite(in1, LOW);
    analogWrite(in2, pwmVal);
  } else if (dir == -1) {
    analogWrite(in1, pwmVal);
    digitalWrite(in2, LOW);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

// 엔코더 ISR (이전 코드와 동일)
void readEncoder() {
  int b = digitalRead(ENCB);
  if (b > 0) {
    posi++;
  } else {
    posi--;
  }
}