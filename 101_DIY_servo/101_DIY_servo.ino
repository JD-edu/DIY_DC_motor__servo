#include <util/atomic.h> // For the ATOMIC_BLOCK macro

#define ENCA 2 // YELLOW (엔코더 A 채널 핀)
#define ENCB 3 // WHITE (엔코더 B 채널 핀)
#define PWM 9  // 모터 PWM 핀
#define IN2 6  // 모터 제어 핀 2
#define IN1 5  // 모터 제어 핀 1

// =======================================================
// ⚠️ 1. 사용 환경에 맞게 이 목표 위치 값을 반드시 조정하세요.
// 이 값들은 엔코더 펄스 수로, 90도와 150도에 해당한다고 가정합니다.
// 예: 90도 = 500 펄스, 150도 = 1000 펄스
// =======================================================
const int TARGET_POS_LOW = 500;   // 90도에 해당하는 엔코더 값 (추정치)
const int TARGET_POS_HIGH = 1000; // 150도에 해당하는 엔코더 값 (추정치)

// 목표 위치 전환 관련 변수
long lastTargetChangeT = 0;
const long CHANGE_INTERVAL = 3000; // 3000ms (3초) 마다 목표 위치를 전환
int target = TARGET_POS_HIGH; // 초기 목표 위치

// PID 및 엔코더 변수
volatile int posi = 0; // 엔코더 위치
long prevT = 0;
float eprev = 0;
float eintegral = 0;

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

  Serial.println("Starting position control...");
}

void loop() {
  // =======================================================
  // 2. 주기적인 목표 위치 전환 로직 추가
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

  // PID 상수 (제어 성능에 따라 조정 필요)
  float kp = 1.0; //1.0;
  float kd = 20.0; //0.025;
  float ki = 0.0; //0.0;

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
  int e = target - pos; // 목표 - 현재 위치로 변경 (u의 부호와 일치시키기 위해)

  // 미분(Derivative)
  float dedt = (e - eprev) / (deltaT);

  // 적분(Integral)
  eintegral = eintegral + e * deltaT;

  // 제어 신호 (PID 계산)
  float u = kp * e + kd * dedt + ki * eintegral;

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
  
  // 3. 모터에 신호 전달
  setMotor(dir, (int)pwr, PWM, IN1, IN2);

  // 이전 오류 저장
  eprev = e;

  // 시리얼 모니터로 목표 위치와 현재 위치 출력
  Serial.print(target);
  Serial.print(" ");
  Serial.print(pos);
  Serial.println();
}

/**
 * 모터에 PWM 신호를 전달하고 방향을 설정하는 함수
 */
void setMotor(int dir, int pwmVal, int pwm, int in1, int in2) {
  //analogWrite(pwm, pwmVal);
  if (dir == 1) {
    digitalWrite(in1, LOW);
    //digitalWrite(in2, HIGH);
    analogWrite(in2, pwmVal);
  } else if (dir == -1) {
    analogWrite(in1, pwmVal);
    //digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else {
    // dir이 0이거나 다른 값일 경우 모터 정지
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