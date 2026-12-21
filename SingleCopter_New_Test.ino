
/*
  MultiWiiCopter by Alexandre Dubus
  Modified & Simplified MultiWii version  by John Lee, Jan 2024
  Stable Code only for Arduino Nano, MPU-6050, RadioLink R8FM PPM Rx & T8S PPM Tx 
  RS2205 BLDC Motor, 15A ESC, 3S LiPo, 5045 Prop in SingleCopter Frame
  이 코드는 MPU6050_tockn 과 PPM 라이브러리가 포함되어야 정상 작동합니다.
  테스트 완료 - 작동 안정적
*/

#include <MPU6050_tockn.h>
#include <Wire.h>
#include "ppm.h"                    // Include the PPM library

#include <Servo.h>
Servo myservo1;
Servo myservo2;
Servo myservo3;
Servo myservo4;

MPU6050 mpu6050(Wire);

#define SERIAL_COM_SPEED  115200    // USB 포트 전송 속도

#define GYRO_ORIENTATION(X, Y, Z) {gyroADC[ROLL] =  Y; gyroADC[PITCH] = -X; gyroADC[YAW] = -Z;}    // Gyro
#define ACC_ORIENTATION(X, Y, Z)  {accADC[ROLL]  = -X; accADC[PITCH]  = -Y; accADC[YAW]  =  Z;}    // ACC 사용 시

/******** for the ESCs & TX Control  **********/
#define MINCOMMAND    1000          // 모터 정지 값
#define MINTHROTTLE   1150          // 시동 시 모터 최소 회전값  1180 Robit
#define MAXTHROTTLE   1900          // Throttle 최대 값
#define MINCHECK      1160          // 모터 최소 확인 값   1190
#define MAXCHECK      1900          // 모터 최대 확인 값   1900
#define MIDRC         1500          // RC 중간 값 

/********** RX PIN assignment ******/
#define RC_CHANS 8                  // RC 채널 8개 사용 (ROLL, PITCH, YAW, THROTTLE, AUX1, AUX2, AUX3, AUX4)

/*********** RC alias *****************/
#define ROLL       0
#define PITCH      1
#define YAW        2
#define THROTTLE   3
#define AUX1       4
#define AUX2       5
#define AUX3       6
#define AUX4       7

/*********** motor PIN & Control ************/
#define NUMBER_MOTOR  6             // 모터 수 -> 5로 변경

/********* for V BAT monitoring ******/
#define V_BATPIN       A0           // Analog PIN 0
#define VBATSCALE      127
#define VBATLEVEL2_3S  9.6          // 9.6V에서 RED LED ON 되도록 설정 ( vbat 범위  6 ~ 15 )

/*********** LED 관련 DEFINE ************/            
#define LEDPIN                     13
#define POWERPIN                   12

#define LEDPIN_PINMODE             pinMode (LEDPIN, OUTPUT);
#define LEDPIN_TOGGLE              PINB |= 1<<5;             //switch LEDPIN state
#define LEDPIN_OFF                 PORTB &= ~(1<<5);
#define LEDPIN_ON                  PORTB |= (1<<5);

#define POWERPIN_PINMODE           pinMode (POWERPIN, OUTPUT);     // RED LED ( Battery Monitoring )
#define POWERPIN_ON                digitalWrite(POWERPIN, HIGH);      // 8번의 경우 PORTB |= 1;              // PORTB |= 1<<4;
#define POWERPIN_OFF               digitalWrite(POWERPIN, LOW);       // 8번의 경우 PORTB &= ~1;             // PORTB &= ~(1<<4);

//#define ESC_CALIB_CANNOT_FLY 

/*********** Varialbles *****************/
static uint8_t MODE = 0;             // 비행모드 선택  ->  0 : Gyro Only ( Acro ) 모드,   Angle ( Attitude, Auto Level ) 모드   
static uint8_t LAND = 0;

static uint8_t PLEVEL;               // Angle Mode P Gain
static uint8_t ILEVEL;               // Angle Mode I Gain

static uint16_t previousTime;
static uint32_t currentTime;
static uint16_t cycleTime;           // this is the number in micro second to achieve a full loop
static uint16_t calibratingG;
static uint16_t calibratingA;

static uint8_t  armed = 0;

static int16_t gyroADC[3];
static int16_t gyroData[3] = {0, 0, 0};
static int16_t gyroZero[3] = {0, 0, 0};

static int16_t accADC[3];                    // ACC 사용 시
static int16_t accZero[3]  = {0, 0, 0};
static int16_t angle[3]    = {0, 0, 0};

static int32_t errorGyroI[3] = {0, 0, 0};
static int32_t errorAngleI[2] = {0, 0};

static int16_t acc_1G = 200;           // this is the 1G measured acceleration

static uint8_t kP[RC_CHANS], kI[RC_CHANS], kD[RC_CHANS];        // PID Gain

static int16_t rcCommand[RC_CHANS];    // interval [1000;2000] for THROTTLE and [-500;+500] for ROLL/PITCH/YAW
static int16_t rcData[RC_CHANS];       // interval [1000;2000]

static float vbat;                     //battery voltage in 0.1V steps
static uint8_t PWM_PIN[6] = {9, 10, 11, 3, 6, 5};
static int16_t axisPID[3];
static int16_t motor[6];

volatile uint8_t atomicPWM_PIN5_lowState;
volatile uint8_t atomicPWM_PIN5_highState;
volatile uint8_t atomicPWM_PIN6_lowState;
volatile uint8_t atomicPWM_PIN6_highState;

/**************** GYRO common part ****************/
void GYRO_Common() {
  
  static int16_t previousGyroADC[3] = {0, 0, 0};
  static int32_t g[3];
  uint8_t axis;

  if (calibratingG > 0) {                        // Gyro 캘리브레이션 ( 시작 시 + 사용 시 ) 
    for (axis = 0; axis < 3; axis++) {
      if (calibratingG == 400) g[axis] = 0;      // Reset g[axis] at start of calibration
      g[axis] += gyroADC[axis];                  // Sum up 400 readings
      gyroADC[axis] = 0;                         // Clear global variables for next reading
      gyroZero[axis] = 0;
      if (calibratingG == 1) {
        gyroZero[axis] = g[axis] / 400;
        blinkLED(10, 15, 3);              // 캘리브레이션 완료 시 LED Blink  ( 0.015초 간격으로 빠르게 10번 3회 반복 )
        errorGyroI[axis] = 0;             // 캘리브레이션 후 I 값 변화로 인한 경사 이륙현상을 방지            
      }
    }
    calibratingG--;                       // 400 -> 0 으로 
  }

  for (int axis = 0; axis < 3; axis++) {
     gyroADC[axis] = gyroADC[axis] - gyroZero[axis];
  }

}

/**************** ACC common part ****************/
void ACC_Common() {
  
  static int32_t a[3];

  if (calibratingA > 0) {
    for (uint8_t axis = 0; axis < 3; axis++) {
      if (calibratingA == 400) a[axis] = 0;            // Reset a[axis] at start of calibration
      a[axis] += accADC[axis];                         // Sum up 400 readings
      accADC[axis] = 0;                                // Clear global variables for next reading
      accZero[axis] = 0;
    }
    // Calculate average, shift Z down by acc_1G and store values in EEPROM at end of calibration
    if (calibratingA == 1) {
      accZero[ROLL]  = a[ROLL] / 400;
      accZero[PITCH] = a[PITCH] / 400;
      accZero[YAW]   = a[YAW] / 400 - acc_1G;
      blinkLED(10, 50, 5);                       // 캘리브레이션 완료 시 LED Blink  ( 0.05초 간격으로 빠르게 10번 5회 반복 )
      errorAngleI[ROLL] = 0;                     // 캘리브레이션 후 I 값 변화로 인한 경사 이륙현상을 방지
      errorAngleI[PITCH] = 0;
    }
    calibratingA--;
  }

  for (int axis = 0; axis < 3; axis++) {
     accADC[axis]  =  accADC[axis] - accZero[axis] ;
  }

}

/*********** Read RC Data ***********************/
void computeRC() {
  
  // Acquiring all the PPM channel values
  rcData[ROLL]      =   ppm.read_channel(1);
  rcData[PITCH]     =   ppm.read_channel(2);
  rcData[THROTTLE]  =   ppm.read_channel(3);
  rcData[YAW]       =   ppm.read_channel(4);
  rcData[AUX1]      =   ppm.read_channel(5);
  rcData[AUX2]      =   ppm.read_channel(6);
  rcData[AUX3]      =   ppm.read_channel(7);
  rcData[AUX4]      =   ppm.read_channel(8); 
  
}

/**************** Start of rcCommand Cal for Roll, Pitch, Yaw, Throttle ****************/
void annexCode() {       // rcData를 기초로 rcCommand 값 계산, rcCommand 는 PID 에서 목표값으로 error 계산에 사용 ( error = 목표값 - 현재값(gyro값) ) 
  
  uint16_t vbat10bits;
  uint8_t axis;
  uint16_t tmp;
    
  for (axis = 0; axis < 3; axis++) {
    tmp = min(abs(rcData[axis] - MIDRC), 500);     // rcData 범위 -> Roll : 997 ~ 1998, Pitch : 998 ~ 1990, Yaw : 1010 ~ 2000, Throttle : 999 ~ 1998

    if (tmp < 20) tmp = 0;        // 조종기값 변화에 기체가 민감하게 움직이지 않도록 Deadband 를 설정   20
    
    if (axis != 2) {              // 기본값의 경우는 ROLL : 219(좌) ~ 0(중) ~ 216(우),  PITCH : 207(상) ~ 0(중) ~ 220(하)
      if (MODE == 1) {
         rcCommand[axis] = map(tmp, 0, 500, 0, 150);   // ACC 모드는 스틱 반응이 너무 느리므로  100 ~ 220 사이 조정
      } else {
         rcCommand[axis] = map(tmp, 0, 500, 0, 100);   // Gyro Only 는 스틱움직임 너무 민감하므로 220 -> 100
      }
    } else { 
        rcCommand[axis] = tmp;    // 기본값의 경우는 YAW : 488(좌) ~ 0(중) ~ 498(우)
    }
    if (rcData[axis] < MIDRC) rcCommand[axis] = -rcCommand[axis];  // 1500 이하면 - 값  따라서 기본값의 경우 Roll : -219 ~ 216, Pitch : 207 ~ -220, Yaw : -490 ~ 498
  }

  // 산출된 rcCommand 범위 -> Roll : -100 ~ 99, Pitch : -100 ~ 99, Yaw : -490 ~ 498, Throttle : 1050 ~ 1900

/***************** 부가 기능 ( 배터리부족 시 강제 착륙, SOT 기능 ) *****************************************************/

  if ( LAND == 0 ) {
     rcCommand[THROTTLE] = constrain(rcData[THROTTLE], MINTHROTTLE, MAXTHROTTLE);     // Throttel 최대 및 최소 제한
  } else {              // 배터리 부족 시 강제 착륙
     rcCommand[THROTTLE] = rcCommand[THROTTLE] - 1;   // LAND = 1 빈도 많아지면 강제 착륙
     if (rcCommand[THROTTLE] < MINCHECK) rcCommand[THROTTLE] = MINTHROTTLE;
  }
  
/* SOT ( Switch On Takeoff ) 기능을 구현하려면 rcCommand에 rcData 대신에 Hovering Throttle 값을 넣음 */
  if ( rcData[AUX2] > 1500 ) {     // Throttle 중간 이하에 놓고, AUX2(CH6) 누르면 SOT 이륙
/*
     armed = 1;                    // 주의! 활성화하면 조종기 꺼질 경우 모터 회전함!!!
     rcCommand[THROTTLE] = rcCommand[THROTTLE] + 1;
     if (rcCommand[THROTTLE] > rcData[THROTTLE]) rcCommand[THROTTLE] = rcData[THROTTLE];
*/
  } else {
     rcCommand[THROTTLE] = constrain(rcData[THROTTLE], MINTHROTTLE, MAXTHROTTLE);     // Throttle 최대 및 최소 제한  // 꼭 필요 !!!
  }


/**************  Battery Monitoring & LED disp ***********************/
  vbat10bits = analogRead(V_BATPIN);
  vbat = 0.82 * vbat10bits / (VBATSCALE / 2);           // 1.5K + 1K, 10V 이하에서 Red LED 점멸

//  Serial.println(vbat);

  if (vbat < VBATLEVEL2_3S) {
     LEDPIN_ON;
//     LAND = 1;
  } else {
     LEDPIN_OFF;
//     LAND = 0;
  }

}

/**************** IMU part ****************/
void computeIMU () {
  
  uint8_t axis;
  static int16_t gyroADCprevious[3] = {0, 0, 0};
  int16_t gyroADCp[3];
  int16_t gyroADCinter[3];

  GYRO_ORIENTATION( mpu6050.getGyroX(), mpu6050.getGyroY(), mpu6050.getGyroZ());    // Gyro 값 읽어옴
  ACC_ORIENTATION( mpu6050.getAccX(), mpu6050.getAccY(), mpu6050.getAccZ());        // ACC 값 읽어옴  

  GYRO_Common();                         // Gyro 캘리브레이션
  ACC_Common();                          // ACC 캘리브레이션
  
  for (axis = 0; axis < 3; axis++)
    gyroADCp[axis] =  gyroADC[axis];

  annexCode();

  for (axis = 0; axis < 3; axis++) {             // Roll, Pitch, Yaw 에 대해 Gyro 값 계산 -> 보통 +- 100 이하, 급격한 움직임은 그 이상 ~ +- 500
    gyroADCinter[axis] =  gyroADC[axis] + gyroADCp[axis];
    gyroData[axis] = (gyroADCinter[axis] + gyroADCprevious[axis]) / 3; 
    gyroADCprevious[axis] = gyroADCinter[axis] / 2;
  }

}

/**************** Complimentary Filter ****************/
/* 상보필터 : 자이로 센서의 단점인 비행시간 경과 시 수평 오차 발생 현상을 가속도 센서로 보완 */
/* 가중치를 0.96 : 0.04 로 설정 */
void compFilter() {

  angle[ROLL] = 0.96 * (angle[ROLL] / 100 + gyroData[ROLL]) + 0.04 * mpu6050.getAccAngleX();
  angle[PITCH] = 0.96 * (angle[PITCH] / 100 + gyroData[PITCH]) + 0.04 * mpu6050.getAccAngleY();
  
}

/**************** Motor & Servo output part ****************/

void writeServos() {

  myservo1.write(motor[0] / 12);           // 9  우   75
  myservo2.write(motor[1] / 12);           // 10 전   75
  myservo3.write(250 - (motor[2] / 12));   // 11 후   175  서보 반대방향
  myservo4.write(250 - (motor[3] / 12));   // 3  좌   175  서보 반대방향
}

void writeMotors() {                       // [1000;2000] => [125;250]  // 핀 6, 5

/*
   for(uint8_t i=0; i < min(NUMBER_MOTOR, 4); i++)
     analogWrite(PWM_PIN[i], motor[i] >> 3);
*/
    
   #if (NUMBER_MOTOR == 6)                                          // 5로 변경하고 PIN6은 정리할 것
     atomicPWM_PIN5_highState = motor[5] / 8;                       // motor[5] 는 D5 임 ( 주의! )
     atomicPWM_PIN5_lowState = 255 - atomicPWM_PIN5_highState;
     atomicPWM_PIN6_highState = motor[4] / 8;                       // motor[4] 는 D6 임
     atomicPWM_PIN6_lowState = 255 - atomicPWM_PIN6_highState;
   #endif 
  
}

void writeAllMotors(int16_t mc) {  // Send commands to all motors
  for (uint8_t i = 0; i < NUMBER_MOTOR; i++)
    motor[i] = mc;
  
  writeMotors();
}

void initializeMotors() {
  
  for(uint8_t i=0; i < NUMBER_MOTOR; i++)
    pinMode(PWM_PIN[i], OUTPUT);
  writeAllMotors(1000);
  delay(300);

  TCCR0A = 0;                // normal counting mode // TCCR0A : Timer/Counter Control Register A 
  TIMSK0 |= (1<<OCIE0A);     // Enable CTC interrupt // Timer/Counter Interrupt Mask Register
  TIMSK0 |= (1<<OCIE0B);

//************** To calibrate all attached ESCs ****************

#if defined(ESC_CALIB_CANNOT_FLY)

  motor[5] = 2000;
  writeMotors();
  blinkLED(2, 20, 2);
  delay(4000);
  motor[5] = 1000;
  writeMotors();
  blinkLED(3, 20, 2);
  while (1) {
    delay(5000);
    blinkLED(4, 20, 2);
  }
  exit; // statement never reached
#endif

}

ISR(TIMER0_COMPA_vect) {
  
  static uint8_t state = 0;
  if (state == 0) {
    PORTD |= 1<<6;                          //digital PIN 6 high  // OCR0A 는 PIN 6  // 6번핀은 사용 안함
    OCR0A+= atomicPWM_PIN6_highState;       //250 x 4 microsecons = 1ms  // OCR0A : Output Compare Register A
    state = 1;
  } else if (state == 1) {
    OCR0A+= atomicPWM_PIN6_highState;
    state = 2;
  } else if (state == 2) {
    PORTD &= ~(1<<6); //digital PIN 6 low
    OCR0A+= atomicPWM_PIN6_lowState;
    state = 0;
  }
  
}

ISR(TIMER0_COMPB_vect) {                    //the same with digital PIN 6 and OCR0B counter
  
  static uint8_t state = 0;
  if (state == 0) {
    PORTD |= 1<<5;                          // OCR0B 는 PIN 5 
    OCR0B+= atomicPWM_PIN5_highState;
    state = 1;
  } else if (state == 1) {
    OCR0B+= atomicPWM_PIN5_highState;
    state = 2;
  } else if (state == 2) {
    PORTD &= ~(1<<5);
    OCR0B+= atomicPWM_PIN5_lowState;
    state = 0;
  }
}

/**************** LED part ****************/
void blinkLED(uint8_t num, uint8_t wait, uint8_t repeat) {
  uint8_t i, r;
  for (r = 0; r < repeat; r++) {
    for (i = 0; i < num; i++) {
      LEDPIN_ON; 
      delay(wait);
      LEDPIN_OFF;
    }
    delay(60);
  }
}

/**************** Init & Setup part ****************/
void setup() {
  
  Serial.begin(SERIAL_COM_SPEED);

  ppm.begin(2, false);          // Start the PPM function on PIN 2

  myservo1.attach(9);           // attaches the servo on pin 9 to the servo object
  myservo2.attach(10);
  myservo3.attach(11);
  myservo4.attach(3);
  
  Wire.begin();
  mpu6050.begin();
  mpu6050.calcGyroOffsets(true);

  LEDPIN_PINMODE;
  LEDPIN_OFF;
  POWERPIN_PINMODE;
  POWERPIN_OFF;
  
  initializeMotors();

  kP[ROLL] = 33; kI[ROLL] = 30; kD[ROLL] = 23;         // PID Gain   25  10  5
  kP[PITCH] = 33; kI[PITCH] = 30; kD[PITCH] = 23;
  kP[YAW]  = 65; kI[YAW]  = 45;  kD[YAW]  = 0;         // KP max. 65    15
  
  PLEVEL = 90;          // 90 값이 작을 수록 수평유지가 어려움   50
  ILEVEL = 20;          // 20 작으면 수평 유지 어렵고 미세 진동  20   10

  previousTime = micros();
  calibratingG = 400;

  pinMode(V_BATPIN, INPUT);
  
}

/**************** Main Loop ****************/
void loop () {
  
  static uint8_t rcDelayCommand;
  uint8_t axis, i;
  int16_t error;
  int32_t errorAngle;
  int16_t delta, deltaSum;
  int16_t PTerm, ITerm, DTerm;
  static int16_t lastGyro[3] = {0, 0, 0};  
  static int16_t delta1[3];
  static int16_t delta2[3];
  uint16_t maxMotor;
  static uint32_t rcTime  = 0;
  
  mpu6050.update();

/**************** Arm, Disarm, Calibration by Cotrol Stick **************/
  if (currentTime > rcTime ) {               // 50Hz
    rcTime = currentTime + 20000;

    computeRC();
  
    if (rcData[THROTTLE] < MINCHECK) {      // 만약 throttle이 최소면

      errorGyroI[ROLL] = 0; errorGyroI[PITCH] = 0; errorGyroI[YAW] = 0;
      rcDelayCommand++;

      // 시동전, YAW 왼쪽, PITCH 최소이고 0.4초 (rcDelayCommand = 20 => 20x20ms = 0.4s ) 지속이면 Gyro 캘리브레이션
      if (rcData[YAW] < MINCHECK && rcData[PITCH] < MINCHECK && armed == 0) {   // 시동 전, throttle = min, yaw = min (왼쪽), pitch = min  ---->  Gyro 캘리브레이션
        if (rcDelayCommand == 20) calibratingG = 400;
        
      } else if ( ( rcData[YAW] < MINCHECK )  && armed == 1) {      // YAW 스틱 오른쪽이고 시동 상태
        // 만약 시동 상태에서 YAW 스틱값이 최소(왼쪽) 상태가 0.4초가 되면 ---->  정지
        if (rcDelayCommand == 20) armed = 0;
        
        // 시동 전, YAW 최대 (오른쪽), PITCH값 최대 이하, 캘리브레이션 완료 상태가 0.4초가 되면 ---->  시동 
      } else if ( (rcData[YAW] > MAXCHECK) && rcData[PITCH] < MAXCHECK && armed == 0 && calibratingG == 0) {
        if (rcDelayCommand == 20) {
          armed = 1;
        }
        
      } else                             // rcDelayCommand 값 초기화
        rcDelayCommand = 0;
        
    } else if (rcData[THROTTLE] > MAXCHECK) {     // 만약 throttle 이 최대면
      if (rcData[YAW] < MINCHECK && rcData[PITCH] < MINCHECK  && armed == 0) {   // Calibrate ACC (throttle=max, yaw=left, pitch=min) ---->  Acc 캘리브레이션
        if (rcDelayCommand == 20) calibratingA = 400;
        rcDelayCommand++;
      }
    }

    /************ 비행모드 선택 확인 ******************/
    if (rcData[AUX1] > (MIDRC - 50)) {                    // CH5 값이 1450 보다 크면 Angle MODE, MIDRC로 하면 떨림
       MODE = 1;                                          // Angle Mode
    } else {
       MODE = 0;                                          // Acro Mode
    }
  
  }

  if (armed == 1) {
    POWERPIN_ON;
  } else {
    POWERPIN_OFF;
  }

/*
  Serial.print(armed);Serial.print("\t");
  Serial.print(rcData[ROLL]);Serial.print("\t");
  Serial.print(rcData[PITCH]);Serial.print("\t");
  Serial.print(rcData[THROTTLE]);Serial.print("\t");
  Serial.println(rcData[YAW]);
*/

  if ( MODE == 1) {                                        // 이 부분을 위에 포함시키면 롤링현상 발생 ( 주의! )
     compFilter();                                         // 상보필터 적용
  }
  
  computeIMU();

  currentTime = micros();
  cycleTime = currentTime - previousTime;                  // cycleTime 약 4000
  previousTime = currentTime;
  
/******************  Calcurate PID for Roll, Pitch, Yaw  *************************/
  for (axis = 0; axis < 3; axis++) {

    /* Roll & Pitch -121 ~ 121, Yaw -488 ~ 498, 0을 기준으로 gyroData 만큼 우측 올리면 + / 내리면 -, 앞쪽 올리면 + / 내리면 -, 시계방향 - / 반시계방향 +   */
    /* error = rcCommand(목표값) - gyroData 혹은 angle (현재값) */
    
    if ( MODE == 1 && axis < 2 ) {                         // MODE = 1, Angle (Gyro + ACC) 모드 Roll, Pitch

       errorAngle = rcCommand[axis] - angle[axis];
       
       PTerm = errorAngle * PLEVEL / 40;                   // default : / 100;      // PTerm 값만으로는 기체 흔들림  40
       
       errorAngleI[axis] = constrain(errorAngleI[axis] + errorAngle, -10000, +10000); //WindUp
       ITerm = (errorAngleI[axis] * ILEVEL) / 2000;        // 2000  // 약간의 ITerm 값이 있어야 흔들림 사라짐 ( 너무 크면 오히려 흔들림 )
       
    } else {                                               // MODE = 0,  Gyro Only 모드와 전체 YAW axis
      
       error = rcCommand[axis] - gyroData[axis];           // 원래 값은 50 * 10 * 8 = 4000 / 33  -> 121 - gyroData  // error = setpoint - input

       PTerm = error * kP[axis] / 40;                      // default : / 100;  // P = error * kP      40
       PTerm = constrain(PTerm, -500, +500);               // default : 400
        
       errorGyroI[axis]  = constrain(errorGyroI[axis] + error, -16000, +16000);

       ITerm = (errorGyroI[axis] * kI[axis]) / 1000;       // default : 1000 / 8   ( 변경 전 >> 6 )   1000 -> 제어 반응 속도 결정, 클수록 빠름  // I += kI * error * dt;

    }
         
    delta          = gyroData[axis] - lastGyro[axis];      // delta = 현재값 - 이전값
    lastGyro[axis] = gyroData[axis];
    deltaSum       = delta1[axis] + delta2[axis] + delta;
    delta2[axis]   = delta1[axis];
    delta1[axis]   = delta;

    DTerm = -((int32_t)deltaSum * kD[axis]) >> 5;          // / 3 / 8;     // ( default : >> 5 )    // D = -kD * (delta / dt)
           
    axisPID[axis] =  PTerm + ITerm + DTerm;                // PID 값을 더해 axisPID로

  }

/*
    Serial.print(PTerm);Serial.print("\t");  // +/- 100 이하, 좌/후 내리면 +값, 반대면 - 값으로 변하지만 다시 0으로 ( 지속되지 않음 )
    Serial.print(ITerm);Serial.print("\t");  // Throttle  Min 에서 +/- 6 이하, Throttle 올리면 +/- 10 이하 ( Max 50 ), 좌/후 내리면 + 값 지속, 반대면 - 값 지속
    Serial.println(DTerm);                   // 전체 +/- 50 이하, 외부 충격에 민감, 전후좌후 움직임만 천천히 하면 +/- 3 이하
    Serial.println(cycleTime);
    
    axisPID[PITCH] = 0;                      // - 값 전방, + 값 후방
    axisPID[ROLL] = 0;                       // - 값 우측, + 값 좌측
    axisPID[YAW] = 0;                        // - 값 반시계, + 값 시계방향
*/

/* 주의 RIGHT/LEFT 가 PITCH이고, FRONT/BACK 이 ROLL 임!! */
/* 서보모터 방향이 서로 반대이므로 한쪽 PITCH/ROLL 은 부호를 반대로 해야 함!! */

    motor[0] = 1550 - axisPID[PITCH] - axisPID[YAW];        //RIGHT     9   // 1550   PITCH
    motor[1] = 1490 + axisPID[ROLL] - axisPID[YAW];         //FRONT    10   // 1500   ROLL
    motor[2] = 1480 + axisPID[ROLL] + axisPID[YAW];         //BACK     11   // 1460   ROLL
    motor[3] = 1500 - axisPID[PITCH] + axisPID[YAW];        //LEFT      3   // 1580   PITCH
 
    motor[5] = rcCommand[THROTTLE];

  if ((rcData[THROTTLE]) <  MINCHECK) {                     // MINCHECK = 1115
     motor[5] = MINTHROTTLE;                                // 시동 후 모터 회전은 최소값은 (MINTHROTTLE = 1050 ) 으로
  }

  if (armed == 0) {

/*
     motor[0] = 1550;                                     // 값을 올리면 우측이 내려간다.   1560
     motor[1] = 1490;                                     // 값을 내리면 우측이 올라간다.   1460
     motor[2] = 1480;                                     // 값을 올리면 우측이 올라간다.   1420
     motor[3] = 1500;                                     // 값을 내리면 우측이 내려간다.   1430
*/

     motor[5] = MINCOMMAND;                                 //시동 전에는 Throttle값 1000 (정지)
  }

  writeServos();
  
  writeMotors();

}

/*********** 메인 루프 종료 *********************/
