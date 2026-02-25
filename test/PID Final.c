#include <Arduino.h>
#include <QuickPID.h>
#include <EnableInterrupt.h>

// Define Pins
#define CH1_PIN 4
#define CH2_PIN 5
#define CH3_PIN 6
#define CH4_PIN 7

// Variables to store PWM widths (1000us to 2000us)
volatile uint16_t ch1_val = 1500;
volatile uint16_t ch2_val = 1500;
volatile uint16_t ch3_val = 1500;
volatile uint16_t ch4_val = 1500;

// Recording timestamps
uint32_t ch1_start, ch2_start, ch3_start, ch4_start;

// Interrupt Service Routines (ISRs)
void readCH1() { if (digitalRead(CH1_PIN)) ch1_start = micros(); else ch1_val = micros() - ch1_start; }
void readCH2() { if (digitalRead(CH2_PIN)) ch2_start = micros(); else ch2_val = micros() - ch2_start; }
void readCH3() { if (digitalRead(CH3_PIN)) ch3_start = micros(); else ch3_val = micros() - ch3_start; }
void readCH4() { if (digitalRead(CH4_PIN)) ch4_start = micros(); else ch4_val = micros() - ch4_start; }

//For first motor
#define PIN1_A 2
#define PIN1_B 8
#define PWM_PIN1 5
#define INA1 11
#define INB1 10

//For second motor
#define PIN2_A 3
#define PIN2_B 9
#define PWM_PIN2 6
#define INA2 12
#define INB2 13

volatile int leftEncoderTicks = 0;
volatile int rightEncoderTicks = 0;

// Define Variables
float Setpoint, Input, Output;
float Kp = 10.0, Ki = 0.2, Kd = 1.1;

// Initialize PID library
// DIRECT means if Input increases, Output decreases (Standard)
QuickPID myPID(&Input, &Output, &Setpoint);

void moveForwardWithOutput(double tuningOutput);
void moveForward();
void turn90DegreesRight();

void readEncoder1(){
  leftEncoderTicks++;
}

void readEncoder2(){
  rightEncoderTicks++;
}

void setup() {

  pinMode(PIN1_A, INPUT);
  pinMode(PIN1_B, INPUT);
  pinMode(PWM_PIN1, OUTPUT);
  pinMode(INA1, OUTPUT);
  pinMode(INB1, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(PIN1_A), readEncoder1, RISING);

  pinMode(PIN2_A, INPUT);
  pinMode(PIN2_B, INPUT);
  pinMode(PWM_PIN2, OUTPUT);
  pinMode(INA2, OUTPUT);
  pinMode(INB2, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(PIN2_A), readEncoder2, RISING);

  myPID.SetTunings(Kp, Ki, Kd); 
  myPID.SetMode(QuickPID::Control::manual);
  myPID.SetMode(QuickPID::Control::automatic); // Turn back on (clears the I-term)
  myPID.SetOutputLimits(-20, 20);

  myPID.SetProportionalMode(QuickPID::pMode::pOnError);
  myPID.SetDerivativeMode(QuickPID::dMode::dOnMeas);

  Serial.begin(9600);

  noInterrupts();      // Temporarily pause interrupts to ensure a clean reset
  leftEncoderTicks = 0;
  rightEncoderTicks = 0;
  Input = 0;
  Setpoint = 0;
  interrupts();

  pinMode(CH1_PIN, INPUT_PULLUP);
  pinMode(CH2_PIN, INPUT_PULLUP);
  pinMode(CH3_PIN, INPUT_PULLUP);
  pinMode(CH4_PIN, INPUT_PULLUP);

  // Enable interrupts on all 4 pins
  enableInterrupt(CH1_PIN, readCH1, CHANGE);
  enableInterrupt(CH2_PIN, readCH2, CHANGE);
  enableInterrupt(CH3_PIN, readCH3, CHANGE);
  enableInterrupt(CH4_PIN, readCH4, CHANGE);
}

void loop() {
  for (int j=0; j<4; j++){
    for (int i=0; i<50; i++){
      moveForward();
      Serial.println(i);
    }
    turn90DegreesRight();
    for (int i=0; i<50; i++){
      moveForward();
    }
  }
}

void moveForward(){
  Input = leftEncoderTicks - rightEncoderTicks;
  myPID.SetTunings(Kp, Ki, Kd);
  myPID.Compute();
  Serial.println(Setpoint - Input);

  double p1 = 230 + Output; 
  double p2 = 230 - Output;

  digitalWrite(INA1, HIGH); digitalWrite(INB1, LOW);
  analogWrite(PWM_PIN1, constrain(p1, -255, 255));

  digitalWrite(INA2, HIGH); digitalWrite(INB2, LOW);
  analogWrite(PWM_PIN2, constrain(p2, -255, 255));

}

void turn90DegreesRight() {
  // 1. Reset encoder counts
  noInterrupts();
  leftEncoderTicks = 0;
  rightEncoderTicks = 0;
  interrupts();

  Setpoint = 430; // Our calculated target
  myPID.SetOutputLimits(-20, 20); // Limit power for a controlled turn

  while (true) {
    // We use the average of both wheels to track progress
    Input = (abs(leftEncoderTicks) + abs(rightEncoderTicks)) / 2.0;

    if (myPID.Compute()) {
      // p1 (Left) goes forward, p2 (Right) goes backward
      int p1 = 230 + Output; // Base turning speed + PID adjustment
      int p2 = -230 + Output;

      // Motor 1 (Left) Forward
      digitalWrite(INA1, HIGH); digitalWrite(INB1, LOW);
      analogWrite(PWM_PIN1, constrain(abs(p1), 0, 255));

      // Motor 2 (Right) Backward
      digitalWrite(INA2, LOW); digitalWrite(INB2, HIGH);
      analogWrite(PWM_PIN2, constrain(abs(p2), 0, 255));
    }

    // Exit when we reach the target
    if (Input >= Setpoint) break;
  }

  // Brake
  analogWrite(PWM_PIN1, 0);
  analogWrite(PWM_PIN2, 0);
  delay(50);
}
