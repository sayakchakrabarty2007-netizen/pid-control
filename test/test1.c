#include <Arduino.h>
#include <PID_v1.h>
#include <PID_AutoTune_v0.h>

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

#define POTENT_PIN A3

// Define Variables
double Setpoint, Input, Output;

// Tuning parameters (Start with Kp=2, Ki=5, Kd=1 and adjust)
double Kp, Ki, Kd;

// Initialize PID library
// DIRECT means if Input increases, Output decreases (Standard)
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

PID_ATune autoTune(&Input, &Output);
bool tuning = true;

void moveForwardWithOutput(double tuningOutput);
void moveForward();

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

  Setpoint = 0; // We want the error to be 0 (Perfectly Straight)
  
  // Turn the PID on
  myPID.SetMode(AUTOMATIC);
  
  // Set the output range to match your motor PWM (e.g., -50 to 50)
  myPID.SetOutputLimits(-50, 50);

  autoTune.SetNoiseBand(5);      // Ignore tiny jitter
  autoTune.SetOutputStep(30);    // How much power to use for the "wobble"
  autoTune.SetLookbackSec(2);

  Serial.begin(9600);
}

void loop() {
  if (tuning) {
    byte val = autoTune.Runtime();
    if (val != 0) { // If val is not 0, tuning is finished!
      tuning = false;
      Kp = autoTune.GetKp();
      Ki = autoTune.GetKi();
      Kd = autoTune.GetKd();
      
      // Update your actual PID with the new values
      myPID.SetTunings(Kp, Ki, Kd);
      tuning = false;
    }
    moveForwardWithOutput(Output);
  } else {
    // Normal PID operation
    moveForward();
  }
}

void moveForwardWithOutput(double tuningOutput) {
  int p1 = 150 - tuningOutput; 
  int p2 = 150 + tuningOutput;

  // Apply to motors
  digitalWrite(INA1, HIGH); digitalWrite(INB1, LOW);
  analogWrite(PWM_PIN1, constrain(p1, 0, 255));

  digitalWrite(INA2, HIGH); digitalWrite(INB2, LOW);
  analogWrite(PWM_PIN2, constrain(p2, 0, 255));
}
void moveForward() {
  Input = leftEncoderTicks - rightEncoderTicks;

  // Compute the PID output
  myPID.Compute();

  int p1 = 200 - Output; 
  int p2 = 200 + Output;

  // Apply to motors
  digitalWrite(INA1, HIGH); digitalWrite(INB1, LOW);
  analogWrite(PWM_PIN1, constrain(p1, 0, 255));

  digitalWrite(INA2, HIGH); digitalWrite(INB2, LOW);
  analogWrite(PWM_PIN2, constrain(p2, 0, 255));
}
