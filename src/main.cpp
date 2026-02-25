#include <Arduino.h>
#include <QuickPID.h>
#include <EnableInterrupt.h>

// Define Pins
#define CH1_PIN A3
#define CH3_PIN A4
#define CH7_PIN A5

// Variables to store PWM widths (1000us to 2000us)
volatile uint16_t ch1_val = 1500;
volatile uint16_t ch3_val = 1500;
volatile uint16_t ch7_val = 1500;

// Recording timestamps
uint32_t ch1_start, ch3_start, ch7_start;
// Interrupt Service Routines (ISRs)
void readCH1() { if (digitalRead(CH1_PIN)) ch1_start = micros(); else ch1_val = micros() - ch1_start; }
void readCH2() { if (digitalRead(CH3_PIN)) ch3_start = micros(); else ch3_val = micros() - ch3_start; }
void readCH4() { if (digitalRead(CH7_PIN)) ch7_start = micros(); else ch7_val = micros() - ch7_start; }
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

//For IRs
#define middle_pin A1
#define left_pin 7
#define right_pin A2

volatile int leftEncoderTicks = 0;
volatile int rightEncoderTicks = 0;

// Define Variables
float Setpoint, Input, Output;
float Kp = .55, Ki = 1.5, Kd = .08;

// Initialize PID library
// DIRECT means if Input increases, Output decreases (Standard)
QuickPID myPID(&Input, &Output, &Setpoint);

void moveBackward();
void moveForward();
void turnRight();
void turnLeft();
void lineFollower();
void moveForwardlineFollower();
void turnRightlineFollower();
void turnLeftlineFollower();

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
  enableInterrupt(PIN1_A, readEncoder1, RISING);

  pinMode(PIN2_A, INPUT);
  pinMode(PIN2_B, INPUT);
  pinMode(PWM_PIN2, OUTPUT);
  pinMode(INA2, OUTPUT);
  pinMode(INB2, OUTPUT);
  enableInterrupt(PIN2_A, readEncoder2, RISING);

  myPID.SetTunings(Kp, Ki, Kd); 
  myPID.SetMode(QuickPID::Control::manual);
  myPID.SetMode(QuickPID::Control::automatic); // Turn back on (clears the I-term)
  myPID.SetOutputLimits(-80, 80);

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
  pinMode(CH3_PIN, INPUT_PULLUP);
  pinMode(CH7_PIN, INPUT_PULLUP);

  // Enable interrupts on all 4 pins
  enableInterrupt(CH1_PIN, readCH1, CHANGE);
  enableInterrupt(CH3_PIN, readCH2, CHANGE);
  enableInterrupt(CH7_PIN, readCH4, CHANGE);
}

void loop() {

  if (ch7_val < 1300) {
    lineFollower();
  }

  else if (ch7_val > 1700) {
    if (ch1_val > 1600) {
      turnRight();
    } else if (ch1_val < 1400) {
      turnLeft();
    }
    if (ch3_val > 1600) {
      moveForward();
    }
    else if (ch3_val < 1400) {
      moveBackward();
    }
    else if ((ch3_val >= 1400 && ch3_val <= 1600) || (ch1_val >= 1400 && ch1_val <= 1600)) {
      // Brake
      analogWrite(PWM_PIN1, 0);
      analogWrite(PWM_PIN2, 0);
    }
  }

}

void moveForward(){
    Input = leftEncoderTicks - rightEncoderTicks;
    Setpoint= 0;
     myPID.SetOutputLimits(-30, 30);

    myPID.SetTunings(Kp, Ki, Kd);

    myPID.Compute();
    float speed= map(ch3_val, 1600, 2000, 0, 220);

    double p1 = speed - Output; 
    double p2 = speed + Output;

    digitalWrite(INA1, HIGH); digitalWrite(INB1, LOW);
    analogWrite(PWM_PIN1, (constrain(p1, 0, 255)));

    digitalWrite(INA2, HIGH); digitalWrite(INB2, LOW);
    analogWrite(PWM_PIN2, constrain(p2, 0, 255));

}

void moveBackward(){
    Input = leftEncoderTicks - rightEncoderTicks;
    Setpoint= 0;
    myPID.SetOutputLimits(-30, 30);
    myPID.SetTunings(Kp, Ki, Kd);
    myPID.Compute();

    Serial.print(Setpoint);
    Serial.print(" ");
    Serial.print(Setpoint- Input);
    Serial.print(" ");
    Serial.print(Input);
    Serial.print(" ");
    Serial.println(Output);

    float speed= map(ch3_val, 1000, 1400, 220, 0);

    double p1 = speed - Output; 
    double p2 = speed + Output;

    digitalWrite(INA1, LOW); digitalWrite(INB1, HIGH);
    analogWrite(PWM_PIN1, (constrain(p1, 0, 255)));

    digitalWrite(INA2, LOW); digitalWrite(INB2, HIGH);
    analogWrite(PWM_PIN2, constrain(p2, 0, 255));
}

void turnRight(){
  noInterrupts();
  leftEncoderTicks = 0;
  rightEncoderTicks = 0;
  interrupts();

  float angle= map(ch1_val, 1600, 2000, 0, 90); // Map PWM to angle

  Setpoint = angle*430/90; // Our calculated target
  myPID.SetOutputLimits(-80, 80); // Limit power for a controlled turn

  while (true) {
    // We use the average of both wheels to track progress
    Input = (abs(leftEncoderTicks) + abs(rightEncoderTicks)) / 2.0;

    if (myPID.Compute()) {
      // p1 (Left) goes forward, p2 (Right) goes backward
      int p1 = 170 + Output; // Base turning speed + PID adjustment
      int p2 = -170 + Output;

      Serial.print(p1);
      Serial.println(p2);
      
      // Motor 1 (Left) Forward
      digitalWrite(INA1, HIGH); digitalWrite(INB1, LOW);
      analogWrite(PWM_PIN1, (constrain(abs(p1), 0, 255)));

      // Motor 2 (Right) Backward
      digitalWrite(INA2, LOW); digitalWrite(INB2, HIGH);
      analogWrite(PWM_PIN2, (constrain(abs(p2), 0, 255)));
    }


    // Exit when we reach the target
    if (Input >= Setpoint) break;
  }

  // Brake
  analogWrite(PWM_PIN1, 0);
  analogWrite(PWM_PIN2, 0);

}

void turnLeft(){
  noInterrupts();
  leftEncoderTicks = 0;
  rightEncoderTicks = 0;
  interrupts();

  float angle= map(ch1_val, 1000, 1400, 90, 0); // Map PWM to angle

  Setpoint = angle*430/90; // Our calculated target
  myPID.SetOutputLimits(-80, 80); // Limit power for a controlled turn

  while (true) {
    // We use the average of both wheels to track progress
    Input = (abs(leftEncoderTicks) + abs(rightEncoderTicks)) / 2.0;

    if (myPID.Compute()) {
      // p1 (Left) goes forward, p2 (Right) goes backward
      int p1 = -170 + Output; // Base turning speed + PID adjustment
      int p2 = 170 + Output;

      // Motor 1 (Left) Forward
      digitalWrite(INA1, LOW); digitalWrite(INB1, HIGH);
      analogWrite(PWM_PIN1, (constrain(abs(p1), 0, 255)));

      // Motor 2 (Right) Backward
      digitalWrite(INA2, HIGH); digitalWrite(INB2, LOW);
      analogWrite(PWM_PIN2, constrain(abs(p2), 0, 255));
    }

    // Exit when we reach the target
    if (Input >= Setpoint) break;
  }

  // Brake
  analogWrite(PWM_PIN1, 0);
  analogWrite(PWM_PIN2, 0);
}

void lineFollower(){
  Serial.print("Left Sensor: ");
  Serial.print(digitalRead(left_pin));  
  Serial.print(" | Middle Sensor: ");
  Serial.print(digitalRead(middle_pin));
  Serial.print(" | Right Sensor: ");
  Serial.println(digitalRead(right_pin));
  if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 0){
    //move straight
    moveForwardlineFollower();
  }

  if (digitalRead(left_pin) == 1 && digitalRead(right_pin) == 0){
    //turn right
    turnLeftlineFollower();
  }
  
  if (digitalRead(right_pin) == 1 && digitalRead(left_pin) == 0){
    //turn left
    turnRightlineFollower();
  }

  if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 1 && digitalRead(right_pin) == 1){
    //move straight
    turnLeftlineFollower();
  }
}
//for moving forward
void moveForwardlineFollower() {
  // Input is the difference between encoders
  int syncInput = (double)(leftEncoderTicks - rightEncoderTicks);

  // Library calculates how much to adjust
  myPID.Compute();

  // Apply adjustment to the base speed
  int p1 = 230 - Output;
  int p2 = 230 + Output;

  digitalWrite(INA1, HIGH); digitalWrite(INB1, LOW);
  analogWrite(PWM_PIN1, constrain(p1, 0, 255));

  digitalWrite(INA2, HIGH); digitalWrite(INB2, LOW);
  analogWrite(PWM_PIN2, constrain(p2, 0, 255));
}

//for turning left
void turnLeftlineFollower() {
  previousMillis = millis(); // Reset start time
  error = -2;

  while (error != 0) {
    unsigned long currentMillis = millis();
    float dt = (currentMillis - previousMillis) / 1000.0; // Seconds
    
    // Only run math if time has actually passed (prevents div by zero)
    if (dt > 0.01) { 
      previousMillis = currentMillis;

      // PID Math
      integral += error * dt;
      derivative = (error - previousError) / dt;
      float correction = (kp * error) + (ki * integral) + (kd * derivative);
      previousError = error;

      // Apply speeds immediately
      int p1 = constrain(baseSpeed + correction, 0, 255);
      int p2 = constrain(baseSpeed + correction, 0, 255);

      digitalWrite(INA1, LOW); 
      digitalWrite(INB1, HIGH);
      analogWrite(PWM_PIN1, p1);

      digitalWrite(INA2, HIGH); 
      digitalWrite(INB2, LOW);
      analogWrite(PWM_PIN2, p2);
    }

    // Refresh Sensor Readings instantly
    if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 0){
        error= 0; //stop turning when middle sensor is triggered
      }

      else if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 1 && digitalRead(right_pin) == 0){
        error= -1; //adjust error if left sensor is triggered
      }

      else if (digitalRead(middle_pin) == 0 && digitalRead(left_pin) == 1 && digitalRead(right_pin) == 0){
        error= -2; //adjust error if right sensor is triggered
      }

    if (error == 0) {
      integral= 0;
      break;
    } 
    previousError = error;
  }
}

//for turning right
void turnRightlineFollower(){
  
    previousMillis= millis(); //update time
    
    error= 2; //calculate error
    while(error != 0){
      unsigned long currentMillis = millis();
      float dt= (currentMillis - previousMillis) / 1000.0; // Seconds
      if (dt > 0.01){
      unsigned long currentMillis = millis();
      float dt= currentMillis - previousMillis;
      previousMillis= currentMillis;

      integral += error * (dt / 1000.0); //calculate integral
      derivative = (error - previousError) / (dt / 1000.0); //calculate derivative
      previousError = error; //update previous error

      float correction = (kp * error) + (ki * integral) + (kd * derivative);

      float pwm1 = baseSpeed + correction;
      float pwm2 = baseSpeed + correction;
      pwm1 = constrain(pwm1, 0, 255); 
      pwm2 = constrain(pwm2, 0, 255);

      //set motor speeds and directions
      digitalWrite(INA1, HIGH);
      digitalWrite(INB1, LOW);
      analogWrite(PWM_PIN1, (int)pwm1); // Set speed for motor 1

      digitalWrite(INA2, LOW);
      digitalWrite(INB2, HIGH);
      analogWrite(PWM_PIN2, (int)pwm2); // Set speed for motor

      if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 0){
        error= 0; //stop turning when middle sensor is triggered
      }

      else if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 1){
        error= 1; //adjust error if left sensor is triggered
      }

      else if (digitalRead(middle_pin) == 0 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 1){
        error= 2; //adjust error if right sensor is triggered
      }
      if (error == 0){
        integral = 0; //reset integral when error is zero
        break;
      }
      previousError= error;
    }
  }
}