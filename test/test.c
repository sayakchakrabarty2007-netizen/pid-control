#include <Arduino.h>
#include <PID_v1.h>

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

float kp= 5, ki= 0.1, kd= 0.01; //PID constants

// Add these to your global variables
double syncInput, syncOutput, syncSetpoint;
// Set separate tuning for straight-line sync (usually needs a high Kp)
double syncKp = 5.0, syncKi = 1.5, syncKd = 0.015; 

PID straightPID(&syncInput, &syncOutput, &syncSetpoint, syncKp, syncKi, syncKd, DIRECT);

// ISR functions for your encoders
void count1() { pointer1++; }
void count2() { pointer2++; }

//important variables
unsigned long previousMillis = 0;
float integral = 0;
float derivative; 
float previousError = 0;
float error;
volatile long pointer1 = 0; //encoder 1
volatile long pointer2 = 0; //encoder 2
float targetdirection= 90; //target direction in degrees
float baseSpeed= 200; //base speed for motors

//functions for controlling motors
void moveForward();
void turnLeft();
void turnRight();

void setup() {
  pinMode(PIN1_A, INPUT);
  pinMode(PIN1_B, INPUT);
  pinMode(PWM_PIN1, OUTPUT);
  pinMode(INA1, OUTPUT);
  pinMode(INB1, OUTPUT);

  pinMode(PIN2_A, INPUT);
  pinMode(PIN2_B, INPUT);
  pinMode(PWM_PIN2, OUTPUT);
  pinMode(INA2, OUTPUT);
  pinMode(INB2, OUTPUT);

  pinMode(middle_pin, INPUT);
  pinMode(left_pin, INPUT);
  pinMode(right_pin, INPUT);

  Serial.begin(9600);

  syncSetpoint = 0; // We want Left - Right to be 0
  straightPID.SetMode(AUTOMATIC);
  straightPID.SetOutputLimits(-50, 50); // Max correction of 50 PWM units

  attachInterrupt(digitalPinToInterrupt(PIN1_A), count1, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN2_A), count2, RISING);
}

void loop() {
  Serial.print("Left Sensor: ");
  Serial.print(digitalRead(left_pin));  
  Serial.print(" | Middle Sensor: ");
  Serial.print(digitalRead(middle_pin));
  Serial.print(" | Right Sensor: ");
  Serial.println(digitalRead(right_pin));
  if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 0){
    //move straight
    moveForward();
  }

  if (digitalRead(left_pin) == 1 && digitalRead(right_pin) == 0){
    //turn right
    turnLeft();
  }
  
  if (digitalRead(right_pin) == 1 && digitalRead(left_pin) == 0){
    //turn left
    turnRight();
  }

  if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 1 && digitalRead(right_pin) == 1){
    //move straight
    turnLeft();
  }
}

//for moving forward
void moveForward() {
  // Input is the difference between encoders
  syncInput = (double)(pointer1 - pointer2);

  // Library calculates how much to adjust
  straightPID.Compute();

  // Apply adjustment to the base speed
  int p1 = baseSpeed - syncOutput;
  int p2 = baseSpeed + syncOutput;

  digitalWrite(INA1, HIGH); digitalWrite(INB1, LOW);
  analogWrite(PWM_PIN1, constrain(p1, 0, 255));

  digitalWrite(INA2, HIGH); digitalWrite(INB2, LOW);
  analogWrite(PWM_PIN2, constrain(p2, 0, 255));
}

//for turning left
void turnLeft() {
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
void turnRight(){
  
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
