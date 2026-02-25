#include <Arduino.h>

#define c1 2
#define c2 8

#define ENA 5
#define IN1 6
#define IN2 7

#define pot A1
volatile unsigned long c1_count = 0;
unsigned long time1 ;
unsigned long time2 ; 
float rpm = 0;
int speed;
unsigned int rotation = 0;

void count(){
  c1_count++;
}

void forward(int rightSpeed) {
  if (rightSpeed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, rightSpeed);
  }else{
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -rightSpeed);
  }
}

void setup() {
  Serial.begin(9600);
  pinMode(c1, INPUT_PULLUP);
  pinMode(c2, INPUT_PULLUP);
  pinMode(pot, INPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(c1), count, RISING);
  time1 = millis();
  time2 = time1;
}

  long current_count = 0;
  long ir_pulses = 0;

void loop() {
  time1 = millis();
  speed = analogRead(pot);
  speed = map(speed, 0, 1023, 0, 255);
  forward(speed); 


  // Serial.print(" c1_count: ");
  // Serial.println(current_count);

  if(time1-time2>500){
    
    noInterrupts();
    current_count = c1_count;
    // ir_count = 0;
    c1_count = 0;
    interrupts();

    rpm = ((float)current_count/330)*120;
    Serial.print("RPM: ");
    Serial.print(rpm);
  // Serial.print("     ir pulse:");
  // Serial.print(ir_pulses);
    Serial.print("     current count: ");
    Serial.println(current_count);
  // Serial.print("     RPM IR WALLA: ");
  // Serial.println(((float)ir_pulses/134.22)*30);
    time2 = time1;
  }
}
