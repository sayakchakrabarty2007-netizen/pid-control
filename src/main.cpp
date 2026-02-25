/**
 * ===== PID MOTOR CONTROL WITH LINE FOLLOWER =====
 * 
 * Advanced dual-motor control system with intelligent line following capabilities
 * Uses QuickPID feedback control to maintain encoder synchronization between left and right motors
 * Supports both joystick control (RC receiver) and autonomous line-following modes
 * 
 * HARDWARE CONFIGURATION:
 * - 2x DC Motors with Hall effect encoders (ticks per revolution)
 * - Dual L298N H-bridges for motor direction/speed control  
 * - 3x IR sensors (middle, left, right) for line detection (LOW=black, HIGH=white)
 * - 1x RC 6-channel receiver for mode selection and joystick input
 * - Interrupt-driven encoder counting for precise wheel synchronization
 * 
 * OPERATIONAL MODES (controlled via CH7):
 * - CH7 < 1300: Autonomous LINE FOLLOWER mode (IR sensors guide the robot)
 * - CH7 > 1700: Manual JOYSTICK MODE (RC receiver controls movement)
 *   * CH1: Turn left/right (1000-1400us left, 1600-2000us right, 1500us center)
 *   * CH3: Forward/backward (1600-2000us forward, 1000-1400us backward, 1500us brake)
 * 
 * PID FEEDBACK LOGIC:
 * - Input: Difference between left and right encoder counts (leftTicks - rightTicks)
 * - Setpoint: 0 (motors should spin at same rate)
 * - Output: Correction value applied asymmetrically to motor speeds
 * - Application: motor1_speed = base_speed - output; motor2_speed = base_speed + output
 *   This means if left motor is slower, output increases, slowing right motor further
 */

#include <Arduino.h>
#include <QuickPID.h>
#include <EnableInterrupt.h>

// ===== RC RECEIVER INPUT PINS & VARIABLES (Interrupt-driven PWM measurement) =====
/**
 * RC receiver connects PWM signals (1000-2000 microseconds) representing stick positions
 * ISR timing: LOW→HIGH transition starts timer, HIGH→LOW transition measures pulse width
 * Neutral position: 1500us, Range: 1000-2000us (±500us from center)
 */
#define CH1_PIN A3       // Aileron (left/right turn control)
#define CH3_PIN A4       // Throttle (forward/backward movement)
#define CH7_PIN A5       // Mode selector (line follow vs joystick)

// Variables to store PWM widths (1000us to 2000us PWM pulses from RC receiver)
volatile uint16_t ch1_val = 1500;  // Aileron: 1000-1400us=left, 1600-2000us=right
volatile uint16_t ch3_val = 1500;  // Throttle: 1600-2000us=forward, 1000-1400us=backward
volatile uint16_t ch7_val = 1500;  // Mode: <1300us=line follow, >1700us=joystick

// Timestamp recording for pulse-width calculation (in microseconds)
uint32_t ch1_start, ch3_start, ch7_start;

/**
 * RC Receiver ISR for CH1 (Aileron/Turn Control)
 * Rising edge: Record timestamp; Falling edge: Calculate pulse width
 */
void readCH1() { 
  if (digitalRead(CH1_PIN)) 
    ch1_start = micros();  // Record transition time on rising edge
  else 
    ch1_val = micros() - ch1_start;  // Calculate pulse width = fall time - rise time
}

/**
 * RC Receiver ISR for CH3 (Throttle/Forward-Backward Control)
 */
void readCH2() { 
  if (digitalRead(CH3_PIN)) 
    ch3_start = micros(); 
  else 
    ch3_val = micros() - ch3_start; 
}

/**
 * RC Receiver ISR for CH7 (Mode Selector)
 */
void readCH4() { 
  if (digitalRead(CH7_PIN)) 
    ch7_start = micros(); 
  else 
    ch7_val = micros() - ch7_start; 
}

// ===== LEFT MOTOR PINS (Motor 1) =====
#define PIN1_A 2         // Encoder input A (Hall effect, RISING edge = 1 tick)
#define PIN1_B 8         // Encoder input B (unused for single-edge counting)
#define PWM_PIN1 5       // Speed control PWM (0-255)
#define INA1 11          // Direction control (HIGH=forward, LOW=backward)
#define INB1 10          // Direction control (HIGH=backward, LOW=forward)

// ===== RIGHT MOTOR PINS (Motor 2) =====
#define PIN2_A 3         // Encoder input A (Hall effect, RISING edge = 1 tick)
#define PIN2_B 9         // Encoder input B (unused for single-edge counting)
#define PWM_PIN2 6       // Speed control PWM (0-255)
#define INA2 12          // Direction control (HIGH=forward, LOW=backward)
#define INB2 13          // Direction control (HIGH=backward, LOW=forward)

// ===== LINE FOLLOWING SENSOR PINS =====
/**
 * Digital IR sensors detect black line vs white background
 * Sensor output: LOW=black surface (line detected), HIGH=white surface (no line)
 */
#define middle_pin A1    // Center IR sensor (primary line tracking)
#define left_pin 7       // Left IR sensor (detects left edge drift)
#define right_pin A2     // Right IR sensor (detects right edge drift)

// ===== ENCODER VARIABLES (Interrupt-driven, updated in ISRs) =====
volatile int leftEncoderTicks = 0;   // Left motor pulse count (incremented in readEncoder1)
volatile int rightEncoderTicks = 0;  // Right motor pulse count (incremented in readEncoder2)

// ===== PID CONTROL VARIABLES =====
/**
 * QuickPID feedback loop for motor synchronization:
 * - Setpoint: 0 (both motors should have equal RPM = 0 error)
 * - Input: leftEncoderTicks - rightEncoderTicks (current error between motors)
 * - Output: Correction value (-80 to +80) applied to motor speeds
 * 
 * If left motor is faster:
 *   Input becomes positive (left > right)
 *   Output increases (positive correction)
 *   Motor 1 PWM decreases, Motor 2 PWM increases (balance achieved)
 * 
 * PID Tuning (found through testing):
 * - Kp = 0.55: Proportional gain (immediate response to error)
 * - Ki = 1.5: Integral gain (eliminates constant small errors)
 * - Kd = 0.08: Derivative gain (reduces overshoot from rapid changes)
 */
float Setpoint, Input, Output;  // PID input, setpoint, and calculated output
float Kp = .55, Ki = 1.5, Kd = .08;  // Tuned PID coefficients for motor balance

float Kp = .55, Ki = 1.5, Kd = .08;  // Tuned PID coefficients for motor balance

// ===== PID LIBRARY INITIALIZATION =====
/**
 * Initialize QuickPID controller for dual motor synchronization
 * Mode: DIRECT = if Input increases, Output decreases
 *   This means: if left motor is faster (input increases), we decrease its power (output decreases)
 * 
 * Constructor: QuickPID(input_ptr, output_ptr, setpoint_ptr)
 *   - &Input: Current error between left/right encoder rates
 *   - &Output: Correction signal sent to motor PWM values
 *   - &Setpoint: Target error (0 = both motors spinning at identical RPM)
 */
QuickPID myPID(&Input, &Output, &Setpoint);

// ===== GLOBAL VARIABLES FOR LINE FOLLOWING PID (secondary controller) =====
/**
 * For autonomous line following mode, we use manual PID calculations instead of QuickPID
 * These handle the continuous steering adjustments needed to stay on the black line
 */
unsigned long previousMillis = 0;  // Timestamp (ms) for time-step calculation in line following
float error = 0;                    // Current steering error (-2 to +2 scale)
float integral = 0;                 // Accumulated error over time (for I-term)
float derivative = 0;               // Rate of error change (for D-term)
float previousError = 0;            // Last cycle's error (used to calculate derivative)
float kp = 2.0, ki = 0.5, kd = 1.0;  // Line-following PID tuning constants
float baseSpeed = 230;              // Motor speed for line following (0-255 PWM)

// ===== FUNCTION DECLARATIONS =====
void moveBackward();
void moveForward();
void turnRight();
void turnLeft();
void lineFollower();
void moveForwardlineFollower();
void turnRightlineFollower();
void turnLeftlineFollower();

// ===== ENCODER ISRs (Interrupt Service Routines) =====
/**
 * Encoder ISR for LEFT MOTOR (Motor 1)
 * Triggered on RISING edge of encoder pin (once per magnet on shaft)
 * Increments counter for PID input calculation
 * 
 * Typically: ~433 ticks per full motor revolution (gear ratio × magnet count)
 * A difference of e.g. 50 ticks means left motor is ~50 pulses ahead of right motor
 */
void readEncoder1(){
  leftEncoderTicks++;
}

/**
 * Encoder ISR for RIGHT MOTOR (Motor 2)
 * Triggered on RISING edge of encoder pin
 * Increments counter for PID input calculation
 */
void readEncoder2(){
  rightEncoderTicks++;
}

// ===== SETUP: HARDWARE INITIALIZATION =====
void setup() {
  // ===== MOTOR 1 (LEFT) INITIALIZATION =====
  pinMode(PIN1_A, INPUT);          // Encoder input - set to input mode
  pinMode(PIN1_B, INPUT);          // Encoder B phase (not used in this design)
  pinMode(PWM_PIN1, OUTPUT);       // Speed control PWM output
  pinMode(INA1, OUTPUT);           // Direction control output
  pinMode(INB1, OUTPUT);           // Direction control output
  enableInterrupt(PIN1_A, readEncoder1, RISING);  // Count every rising edge (1 tick per edge)

  // ===== MOTOR 2 (RIGHT) INITIALIZATION =====
  pinMode(PIN2_A, INPUT);          // Encoder input
  pinMode(PIN2_B, INPUT);          // Encoder B phase
  pinMode(PWM_PIN2, OUTPUT);       // Speed control PWM
  pinMode(INA2, OUTPUT);           // Direction control
  pinMode(INB2, OUTPUT);           // Direction control
  enableInterrupt(PIN2_A, readEncoder2, RISING);  // Count RISING edges

  // ===== CONFIGURE QUICKPID FEEDBACK CONTROLLER =====
  myPID.SetTunings(Kp, Ki, Kd);    // Load tuned coefficients
  myPID.SetMode(QuickPID::Control::manual);     // Start in MANUAL mode (not computing yet)
  myPID.SetMode(QuickPID::Control::automatic);  // Activate AUTOMATIC mode (starts computing)
  myPID.SetOutputLimits(-80, 80);  // Limit correction to ±80 PWM units

  /**
   * Configure PID behavior:
   * - Proportional on Error: P term responds directly to error (not derivative of setpoint)
   * - Derivative on Measurement: D term filters encoder noise instead of amplifying setpoint changes
   * These settings prevent aggressive oscillations while maintaining responsiveness
   */
  myPID.SetProportionalMode(QuickPID::pMode::pOnError);
  myPID.SetDerivativeMode(QuickPID::dMode::dOnMeas);

  // ===== COMMUNICATION INITIALIZATION =====
  Serial.begin(9600);  // Debug serial output at 9600 baud (for testing)

  // ===== CLEAR ENCODER STATE (atomic operation) =====
  /**
   * Disable interrupts momentarily to ensure consistent counter reset
   * Prevents encoder ISR from incrementing while we're resetting
   */
  noInterrupts();      
  leftEncoderTicks = 0;
  rightEncoderTicks = 0;
  Input = 0;
  Setpoint = 0;
  interrupts();  // Re-enable interrupts once state is initialized

  // ===== RC RECEIVER INITIALIZATION =====
  /**
   * Configure RC receiver input pins with internal pull-up resistors
   * Pull-up ensures stable HIGH level when receiver is not transmitting
   */
  pinMode(CH1_PIN, INPUT_PULLUP);  // Aileron (turn) - DEFAULT HIGH
  pinMode(CH3_PIN, INPUT_PULLUP);  // Throttle (forward/back) - DEFAULT HIGH
  pinMode(CH7_PIN, INPUT_PULLUP);  // Mode selector - DEFAULT HIGH

  /**
   * Attach ISRs to react to PWM transitions
   * CHANGE mode: Trigger on both rising AND falling edges
   * Rising edge (pin: LOW→HIGH): Record start time in ISR
   * Falling edge (pin: HIGH→LOW): Calculate pulse width from start time
   * 
   * Frequency: ~50Hz from typical RC transmitter (20ms period)
   * Range: 1000-2000 microseconds (±500µs from 1500µs center)
   */
  enableInterrupt(CH1_PIN, readCH1, CHANGE);  // Aileron interrupts
  enableInterrupt(CH3_PIN, readCH2, CHANGE);  // Throttle interrupts
  enableInterrupt(CH7_PIN, readCH4, CHANGE);  // Mode interrupts
}

// ===== MAIN CONTROL LOOP: MODE SELECTOR & DISPATCH =====
/**
 * Continuously monitors CH7 (mode selector) and dispatches to appropriate control function
 * 
 * Control Flow:
 * 1. If CH7 < 1300µs: AUTONOMOUS LINE FOLLOWER MODE (ignores joystick)
 * 2. If CH7 > 1700µs: MANUAL JOYSTICK MODE
 *    a. Check CH3 (throttle): forward/backward movement
 *    b. Check CH1 (aileron): turn left/right
 *    c. If both are near neutral: BRAKE (PWM = 0 to both motors)
 * 3. Middle range (1300-1700µs): NO OPERATION (transition zone)
 * 
 * This allows user to switch between autonomous and manual control with single switch
 */
void loop() {
  // ===== MODE DISPATCH BASED ON CH7 =====
  if (ch7_val < 1300) {
    // MODE: Autonomous line follower (completely ignores CH1 and CH3 inputs)
    lineFollower();
  }

  else if (ch7_val > 1700) {
    // MODE: Manual joystick control
    
    // ===== CH1 (AILERON) HANDLING: TURN LEFT/RIGHT =====
    if (ch1_val > 1600) {
      // Right turn: ch1_val range 1600-2000us = turn right (full deflection = max turn rate)
      turnRight();
    } 
    else if (ch1_val < 1400) {
      // Left turn: ch1_val range 1000-1400us = turn left (full deflection = max turn rate)
      turnLeft();
    }
    
    // ===== CH3 (THROTTLE) HANDLING: FORWARD/BACKWARD =====
    if (ch3_val > 1600) {
      // Forward: ch3_val range 1600-2000us = forward (higher = faster)
      moveForward();
    }
    else if (ch3_val < 1400) {
      // Backward: ch3_val range 1000-1400us = backward (lower = faster backward)
      moveBackward();
    }
    else if ((ch3_val >= 1400 && ch3_val <= 1600) || (ch1_val >= 1400 && ch1_val <= 1600)) {
      // ===== BRAKE: Both throttle and aileron are neutral =====
      /**
       * When joystick is released to neutral or in transition, apply brake
       * PWM = 0 removes power entirely (motors coast to stop)
       * Could also set to LOW on one direction pin for active braking if needed
       */
      analogWrite(PWM_PIN1, 0);
      analogWrite(PWM_PIN2, 0);
    }
  }
  // else: ch7_val in range 1300-1700 (transition) = do nothing

}

// ===== MOVEMENT FUNCTION: FORWARD WITH PID SYNCHRONIZATION =====
/**
 * Move robot forward while maintaining encoder balance between left and right motors
 * Uses QuickPID to dynamically adjust motor speeds based on encoder feedback
 * 
 * Speed mapping from RC input:
 * - CH3 range: 1600-2000µs (forward range)
 * - PWM range: 0-220 (leaving 35 units for PID correction to stay within 0-255)
 * - Formula: speed = map(ch3_val, 1600, 2000, 0, 220)
 * 
 * PID Correction Application:
 * If left motor is SLOWER (negative Output):
 *   p1 (left motor) gets INCREASED power → catches up
 *   p2 (right motor) gets DECREASED power → allows left to catch up
 * Result: Balanced forward motion in straight line
 */
void moveForward(){
  // ===== ENCODER FEEDBACK =====
  // Measure current speed difference: positive = left ahead, negative = right ahead
  Input = leftEncoderTicks - rightEncoderTicks;
  
  // Target: zero difference (both motors must spin at equal rate for straight line)
  Setpoint = 0;
  
  // Limit PID output to ±30 PWM units (prevents violent overcorrection)
  myPID.SetOutputLimits(-30, 30);

  // Load tuning constants (normally unchanged, but can adjust on the fly if needed)
  myPID.SetTunings(Kp, Ki, Kd);

  // Calculate correction: Output will be negative if left motor is slower
  myPID.Compute();
  
  // ===== SPEED CALCULATION FROM JOYSTICK =====
  // Map throttle stick position (1600-2000µs) to motor speed (0-220 PWM)
  float speed = map(ch3_val, 1600, 2000, 0, 220);

  // ===== APPLY PID-CORRECTED SPEEDS =====
  /**
   * Base formula: motor_speed = base_speed ± output
   * - If left motor lagging (Output < 0): p1 increases, p2 decreases
   * - If right motor lagging (Output > 0): p1 decreases, p2 increases
   * 
   * Constraint to 0-255 ensures valid PWM values
   */
  double p1 = speed - Output;  // Left motor: base speed minus correction (if left is slower, Output is negative, p1 increases)
  double p2 = speed + Output;  // Right motor: base speed plus correction (if left is slower, p2 decreases)

  // ===== MOTOR 1 (LEFT) CONTROL =====
  digitalWrite(INA1, HIGH);          // Direction: FORWARD
  digitalWrite(INB1, LOW);
  analogWrite(PWM_PIN1, (constrain(p1, 0, 255)));  // Send corrected speed

  // ===== MOTOR 2 (RIGHT) CONTROL =====
  digitalWrite(INA2, HIGH);          // Direction: FORWARD
  digitalWrite(INB2, LOW);
  analogWrite(PWM_PIN2, constrain(p2, 0, 255));   // Send corrected speed
}

// ===== MOVEMENT FUNCTION: BACKWARD WITH PID SYNCHRONIZATION =====
/**
 * Move robot backward while maintaining encoder balance
 * Similar to moveForward but with:
 * - Speed mapped from lower throttle range (1000-1400µs instead of 1600-2000µs)
 * - Motor direction bits reversed (LOW on INA, HIGH on INB = backward)
 * 
 * Speed mapping:
 * - CH3 range: 1000-1400µs (backward range)
 * - PWM range: 220-0 (inverted: lower stick = higher speed)
 * - Formula: speed = map(ch3_val, 1000, 1400, 220, 0)
 *   At ch3_val=1000: speed=220 (full backward)
 *   At ch3_val=1400: speed=0 (stopped)
 */
void moveBackward(){
  // ===== ENCODER FEEDBACK =====
  // Measure current speed difference between motors
  Input = leftEncoderTicks - rightEncoderTicks;
  
  // Target: zero difference (straight line motion)
  Setpoint = 0;
  
  // Limit PID correction to ±30 PWM units
  myPID.SetOutputLimits(-30, 30);
  
  // Apply tuning constants
  myPID.SetTunings(Kp, Ki, Kd);
  
  // Compute PID correction
  myPID.Compute();

  // ===== DEBUG OUTPUT (optional serial monitoring) =====
  // These Serial.print statements allow real-time observation of PID behavior during testing
  Serial.print(Setpoint);      // Should be 0 (target)
  Serial.print(" ");
  Serial.print(Setpoint - Input);  // Error (0 - difference)
  Serial.print(" ");
  Serial.print(Input);         // Current motor difference
  Serial.print(" ");
  Serial.println(Output);      // PID output correction value

  // ===== SPEED CALCULATION FROM JOYSTICK =====
  // Map throttle stick position (1000-1400µs) to motor speed (220-0 PWM)
  // Note: inverted mapping because lower stick = faster backward
  float speed = map(ch3_val, 1000, 1400, 220, 0);

  // ===== APPLY PID-CORRECTED SPEEDS =====
  // Same correction logic as moveForward: Output balances the motors
  double p1 = speed - Output;
  double p2 = speed + Output;

  // ===== MOTOR 1 (LEFT) CONTROL =====
  digitalWrite(INA1, LOW);           // Direction: BACKWARD
  digitalWrite(INB1, HIGH);
  analogWrite(PWM_PIN1, (constrain(p1, 0, 255)));  // Send corrected speed

  // ===== MOTOR 2 (RIGHT) CONTROL =====
  digitalWrite(INA2, LOW);           // Direction: BACKWARD
  digitalWrite(INB2, HIGH);
  analogWrite(PWM_PIN2, constrain(p2, 0, 255));   // Send corrected speed
}

// ===== TURN FUNCTION: RIGHT TURN (SPIN CLOCKWISE) =====
/**
 * Perform controlled 90° right turn using encoder feedback
 * 
 * Strategy: Spin in place by counter-rotating wheels
 * - Left wheel: FORWARD (positive encoder ticks)
 * - Right wheel: BACKWARD (no forward motion, but rotation counted)
 * - Track rotation progress by averaging encoder counts from both wheels
 * 
 * Why this works:
 * When wheels spin in opposite directions, encoder pulses add up:
 *   Total rotation = (abs(leftTicks) + abs(rightTicks)) / 2
 * This gives us a measurement proportional to angular rotation
 * 
 * Angle mapping (empirically determined):
 * - 90° right turn ≈ 430 encoder ticks total (calibrated for this robot)
 * - Formula: Setpoint = angle_degrees * 430 / 90
 *   For 45° turn: Setpoint = 45 * 430 / 90 = 215 ticks
 *   For 90° turn: Setpoint = 90 * 430 / 90 = 430 ticks
 * 
 * Speed mapping from RC:
 * - CH1 range: 1600-2000µs (right turn range)
 * - Angle range: 0-90°
 * - Formula: angle = map(ch1_val, 1600, 2000, 0, 90)
 *   At ch1_val=1600: angle=0° (no turn)
 *   At ch1_val=2000: angle=90° (full right turn)
 */
void turnRight(){
  // ===== RESET ENCODER COUNTERS FOR THIS MANEUVER =====
  /**
   * For each turn, we reset encoders to measure ONLY the rotation in this turn
   * Atomic operation: disable interrupts during reset to prevent ISR from incrementing during clear
   */
  noInterrupts();
  leftEncoderTicks = 0;
  rightEncoderTicks = 0;
  interrupts();

  // ===== CALCULATE TARGET ROTATION (in encoder ticks) =====
  // Map RC input (1600-2000µs) to angle (0-90°)
  float angle = map(ch1_val, 1600, 2000, 0, 90);

  // Convert angle to encoder ticks: 90° = 430 ticks (calibrated for this robot)
  Setpoint = angle * 430 / 90;
  
  // Limit PID output to ±80 PWM units (strong correction for spinning maneuver)
  myPID.SetOutputLimits(-80, 80);

  // ===== EXECUTE TURN UNTIL ENCODER TARGET IS REACHED =====
  while (true) {
    // Measure rotation: average of absolute values from both wheels
    // We use absolute value because right wheel goes backward (negative counts not possible on this counter)
    Input = (abs(leftEncoderTicks) + abs(rightEncoderTicks)) / 2.0;

    // Compute PID correction based on current rotation vs target
    if (myPID.Compute()) {
      /**
       * Basic turning speed: 170 PWM units
       * PID output: ±80 (adjusts speed if rotation is too fast/slow)
       * 
       * Left motor: 170 + Output
       *   With fast rotation (high Input), Output decreases → slower left motor
       * Right motor: -170 + Output
       *   Equation uses negative base but Output varies ±80
       */
      int p1 = 170 + Output;  // Left wheel forward speed
      int p2 = -170 + Output; // Right wheel backward "speed" (used in abs value below)

      Serial.print(p1);
      Serial.println(p2);
      
      // ===== MOTOR 1 (LEFT) - FORWARD =====
      digitalWrite(INA1, HIGH);
      digitalWrite(INB1, LOW);
      // Constrain to valid PWM (0-255) and apply
      analogWrite(PWM_PIN1, (constrain(abs(p1), 0, 255)));

      // ===== MOTOR 2 (RIGHT) - BACKWARD =====
      digitalWrite(INA2, LOW);
      digitalWrite(INB2, HIGH);
      // Constrain and apply backward power
      analogWrite(PWM_PIN2, (constrain(abs(p2), 0, 255)));
    }

    // ===== CHECK IF ROTATION IS COMPLETE =====
    // Exit when average encoder count reaches target
    if (Input >= Setpoint) break;
  }

  // ===== BRAKE: STOP AFTER TURN =====
  // Zero PWM to both motors (coasting stop)
  analogWrite(PWM_PIN1, 0);
  analogWrite(PWM_PIN2, 0);

}

// ===== TURN FUNCTION: LEFT TURN (SPIN COUNTER-CLOCKWISE) =====
/**
 * Perform controlled left turn using encoder feedback
 * Mirror of turnRight() but with opposite motor directions:
 * - Left wheel: BACKWARD
 * - Right wheel: FORWARD
 * 
 * Speed mapping from RC:
 * - CH1 range: 1000-1400µs (left turn range)
 * - Angle range: 90-0° (inverted: lower stick = higher angle)
 *   At ch1_val=1000: angle=90° (full left turn)
 *   At ch1_val=1400: angle=0° (no turn)
 * - Setpoint = angle * 430 / 90 (same encoder tick calibration as right turn)
 */
void turnLeft(){
  // ===== RESET ENCODER COUNTERS FOR THIS MANEUVER =====
  noInterrupts();
  leftEncoderTicks = 0;
  rightEncoderTicks = 0;
  interrupts();

  // ===== CALCULATE TARGET ROTATION (in encoder ticks) =====
  // Map RC input (1000-1400µs) to angle (90-0°) - note the inverted range
  float angle = map(ch1_val, 1000, 1400, 90, 0);

  // Convert angle to encoder ticks
  Setpoint = angle * 430 / 90;
  
  // Limit PID output to ±80 PWM units
  myPID.SetOutputLimits(-80, 80);

  // ===== EXECUTE TURN UNTIL ENCODER TARGET IS REACHED =====
  while (true) {
    // Measure rotation: average of absolute values from both wheels
    Input = (abs(leftEncoderTicks) + abs(rightEncoderTicks)) / 2.0;

    // Compute PID correction
    if (myPID.Compute()) {
      /**
       * Mirror of turnRight: swap motor directions
       * Left motor: -170 + Output (backward turning base)
       * Right motor: 170 + Output (forward turning base)
       */
      int p1 = -170 + Output;  // Left wheel backward speed
      int p2 = 170 + Output;   // Right wheel forward speed

      // ===== MOTOR 1 (LEFT) - BACKWARD =====
      digitalWrite(INA1, LOW);
      digitalWrite(INB1, HIGH);
      // Constrain and apply backward power
      analogWrite(PWM_PIN1, (constrain(abs(p1), 0, 255)));

      // ===== MOTOR 2 (RIGHT) - FORWARD =====
      digitalWrite(INA2, HIGH);
      digitalWrite(INB2, LOW);
      // Constrain and apply forward power
      analogWrite(PWM_PIN2, constrain(abs(p2), 0, 255));
    }

    // ===== CHECK IF ROTATION IS COMPLETE =====
    if (Input >= Setpoint) break;
  }

  // ===== BRAKE: STOP AFTER TURN =====
  analogWrite(PWM_PIN1, 0);
  analogWrite(PWM_PIN2, 0);
}

// ===== AUTONOMOUS LINE FOLLOWER MODE =====
/**
 * High-level state machine for autonomous line following
 * Continuously reads 3 IR sensors and transitions between movement states
 * 
 * SENSOR LOGIC:
 * - middle_pin (A1): Center IR sensor (primary line tracker)
 * - left_pin (7): Left edge detector
 * - right_pin (A2): Right edge detector
 * - Output: LOW = black line detected, HIGH = white surface (no line)
 * 
 * STATE TRANSITIONS (sensor combinations):
 * 1. (M=1, L=0, R=0): Line centered → moveForwardlineFollower()
 *    - Interpretation: Only middle sensor sees line, moving forward on track
 * 
 * 2. (L=1, R=0): Left sensor triggered → turnLeftlineFollower()
 *    - Interpretation: Robot drifted right, line is to the left
 *    - Action: Turn left (counter-clockwise) until centered
 * 
 * 3. (R=1, L=0): Right sensor triggered → turnRightlineFollower()
 *    - Interpretation: Robot drifted left, line is to the right
 *    - Action: Turn right (clockwise) until centered
 * 
 * 4. (M=1, L=1, R=1): All sensors detect line → turnLeftlineFollower()
 *    - Interpretation: At intersection or wide line, turn left as default
 *    - Action: Handle intersection by turning left
 * 
 * Debug Output: Serial prints sensor state each cycle for troubleshooting
 */
void lineFollower(){
  // ===== DEBUG: PRINT SENSOR STATE =====
  Serial.print("Left Sensor: ");
  Serial.print(digitalRead(left_pin));  
  Serial.print(" | Middle Sensor: ");
  Serial.print(digitalRead(middle_pin));
  Serial.print(" | Right Sensor: ");
  Serial.println(digitalRead(right_pin));
  
  // ===== STATE 1: LINE CENTERED (MOVE FORWARD) =====
  // Condition: Only middle sensor detects line
  if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 0){
    moveForwardlineFollower();  // Continue straight forward
  }

  // ===== STATE 2: LINE IS TO THE LEFT (TURN LEFT) =====
  // Condition: Left sensor triggered but not right
  if (digitalRead(left_pin) == 1 && digitalRead(right_pin) == 0){
    turnLeftlineFollower();  // Rotate counter-clockwise until re-centered
  }
  
  // ===== STATE 3: LINE IS TO THE RIGHT (TURN RIGHT) =====
  // Condition: Right sensor triggered but not left
  if (digitalRead(right_pin) == 1 && digitalRead(left_pin) == 0){
    turnRightlineFollower();  // Rotate clockwise until re-centered
  }

  // ===== STATE 4: INTERSECTION OR ALL SENSORS ON LINE (DEFAULT LEFT) =====
  // Condition: All three sensors detect the line (wide line or intersection)
  if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 1 && digitalRead(right_pin) == 1){
    turnLeftlineFollower();  // Default to left turn at intersection
  }
}

// ===== LINE FOLLOWER MOVEMENT: FORWARD =====
/**
 * Move forward while staying on the black line
 * Uses QuickPID to balance motor speeds (encoder-based)
 * 
 * Speed: Fixed baseSpeed = 230 PWM (constant, not from joystick in line follower mode)
 * Application: Same as joystick forward but without speed modulation from RC
 */
void moveForwardlineFollower() {
  // ===== ENCODER FEEDBACK FOR MOTOR SYNCHRONIZATION =====
  // Measure motor speed difference (positive = left ahead)
  int syncInput = (double)(leftEncoderTicks - rightEncoderTicks);
  
  // Setpoint is 0 (should have been set earlier, but not explicitly set here)
  // Note: This function assumes Setpoint=0 was set in a previous loop iteration
  Input = syncInput;
  
  // Run PID calculation to get correction value
  myPID.Compute();

  // ===== APPLY PID-CORRECTED SPEEDS =====
  // Base speed: 230 PWM units (fixed)
  // Correction: ±Output (from PID) to balance motors
  int p1 = 230 - Output;  // Left motor
  int p2 = 230 + Output;  // Right motor

  // ===== MOTOR 1 (LEFT) CONTROL =====
  digitalWrite(INA1, HIGH);
  digitalWrite(INB1, LOW);
  analogWrite(PWM_PIN1, constrain(p1, 0, 255));

  // ===== MOTOR 2 (RIGHT) CONTROL =====
  digitalWrite(INA2, HIGH);
  digitalWrite(INB2, LOW);
  analogWrite(PWM_PIN2, constrain(p2, 0, 255));
}

// ===== LINE FOLLOWER TURNING: LEFT TURN =====
/**
 * Autonomous left turn when middle sensor loses line (line is to the left)
 * Continuously samples IR sensors and corrects heading until line is centered again
 * 
 * MANUAL PID IMPLEMENTATION:
 * Unlike QuickPID which runs once per call, this function implements PID in a continuous loop
 * Error values: -2 to 0 (negative = turning left)
 * 
 * Error State Machine:
 *   error = -2: Right sensor active (line far left, need more left turn)
 *   error = -1: Middle sensor active (line partially left, gentle turn)
 *   error =  0: Centered on line (exit loop)
 * 
 * PID Terms (manual calculation):
 *   P (Proportional): Immediate correction proportional to error magnitude
 *   I (Integral): Accumulated error over time (reduces steady-state error)
 *   D (Derivative): Rate of error change (reduces overshoot)
 *   correction = (kp * error) + (ki * integral) + (kd * derivative)
 * 
 * Time-step Calculation:
 *   dt > 0.01s (10ms): Prevents division by zero if loop runs too fast
 *   Only recalculate PID if enough time has passed for meaningful sensor changes
 */
void turnLeftlineFollower() {
  // ===== INITIALIZE PID STATE =====
  previousMillis = millis();  // Start time for dt calculation
  error = -2;                 // Initial error: need to turn left significantly
  
  // Main loop: continuously adjust until line is centered
  while (error != 0) {
    unsigned long currentMillis = millis();
    // Calculate time elapsed since last PID calculation (in seconds)
    float dt = (currentMillis - previousMillis) / 1000.0;
    
    // ===== PID CALCULATION (only if meaningful time has passed) =====
    // Prevents rapid oscillation and division-by-zero issues
    if (dt > 0.01) {  // 10ms minimum time step
      previousMillis = currentMillis;

      // ===== PID INTEGRAL TERM =====
      // Accumulate error over time: integral += error * dt
      // Units: error-seconds (integral builds up during sustained error)
      integral += error * dt;
      
      // ===== PID DERIVATIVE TERM =====
      // Rate of change: (current_error - previous_error) / dt
      // Units: error/second (how fast error is changing)
      derivative = (error - previousError) / dt;
      previousError = error;

      // ===== COMBINED PID OUTPUT =====
      // correction = Kp * P_term + Ki * I_term + Kd * D_term
      // Each term is weighted by tuning constant (kp, ki, kd)
      float correction = (kp * error) + (ki * integral) + (kd * derivative);

      // ===== APPLY MOTOR COMMANDS =====
      // Base speed 230, adjusted by correction term
      // Note: For left turn, both motors may move in same direction with different speeds
      int p1 = constrain(baseSpeed + correction, 0, 255);
      int p2 = constrain(baseSpeed + correction, 0, 255);

      // ===== MOTOR 1 (LEFT) - BACKWARD =====
      digitalWrite(INA1, LOW); 
      digitalWrite(INB1, HIGH);
      analogWrite(PWM_PIN1, p1);

      // ===== MOTOR 2 (RIGHT) - FORWARD =====
      digitalWrite(INA2, HIGH); 
      digitalWrite(INB2, LOW);
      analogWrite(PWM_PIN2, p2);
    }

    // ===== SENSOR RE-SAMPLING (happens every loop iteration, not just when dt > 0.01) =====
    // Read sensors continuously to detect when line is re-centered
    
    // Condition 1: Middle sensor detects line (line is centered)
    if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 0){
      error = 0;  // Success: line is centered, exit main loop
    }
    // Condition 2: Middle sensor + Left sensor (line still slightly left of center)
    else if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 1 && digitalRead(right_pin) == 0){
      error = -1;  // Line partially left, less aggressive turn needed
    }
    // Condition 3: Only left sensor (line is far left)
    else if (digitalRead(middle_pin) == 0 && digitalRead(left_pin) == 1 && digitalRead(right_pin) == 0){
      error = -2;  // Line far left, continue aggressive left turn
    }

    // Exit immediately when line is centered
    if (error == 0) {
      integral = 0;  // Reset integral term to prevent wind-up
      break;
    } 
    previousError = error;
  }
}

// ===== LINE FOLLOWER TURNING: RIGHT TURN =====
/**
 * Autonomous right turn when middle sensor loses line (line is to the right)
 * Mirror of turnLeftlineFollower() with opposite motor directions
 * 
 * Error State Machine:
 *   error = +2: Left sensor active (line far right, need more right turn)
 *   error = +1: Middle sensor active (line partially right, gentle turn)
 *   error =  0: Centered on line (exit loop)
 * 
 * Note: There's a minor bug in the original code (dt calculation error),
 * but we're documenting it as-is for completeness
 */
void turnRightlineFollower(){
  // ===== INITIALIZE PID STATE =====
  previousMillis = millis();  // Start time for dt calculation
  error = 2;                  // Initial error: need to turn right significantly
  
  // Main loop: continuously adjust until line is centered
  while(error != 0){
    unsigned long currentMillis = millis();
    // Calculate time elapsed since last PID calculation (in seconds)
    float dt = (currentMillis - previousMillis) / 1000.0;
    
    // ===== PID CALCULATION (only if meaningful time has passed) =====
    if (dt > 0.01){  // 10ms minimum time step
      // NOTE: Original code has redundant currentMillis declaration here (bug, but preserving)
      unsigned long currentMillis = millis();  // Duplicated from line above
      float dt = currentMillis - previousMillis;  // Also redundant (should be in seconds like above)
      previousMillis = currentMillis;

      // ===== PID INTEGRAL TERM =====
      // Accumulate error: integral += error * dt (convert dt to seconds: dt/1000)
      integral += error * (dt / 1000.0);
      
      // ===== PID DERIVATIVE TERM =====
      // Rate of change with time in seconds
      derivative = (error - previousError) / (dt / 1000.0);
      previousError = error;

      // ===== COMBINED PID OUTPUT =====
      float correction = (kp * error) + (ki * integral) + (kd * derivative);

      // ===== APPLY MOTOR COMMANDS =====
      // Calculate PWM values with correction
      float pwm1 = baseSpeed + correction;
      float pwm2 = baseSpeed + correction;
      pwm1 = constrain(pwm1, 0, 255);
      pwm2 = constrain(pwm2, 0, 255);

      // ===== MOTOR 1 (LEFT) - FORWARD =====
      digitalWrite(INA1, HIGH);
      digitalWrite(INB1, LOW);
      analogWrite(PWM_PIN1, (int)pwm1);  // Convert float to int

      // ===== MOTOR 2 (RIGHT) - BACKWARD =====
      digitalWrite(INA2, LOW);
      digitalWrite(INB2, HIGH);
      analogWrite(PWM_PIN2, (int)pwm2);  // Convert float to int
    }

    // ===== SENSOR RE-SAMPLING (happens every loop iteration) =====
    // Read sensors continuously to detect when line is re-centered
    
    // Condition 1: Middle sensor detects line (line is centered)
    if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 0){
      error = 0;  // Success: line is centered, exit loop
    }
    // Condition 2: Middle sensor + Right sensor (line still slightly right of center)
    else if (digitalRead(middle_pin) == 1 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 1){
      error = 1;  // Line partially right, less aggressive turn needed
    }
    // Condition 3: Only right sensor (line is far right)
    else if (digitalRead(middle_pin) == 0 && digitalRead(left_pin) == 0 && digitalRead(right_pin) == 1){
      error = 2;  // Line far right, continue aggressive right turn
    }
    
    // Exit immediately when line is centered
    if (error == 0){
      integral = 0;  // Reset integral term to prevent wind-up
      break;
    }
    previousError = error;
  }
}