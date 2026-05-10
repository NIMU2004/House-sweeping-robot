// =====================================================
// SWEEPING ROBOT - 3 ULTRASONIC SENSORS
// =====================================================
// - Front Center (15cm) → turn (check IR first)
// - Front Right detects obstacle → turn LEFT 45°
// - Front Left detects obstacle → turn RIGHT 45°
// - Both sides blocked → back up until both IR clear
// - Gyro flip detection → robot stops
// =====================================================

#include <Wire.h>
#include <MPU6050.h>

// ============= PIN DEFINITIONS =============
// Motors
#define LEFT_PWM     5
#define LEFT_DIR1    7
#define LEFT_DIR2    8
#define RIGHT_PWM    6
#define RIGHT_DIR1   9
#define RIGHT_DIR2   10

// Front Center Ultrasonic
#define CENTER_TRIG  2
#define CENTER_ECHO  3

// Front Right Ultrasonic
#define RIGHT_TRIG   4
#define RIGHT_ECHO   11

// Front Left Ultrasonic
#define LEFT_TRIG    12
#define LEFT_ECHO    A2

// IR Sensors (LOW = blocked)
#define IR_RIGHT     A0
#define IR_LEFT      A1

// ============= CONSTANTS =============
#define CENTER_DANGER     15      // 15cm - turn
#define SIDE_DANGER       10      // 20cm - side obstacle
#define NORMAL_SPEED      250
#define BACKUP_SPEED      200
#define TURN_45_TIME      2000     // milliseconds for 45° turn
#define TURN_90_TIME      4000     // milliseconds for 90° turn

// ============= GYRO =============
MPU6050 mpu;
float yaw = 0;
float yawOffset = 0;
unsigned long lastGyroTime = 0;

// ============= SETUP =============
void setup() {
  // Motor pins
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(LEFT_DIR1, OUTPUT);
  pinMode(LEFT_DIR2, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(RIGHT_DIR1, OUTPUT);
  pinMode(RIGHT_DIR2, OUTPUT);
  
  // Center ultrasonic
  pinMode(CENTER_TRIG, OUTPUT);
  pinMode(CENTER_ECHO, INPUT);
  
  // Right ultrasonic
  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);
  
  // Left ultrasonic
  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);
  
  // IR sensors
  pinMode(IR_RIGHT, INPUT_PULLUP);
  pinMode(IR_LEFT, INPUT_PULLUP);
  
  // Gyro
  Wire.begin();
  mpu.initialize();
  
  // Calibrate gyro
  delay(500);
  long sum = 0;
  for (int i = 0; i < 100; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sum += gz;
    delay(5);
  }
  yawOffset = (sum / 100.0) / 131.0;
  yaw = 0;
  lastGyroTime = micros();
  
  delay(1000);
}

// ============= ULTRASONIC FUNCTIONS =============
int getCenterDistance() {
  digitalWrite(CENTER_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(CENTER_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(CENTER_TRIG, LOW);
  long duration = pulseIn(CENTER_ECHO, HIGH, 30000);
  if (duration == 0) return 999;
  return duration / 58;
}

int getRightDistance() {
  digitalWrite(RIGHT_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(RIGHT_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(RIGHT_TRIG, LOW);
  long duration = pulseIn(RIGHT_ECHO, HIGH, 30000);
  if (duration == 0) return 999;
  return duration / 58;
}

int getLeftDistance() {
  digitalWrite(LEFT_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(LEFT_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(LEFT_TRIG, LOW);
  long duration = pulseIn(LEFT_ECHO, HIGH, 30000);
  if (duration == 0) return 999;
  return duration / 58;
}

// ============= IR FUNCTIONS =============
bool isRightBlocked() {
  return (digitalRead(IR_RIGHT) == LOW);
}

bool isLeftBlocked() {
  return (digitalRead(IR_LEFT) == LOW);
}

// ============= GYRO FUNCTIONS =============
bool isRobotFlipped() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  return (az < -10000);
}

// ============= MOTOR FUNCTIONS =============
void stopMotors() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}

void moveForward() {
  digitalWrite(LEFT_DIR1, HIGH);
  digitalWrite(LEFT_DIR2, LOW);
  digitalWrite(RIGHT_DIR1, HIGH);
  digitalWrite(RIGHT_DIR2, LOW);
  analogWrite(LEFT_PWM, NORMAL_SPEED);
  analogWrite(RIGHT_PWM, NORMAL_SPEED);
}

void moveBackward() {
  digitalWrite(LEFT_DIR1, LOW);
  digitalWrite(LEFT_DIR2, HIGH);
  digitalWrite(RIGHT_DIR1, LOW);
  digitalWrite(RIGHT_DIR2, HIGH);
  analogWrite(LEFT_PWM, BACKUP_SPEED);
  analogWrite(RIGHT_PWM, BACKUP_SPEED);
}

void turnRight45() {
  // Turn right 45 degrees: left wheel forward, right wheel backward
  digitalWrite(LEFT_DIR1, HIGH);
  digitalWrite(LEFT_DIR2, LOW);
  digitalWrite(RIGHT_DIR1, LOW);
  digitalWrite(RIGHT_DIR2, HIGH);
  analogWrite(LEFT_PWM, 250);
  analogWrite(RIGHT_PWM, 250);
  delay(TURN_45_TIME);
  stopMotors();
}

void turnLeft45() {
  // Turn left 45 degrees: left wheel backward, right wheel forward
  digitalWrite(LEFT_DIR1, LOW);
  digitalWrite(LEFT_DIR2, HIGH);
  digitalWrite(RIGHT_DIR1, HIGH);
  digitalWrite(RIGHT_DIR2, LOW);
  analogWrite(LEFT_PWM, 250);
  analogWrite(RIGHT_PWM, 250);
  delay(TURN_45_TIME);
  stopMotors();
}

void turnRight90() {
  digitalWrite(LEFT_DIR1, LOW);
  digitalWrite(LEFT_DIR2, HIGH);
  digitalWrite(RIGHT_DIR1, HIGH);
  digitalWrite(RIGHT_DIR2, LOW);
  analogWrite(LEFT_PWM, 250);
  analogWrite(RIGHT_PWM, 250);
  delay(TURN_90_TIME);
  stopMotors();
}

void turnLeft90() {
  digitalWrite(LEFT_DIR1, HIGH);
  digitalWrite(LEFT_DIR2, LOW);
  digitalWrite(RIGHT_DIR1, LOW);
  digitalWrite(RIGHT_DIR2, HIGH);
  analogWrite(LEFT_PWM, 250);
  analogWrite(RIGHT_PWM, 250);
  delay(TURN_90_TIME);
  stopMotors();
}

// ============= MAIN LOOP =============
void loop() {
  // Check if robot is flipped
  if (isRobotFlipped()) {
    stopMotors();
    while(1) { delay(1000); }
  }
  
  // Read all sensors
  int centerDist = getCenterDistance();
  int rightDist = getRightDistance();
  int leftDist = getLeftDistance();
  bool rightIR = isRightBlocked();
  bool leftIR = isLeftBlocked();
  
  // ===== PRIORITY 1: Front Right Obstacle =====
  if (rightDist < SIDE_DANGER && rightDist > 0) {
    // Front right sensor detected something - turn LEFT 45°
    stopMotors();
    delay(50);
    turnLeft45();
    moveForward();
    delay(300);
    return;
  }
  
  // ===== PRIORITY 2: Front Left Obstacle =====
  if (leftDist < SIDE_DANGER && leftDist > 0) {
    // Front left sensor detected something - turn RIGHT 45°
    stopMotors();
    delay(50);
    turnRight45();
    moveForward();
    delay(300);
    return;
  }
  
  // ===== PRIORITY 3: Front Center Obstacle at 15cm =====
  if (centerDist < CENTER_DANGER && centerDist > 0) {
    stopMotors();
    delay(100);
    
    // Check right IR first
    if (!rightIR) {
      turnRight90();
    }
    else if (!leftIR) {
      turnLeft90();
    }
    else {
      // Both sides blocked - back up until both IR clear
      while (isRightBlocked() && isLeftBlocked()) {
        moveBackward();
        delay(50);
      }
      stopMotors();
      delay(100);
      
      if (!isRightBlocked()) {
        turnRight90();
      } else {
        turnLeft90();
      }
    }
    
    moveForward();
    delay(300);
    return;
  }
  
  // ===== NO OBSTACLES - GO STRAIGHT =====
  moveForward();
  delay(30);
}