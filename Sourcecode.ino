#include <Arduino.h>
#include <math.h>

// ─── Motors ───────────────────────────────────────────────────────────────────
#define enL  5
#define inL1 22
#define inL2 24
#define enR  4
#define inR1 26
#define inR2 28

// ─── IR Sensors ───────────────────────────────────────────────────────────────
int in1 = 8, in2 = 9, in3 = 10, in4 = 11, in5 = 12;

// ─── Encoders ─────────────────────────────────────────────────────────────────
int encoderPinR1 = 18;
int encoderPinR2 = 19;
int encoderPinL1 = 2;
int encoderPinL2 = 3;
volatile int  lastEncodedL = 0, lastEncodedR = 0;
volatile long encoderValueL = 0, encoderValueR = 0;

// ─── HC-SR04 Ultrasonic ───────────────────────────────────────────────────────
#define TRIG_PIN        30
#define ECHO_PIN        31
#define OBSTACLE_CM     20   // trigger avoidance below this distance

// ─── PID ──────────────────────────────────────────────────────────────────────
int   error = 0, lastError = 0;
int   P = 0, I = 0, D = 0;
float Kp = 30, Ki = 0, Kd = 0.5;
#define BASE_SPEED 120

// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(9600);
  Serial2.begin(9600);   // OpenMV camera on pins 16 (TX2) / 17 (RX2)

  pinMode(inR1, OUTPUT); pinMode(inR2, OUTPUT);
  pinMode(inL1, OUTPUT); pinMode(inL2, OUTPUT);
  pinMode(enR,  OUTPUT); pinMode(enL,  OUTPUT);

  pinMode(encoderPinR1, INPUT_PULLUP); pinMode(encoderPinR2, INPUT_PULLUP);
  pinMode(encoderPinL1, INPUT_PULLUP); pinMode(encoderPinL2, INPUT_PULLUP);
  digitalWrite(encoderPinR1, HIGH);    digitalWrite(encoderPinR2, HIGH);
  digitalWrite(encoderPinL1, HIGH);    digitalWrite(encoderPinL2, HIGH);
  attachInterrupt(5, updateEncoderR, CHANGE);
  attachInterrupt(4, updateEncoderR, CHANGE);
  attachInterrupt(0, updateEncoderL, CHANGE);
  attachInterrupt(1, updateEncoderL, CHANGE);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(in1, INPUT); pinMode(in2, INPUT); pinMode(in3, INPUT);
  pinMode(in4, INPUT); pinMode(in5, INPUT);
}

// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  int s1 = digitalRead(in1), s2 = digitalRead(in2), s3 = digitalRead(in3);
  int s4 = digitalRead(in4), s5 = digitalRead(in5);

  // All white → end of line, switch to goal navigation
  if (s1==1 && s2==1 && s3==1 && s4==1 && s5==1) {
    robotStop(); delay(1000);
    to_goal();   delay(16000);
    robotStop(); delay(15000);
    return;
  }

  // ── Obstacle detection ────────────────────────────────────────────────────
  long dist = getDistance();
  if (dist > 0 && dist < OBSTACLE_CM) {
    avoidObstacle();
    return;
  }

  // ── Traffic sign detection (OpenMV sends one char per sign) ───────────────
  // Expected: 'S'=Stop  'L'=Turn Left  'R'=Turn Right  'U'=Turn Around
  if (Serial2.available()) {
    char sign = Serial2.read();
    switch (sign) {
      case 'S': handleStop();        return;
      case 'L': handleTurnLeft();    return;
      case 'R': handleTurnRight();   return;
      case 'U': handleTurnAround();  return;
    }
  }

  // ── Normal PID line following ─────────────────────────────────────────────
  // 1 = white, 0 = black
  if      (s1==1&&s2==0&&s3==0&&s4==0&&s5==0) { error = -4; PID_control(); }
  else if (s1==1&&s2==1&&s3==0&&s4==0&&s5==0) { error = -4; PID_control(); }
  else if (s1==0&&s2==1&&s3==0&&s4==0&&s5==0) { error = -4; PID_control(); }
  else if (s1==0&&s2==1&&s3==1&&s4==0&&s5==0) { error = -2; PID_control(); }
  else if (s1==0&&s2==0&&s3==1&&s4==0&&s5==0) { error =  0; PID_control(); }
  else if (s1==0&&s2==0&&s3==1&&s4==1&&s5==0) { error =  2; PID_control(); }
  else if (s1==0&&s2==0&&s3==0&&s4==1&&s5==0) { error =  4; PID_control(); }
  else if (s1==0&&s2==0&&s3==0&&s4==1&&s5==1) { error =  4; PID_control(); }
  else if (s1==0&&s2==0&&s3==0&&s4==0&&s5==1) { error =  4; PID_control(); }
}

// ─── Ultrasonic ───────────────────────────────────────────────────────────────
long getDistance() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30 ms timeout
  if (duration == 0) return -1;
  return duration * 0.034 / 2;  // cm
}

// ─── Obstacle avoidance (S-curve around obstacle, back onto the line) ─────────
// Timing values need calibration based on robot speed and track width.
void avoidObstacle() {
  robotStop(); delay(300);
  spinRight(450);                   // turn right ~90°
  driveForward(150, 150); delay(900); // clear obstacle width
  spinLeft(450);                    // face forward again
  driveForward(150, 150); delay(1100); // pass obstacle length
  spinLeft(450);                    // turn left ~90° back toward line
  driveForward(150, 150); delay(900); // re-approach line
  spinRight(450);                   // straighten up
  // line following resumes on next loop() iteration
}

// ─── Traffic sign responses ───────────────────────────────────────────────────
void handleStop() {
  robotStop();
  delay(3000);
}

void handleTurnLeft() {
  robotStop(); delay(200);
  spinLeft(500);  // ~90° left; calibrate delay as needed
}

void handleTurnRight() {
  robotStop(); delay(200);
  spinRight(500); // ~90° right; calibrate delay as needed
}

void handleTurnAround() {
  robotStop(); delay(200);
  spinRight(1050); // ~180°; calibrate delay as needed
}

// ─── Motor primitives ─────────────────────────────────────────────────────────
void robotStop() {
  analogWrite(enR, 0); analogWrite(enL, 0);
  digitalWrite(inR1, 0); digitalWrite(inR2, 0);
  digitalWrite(inL1, 0); digitalWrite(inL2, 0);
}

void driveForward(int speedR, int speedL) {
  digitalWrite(inL1, 1); digitalWrite(inL2, 0);
  digitalWrite(inR1, 1); digitalWrite(inR2, 0);
  analogWrite(enR, speedR);
  analogWrite(enL, speedL);
}

// Spin left in place for ms milliseconds then stop
void spinLeft(int ms) {
  digitalWrite(inL1, 0); digitalWrite(inL2, 1); // left backward
  digitalWrite(inR1, 1); digitalWrite(inR2, 0); // right forward
  analogWrite(enR, 150); analogWrite(enL, 150);
  delay(ms);
  robotStop();
}

// Spin right in place for ms milliseconds then stop
void spinRight(int ms) {
  digitalWrite(inL1, 1); digitalWrite(inL2, 0); // left forward
  digitalWrite(inR1, 0); digitalWrite(inR2, 1); // right backward
  analogWrite(enR, 150); analogWrite(enL, 150);
  delay(ms);
  robotStop();
}

// ─── PID ──────────────────────────────────────────────────────────────────────
void PID_control() {
  P = error;
  I = I + error;
  D = error - lastError;
  lastError = error;
  int motorspeed  = P*Kp + I*Ki + D*Kd;
  int motorspeedL = BASE_SPEED + motorspeed;
  int motorspeedR = BASE_SPEED - motorspeed;
  if (motorspeedL > 255)        motorspeedL = 255;
  if (motorspeedR > 255)        motorspeedR = 255;
  if (motorspeedL < BASE_SPEED) motorspeedL = BASE_SPEED;
  if (motorspeedR < BASE_SPEED) motorspeedR = BASE_SPEED;
  driveForward(motorspeedR, motorspeedL);
}

// ─── Encoder ISRs ─────────────────────────────────────────────────────────────
void updateEncoderL() {
  int MSBL = digitalRead(encoderPinL1);
  int LSBL = digitalRead(encoderPinL2);
  int encodedL = (MSBL << 1) | LSBL;
  int sumL = (lastEncodedL << 2) | encodedL;
  if (sumL==0b1101||sumL==0b0100||sumL==0b0010||sumL==0b1011) encoderValueL--;
  if (sumL==0b1110||sumL==0b0111||sumL==0b0001||sumL==0b1000) encoderValueL++;
  lastEncodedL = encodedL;
}

void updateEncoderR() {
  int MSBR = digitalRead(encoderPinR1);
  int LSBR = digitalRead(encoderPinR2);
  int encodedR = (MSBR << 1) | LSBR;
  int sumR = (lastEncodedR << 2) | encodedR;
  if (sumR==0b1101||sumR==0b0100||sumR==0b0010||sumR==0b1011) encoderValueR--;
  if (sumR==0b1110||sumR==0b0111||sumR==0b0001||sumR==0b1000) encoderValueR++;
  lastEncodedR = encodedR;
}

// ─── Polar-coordinate goal navigation ─────────────────────────────────────────
void to_goal() {
  double x = 0, y = 0;
  double x2 = 2.4, y2 = 0.77;
  double theta2 = 15, theta = 0;
  double gamma = 3, lamda = 6, h = 1;
  double d = 0.17, r = 43;

  double rho   = sqrt((x2-x)*(x2-x) + (y2-y)*(y2-y));
  double phi   = atan2((y2-y), (x2-x)) - theta2;
  double alpha = phi + theta2 - theta;

  double v  = gamma * cos(alpha) * rho;
  double w  = lamda * alpha + gamma * cos(alpha) * sin(alpha) * (alpha + h*phi) / alpha;
  double vr = v + d*w/2;
  double vl = v - d*w/2;
  double wr = vr / r * 60 / (2 * 3.14159);
  double wl = vl / r * 60 / (2 * 3.14159);

  float realPWM_R = 4200*wr * 130.0 / (6000.0*60) + 220;
  float realPWM_L = 4200*wl * 130.0 / (6000.0*60) + 100;

  Serial.print("PWM L: "); Serial.println(realPWM_L);
  Serial.print("PWM R: "); Serial.println(realPWM_R);

  digitalWrite(inR1, 1); digitalWrite(inR2, 0);
  digitalWrite(inL1, 1); digitalWrite(inL2, 0);
  analogWrite(enR, realPWM_R);
  analogWrite(enL, realPWM_L);
}
