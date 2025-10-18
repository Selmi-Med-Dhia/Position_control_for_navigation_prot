#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <TimerOne.h>


#define PI 3.14159265358979323846
#define FAST_READ(pin) \
    ((pin == 2) ? ((PINE >> 4) & 1) : \
     (pin == 3) ? ((PINE >> 5) & 1) : \
     (pin == 18) ? ((PIND >> 3) & 1) : \
     (pin == 19) ? ((PIND >> 2) & 1) : 0)
# define SGN(x) ((x>0)-(x<0))
/* code zgaf li mech asservissement */

LiquidCrystal_I2C lcd(0x27, 16, 2); // I2C address 0x27, 16x2 LCD


String decimalToBinary(int n) {
  String bin = "";
  
  if (n == 0) return "0";  // edge case

  while (n > 0) {
    bin = String(n % 2) + bin;  // prepend remainder
    n = n / 2;
  }

  return bin;
}

/* code zgaf end */

int motor_right_a = 6; // PWM
int motor_right_b = 7; // PWM
int motor_left_a = 4;  // PWM 
int motor_left_b = 5; // PWM

int min_PWM = 90;
int max_PWM = 160;

int encoder_RA = 2; // interrupt 0
int encoder_RB = 3; // interrupt 1
int encoder_LA = 18; // interrupt 5
int encoder_LB = 19; // interrupt 4

float wheel_diameter = 80; // in mm
float wheel_spacing = 330;

volatile long encoderLeftCount = 0;
volatile long encoderRightCount = 0;

// PID

long target_encoder_count_R = 0;
float kp_R = 0.5;
float ki_R = 0.1;
float kd_R = 0.5;
long integral_R = 0;
long last_error_R = 0;

long target_encoder_count_L = 0;
float kp_L = 0.5;
float ki_L = 0.1;
float kd_L = 0.5; 
long integral_L = 0;
long last_error_L = 0;

long last_time = 0;

float CPR = 800.0;

void encoderISR() {
  if (FAST_READ(encoder_RB) == FAST_READ(encoder_RA)) {
    encoderRightCount --;
  } else {
    encoderRightCount ++;
  }
}

void encoderISL() {
  if (FAST_READ(encoder_LB) == FAST_READ(encoder_LA)) {
    encoderLeftCount ++;
  } else {
    encoderLeftCount --;
  }
}

void run_motor_R(int speed) {
  if (abs(speed) < min_PWM) {
    speed = 0;
  }
  if (speed > 0) {
    analogWrite(motor_right_a, min(speed, 255));
    analogWrite(motor_right_b, 0);
  } else{
    analogWrite(motor_right_a, 0);
    analogWrite(motor_right_b, min(-speed, 255));
  }
}

void run_motor_L(int speed) {
  if (abs(speed) < min_PWM) {
    speed = 0;
  }
  if (speed > 0) {
    analogWrite(motor_left_a, min(speed, 255));
    analogWrite(motor_left_b, 0);
  } else{
    analogWrite(motor_left_a, 0);
    analogWrite(motor_left_b, min(-speed, 255));
  }
}

void set_move_distance_counts(float distance_mm) {
  long counts = (distance_mm * CPR) / (PI * wheel_diameter);
  target_encoder_count_R += counts;
  target_encoder_count_L += counts;
}

void set_rotate_angle_counts(float angle_deg) {
  float distance_per_wheel = (PI * wheel_spacing * angle_deg) / 360.0;
  long counts = (distance_per_wheel * CPR) / (PI * wheel_diameter);
  target_encoder_count_R += counts;
  target_encoder_count_L -= counts;
}

void setup() {
  Serial.begin(9600);

  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(18, INPUT_PULLUP);
  pinMode(19, INPUT_PULLUP);
  
  attachInterrupt(digitalPinToInterrupt(encoder_RA), encoderISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoder_LA), encoderISL,  CHANGE);

  last_time = micros()- 10000;


  delay(2000);
  set_rotate_angle_counts(180.0);
}

void loop() {
  long error = target_encoder_count_R - encoderRightCount;

  if (abs(error) <30 ) {
    kp_R = 1;
    ki_R = 0.02;
    kd_R = 0;
  }else{
    kp_R = 0.5;
    ki_R = 0.1;
    kd_R = 0.5;
  }

  float dt = (micros() - last_time)/1000000.0;
  integral_R = (SGN(error) != SGN(last_error_R))? 0 : integral_R + error * dt;
  float derivative = (error - last_error_R)/ dt;

  int output = kp_R * error + ki_R * integral_R + kd_R * derivative + min_PWM*SGN(error);
  output = constrain(output, -max_PWM, max_PWM);
  last_error_R = error;

  run_motor_R(output);

  error = target_encoder_count_L - encoderLeftCount;

  if (abs(error) <30 ) {
    kp_L = 1;
    ki_L = 0.02;
    kd_L = 0;
  }else{
    kp_L = 0.5;
    ki_L = 0.1;
    kd_L = 0.5;
  }
  integral_L = (SGN(error) != SGN(last_error_L))? 0 : integral_L + error * dt;
  derivative = (error - last_error_L)/ dt;

  output = kp_L * error + ki_L * integral_L + kd_L * derivative + min_PWM*SGN(error);
  output = constrain(output, -max_PWM, max_PWM);
  last_error_L = error;

  run_motor_L(output);

  last_time = micros();

  Serial.print("Target R counts: "); Serial.println(output);
  Serial.print("Target L counts: "); Serial.println(integral_L);
  delay(10);
}