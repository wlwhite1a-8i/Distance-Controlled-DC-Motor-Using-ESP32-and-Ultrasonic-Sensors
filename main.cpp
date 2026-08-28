#include <Arduino.h>

// ======================================================
// ULTRASONIC SENSOR PINS
// ======================================================

const int trigPin = 25;
const int echoPin = 33;

// ======================================================
// L293D MOTOR DRIVER PINS
// ======================================================

const int in1Pin = 12;
const int in2Pin = 14;
const int enablePin = 13;

// ======================================================
// PWM SETTINGS
// ======================================================

// ESP32 PWM channel
const int pwmChannel = 0;

// PWM frequency
const int pwmFrequency = 1000;

// 11-bit PWM = 0 through 2047
const int pwmResolution = 11;

// ======================================================
// EXPERIMENTAL MOTOR VALUES
// CHANGE THESE AFTER TESTING YOUR MOTOR
// ======================================================

const int PWM_MIN_FORWARD = 700;
const int PWM_MIN_REVERSE = 700;
const int PWM_MAX = 1800;

// ======================================================
// DISTANCE REGIONS
// ======================================================

// Below 10 cm = reverse
const float REVERSE_LIMIT = 10.0;

// 10 through 13 cm = stop
const float FORWARD_LIMIT = 13.0;

// 30 cm and above = maximum forward
const float MAX_SPEED_DISTANCE = 30.0;

// Approximate sensor limits.
// Replace these with your experimentally measured limits.
const float SENSOR_MIN_VALID = 2.0;
const float SENSOR_MAX_VALID = 400.0;

// ======================================================
// DIRECTION TRACKING
// ======================================================

// -1 = reverse
//  0 = stopped
//  1 = forward

int lastDirection = 0;


// ======================================================
// FUNCTION DECLARATIONS
// ======================================================

float getDistance();
float getFilteredDistance();

void stopMotor();
void driveMotor(int direction, int pwm);

int mapFloat(
  float value,
  float inputMin,
  float inputMax,
  int outputMin,
  int outputMax
);


// ======================================================
// SETUP
// ======================================================

void setup() {

  Serial.begin(115200);

  // ----------------------------
  // Ultrasonic setup
  // ----------------------------

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  digitalWrite(trigPin, LOW);

  // ----------------------------
  // Motor setup
  // ----------------------------

  pinMode(in1Pin, OUTPUT);
  pinMode(in2Pin, OUTPUT);

  // Older ESP32 Arduino API used by many PlatformIO installs
  ledcSetup(
    pwmChannel,
    pwmFrequency,
    pwmResolution
  );

  ledcAttachPin(
    enablePin,
    pwmChannel
  );

  // Start safely
  stopMotor();

  Serial.println();
  Serial.println("================================");
  Serial.println("Ultrasonic + Motor Control");
  Serial.println("================================");
}


// ======================================================
// MAIN LOOP
// ======================================================

void loop() {

  float distance = getFilteredDistance();

  // --------------------------------------------------
  // INVALID SENSOR READING
  // --------------------------------------------------

  if (distance < 0) {

    stopMotor();

    Serial.println(
      "INVALID SENSOR READING -> MOTOR STOPPED"
    );

    delay(100);

    return;
  }

  Serial.print("Distance: ");
  Serial.print(distance, 2);
  Serial.print(" cm | ");

  // ==================================================
  // REGION 1
  // DISTANCE BELOW 10 CM
  // REVERSE
  // ==================================================

  if (distance < REVERSE_LIMIT) {

    // Reverse gets faster as object gets closer

    int pwm = mapFloat(
      distance,
      REVERSE_LIMIT,
      SENSOR_MIN_VALID,
      PWM_MIN_REVERSE,
      PWM_MAX
    );

    pwm = constrain(
      pwm,
      PWM_MIN_REVERSE,
      PWM_MAX
    );

    driveMotor(-1, pwm);

    Serial.print("REVERSE | PWM = ");
    Serial.println(pwm);
  }


  // ==================================================
  // REGION 2
  // 10 THROUGH 13 CM
  // DEADBAND
  // ==================================================

  else if (distance <= FORWARD_LIMIT) {

    stopMotor();

    Serial.println(
      "DEADBAND -> STOP"
    );
  }


  // ==================================================
  // REGION 3
  // ABOVE 13 CM BUT BELOW 30 CM
  // PROPORTIONAL FORWARD SPEED
  // ==================================================

  else if (distance < MAX_SPEED_DISTANCE) {

    int pwm = mapFloat(
      distance,
      FORWARD_LIMIT,
      MAX_SPEED_DISTANCE,
      PWM_MIN_FORWARD,
      PWM_MAX
    );

    pwm = constrain(
      pwm,
      PWM_MIN_FORWARD,
      PWM_MAX
    );

    driveMotor(1, pwm);

    Serial.print("FORWARD | PWM = ");
    Serial.println(pwm);
  }


  // ==================================================
  // REGION 4
  // 30 CM OR GREATER
  // MAXIMUM FORWARD
  // ==================================================

  else {

    driveMotor(
      1,
      PWM_MAX
    );

    Serial.print(
      "MAX FORWARD | PWM = "
    );

    Serial.println(PWM_MAX);
  }

  delay(100);
}


// ======================================================
// GET ONE ULTRASONIC DISTANCE READING
// ======================================================

float getDistance() {

  // Make sure trigger starts LOW
  digitalWrite(trigPin, LOW);
  delayMicroseconds(5);

  // Send 10 microsecond trigger pulse
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  // Wait for echo.
  // 30000 microseconds = timeout protection.
  unsigned long duration =
    pulseIn(
      echoPin,
      HIGH,
      30000
    );

  // No echo received
  if (duration == 0) {
    return -1;
  }

  // Calculate distance in centimeters
  float distance =
    (duration * 0.0343) / 2.0;

  // Treat readings outside expected sensor range
  // as invalid.
  if (
    distance < SENSOR_MIN_VALID ||
    distance > SENSOR_MAX_VALID
  ) {
    return -1;
  }

  return distance;
}


// ======================================================
// FILTER SENSOR READINGS
// ======================================================

float getFilteredDistance() {

  const int samples = 5;

  float total = 0.0;

  for (int i = 0; i < samples; i++) {

    float reading = getDistance();

    // Assignment requires invalid readings
    // to cause a safe stopped state.
    if (reading < 0) {
      return -1;
    }

    total += reading;

    delay(20);
  }

  return total / samples;
}


// ======================================================
// MOTOR CONTROL
// ======================================================

void driveMotor(
  int direction,
  int pwm
) {

  pwm = constrain(
    pwm,
    0,
    2047
  );

  // --------------------------------------------------
  // IMPORTANT:
  // Stop briefly before changing direction.
  // --------------------------------------------------

  if (
    lastDirection != 0 &&
    direction != lastDirection
  ) {

    stopMotor();

    delay(100);
  }


  // --------------------------------------------------
  // FORWARD
  // --------------------------------------------------

  if (direction == 1) {

    digitalWrite(
      in1Pin,
      HIGH
    );

    digitalWrite(
      in2Pin,
      LOW
    );

    lastDirection = 1;
  }


  // --------------------------------------------------
  // REVERSE
  // --------------------------------------------------

  else if (direction == -1) {

    digitalWrite(
      in1Pin,
      LOW
    );

    digitalWrite(
      in2Pin,
      HIGH
    );

    lastDirection = -1;
  }


  // Apply PWM speed
  ledcWrite(
    pwmChannel,
    pwm
  );
}


// ======================================================
// SAFE MOTOR STOP
// ======================================================

void stopMotor() {

  // PWM = 0
  ledcWrite(
    pwmChannel,
    0
  );

  // Both direction inputs LOW
  digitalWrite(
    in1Pin,
    LOW
  );

  digitalWrite(
    in2Pin,
    LOW
  );

  lastDirection = 0;
}


// ======================================================
// FLOATING-POINT MAP FUNCTION
// ======================================================

int mapFloat(
  float value,
  float inputMin,
  float inputMax,
  int outputMin,
  int outputMax
) {

  float result =
    (value - inputMin) *
    (outputMax - outputMin) /
    (inputMax - inputMin) +
    outputMin;

  return (int)result;
}