// Servo + SensComp sonar "look here" helper.
// The Pi sends:  P,<angle>\n   (angle in degrees, + = right of straight ahead)
// The Arduino turns the servo, waits for it to settle, takes ONE fresh sonar
// reading, and replies:  R,<angle>,<cm>   or   R,<angle>,NONE
#include <Servo.h>

const int INIT_PIN  = 3;
const int ECHO_PIN  = 2;
const int SERVO_PIN = 9;

const int SERVO_CENTER = 90;  // servo angle that points the sensor straight ahead
const int SERVO_DIR    = 1;   // set to -1 if a positive angle swings the sensor LEFT
const int ANGLE_LIMIT  = 80;  // never ask the servo for more than +/- this

const unsigned long ECHO_TIMEOUT_US = 30000UL;  // give up on an echo after 30 ms
const unsigned long INIT_TIMEOUT_MS = 500UL;    // give up waiting for a new sonar cycle
const float CM_PER_US   = 0.01715;              // one-way cm per microsecond
const float MIN_VALID_CM = 20.0;                // anything shorter is not a real echo

Servo servo;
int currentAngle = 0;

// Returns distance in cm, or a negative number if there is no usable reading.
float measureOnce() {
  unsigned long t0 = millis();

  // Wait for INIT to go LOW, then for the NEXT rising edge. This guarantees we
  // start the stopwatch at the beginning of a fresh transmit, never mid-cycle.
  while (digitalRead(INIT_PIN) == HIGH) {
    if (millis() - t0 > INIT_TIMEOUT_MS) return -2;
  }
  while (digitalRead(INIT_PIN) == LOW) {
    if (millis() - t0 > INIT_TIMEOUT_MS) return -2;
  }

  unsigned long start = micros();
  while (digitalRead(ECHO_PIN) == LOW) {
    if (micros() - start > ECHO_TIMEOUT_US) return -1;
  }
  float cm = (micros() - start) * CM_PER_US;
  if (cm < MIN_VALID_CM) return -3;
  return cm;
}

void setup() {
  Serial.begin(115200);
  pinMode(INIT_PIN, INPUT);
  pinMode(ECHO_PIN, INPUT);
  servo.attach(SERVO_PIN);
  servo.write(SERVO_CENTER);
  delay(500);
  Serial.println("START");
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.startsWith("P,")) {
      int angle = constrain(cmd.substring(2).toInt(), -ANGLE_LIMIT, ANGLE_LIMIT);
      int change = abs(angle - currentAngle);
      servo.write(SERVO_CENTER + SERVO_DIR * angle);
      currentAngle = angle;
      delay(80UL + 5UL * change);       // bigger swing = longer settle time

      float cm = measureOnce();
      Serial.print("R,");
      Serial.print(angle);
      Serial.print(",");
      if (cm > 0) Serial.println(cm, 1);
      else        Serial.println("NONE");
    }
  }
}
