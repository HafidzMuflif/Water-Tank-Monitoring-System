/* =====================================
   WATER PUMP CONTROL SYSTEM
   Arduino Uno + DRV8833 (1 Motor)
   FIXED LOGIC + SAFE PID
   ===================================== */

#define IN1_PIN     5
#define IN2_PIN     6
#define SLEEP_PIN   8
#define TRIG_PIN    9
#define ECHO_PIN    10

// ---- CONTROL PARAMETER ----
float setPoint   = 3.0;   // cm (STOP)
float slowStart  = 5.0;   // cm (MULAI MELAMBAT)

// ---- PID PARAMETER ----
float Kp = 0.9;
float Ki = 0.35;
float Kd = 0.08;

// ---- VARIABLE ----
float error, prevError = 0, integral = 0;
float pwmOut = 0;
bool pumpStopped = false;

unsigned long lastTime = 0;
const float dt = 0.05;

float lastValidDistance = 21.0;

// ===============================
float readDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long d = pulseIn(ECHO_PIN, HIGH, 30000);
  if (d == 0) return 999;
  return d * 0.034 / 2.0;
}

// ===============================
void setup() {
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(SLEEP_PIN, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(SLEEP_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(IN1_PIN, 0);

  Serial.begin(9600);
}

// ===============================
void loop() {
  if (millis() - lastTime >= dt * 1000) {
    lastTime = millis();

    // ---- SENSOR FILTER ----
    float d1 = readDistanceCM();
    delay(5);
    float d2 = readDistanceCM();
    delay(5);
    float d3 = readDistanceCM();
    float distance = (d1 + d2 + d3) / 3.0;

    if (distance < 3 || distance > 300) {
      distance = lastValidDistance;
    } else {
      lastValidDistance = distance;
    }

    // ---- HARD STOP ----
    if (distance <= setPoint) {
      pwmOut = 0;
      integral = 0;
      prevError = 0;
      pumpStopped = true;
    }

    // ---- CONTROL ----
    if (!pumpStopped) {
      // PID ERROR (menuju SETPOINT)
      error = distance - setPoint;

      integral += error * dt;
      integral = constrain(integral, -6, 6);

      float derivative = (error - prevError) / dt;
      prevError = error;

      // BASE PWM TURUN SAAT MENDEKAT
      float basePWM;
      if (distance >= slowStart) {
        basePWM = 220;  // jauh → cepat (TIDAK FULL)
      } else {
        basePWM = map(distance, setPoint, slowStart, 0, 180);
      }

      pwmOut = basePWM + (Kp * error) + (Ki * integral) + (Kd * derivative);
      pwmOut = constrain(pwmOut, 0, 255);
    }

    analogWrite(IN1_PIN, pwmOut);

    // ---- SERIAL PLOTTER ----
    Serial.print(setPoint);
    Serial.print(" ");
    Serial.println(distance);
  }
}
