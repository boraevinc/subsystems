/*
  STIRRING - PI speed control
  D2  <- Hall sensor (70 pulses per turn)
  D10 -> motor MOSFET gate

  Type a speed in RPM in the Serial Monitor (115200 baud, "Newline"),
  e.g. 1000. Type 0 to stop.
*/

const int PIN_HALL  = D2;
const int PIN_MOTOR = D10;

const float KP = 0.8;   // PWM per RPM of error
const float KI = 5.5;   // PWM per RPM of error, per second

volatile unsigned long pulses = 0;   // counted by the interrupt
unsigned long lastPulses = 0;
unsigned long lastTime = 0;
float target = 0;                    // 0 = stopped
float integral = 0;

void IRAM_ATTR onPulse() { pulses++; }

void setup() {
  ledcAttach(PIN_MOTOR, 20000, 10);  // 20 kHz PWM, 0-1023
  ledcWrite(PIN_MOTOR, 0);
  pinMode(PIN_HALL, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL), onPulse, RISING);
  Serial.begin(115200);
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) target = line.toFloat();
  }

  // Speed = turns since last time / minutes since last time
  unsigned long now = millis();
  unsigned long count = pulses;
  float dt = (now - lastTime) / 1000.0;           // seconds
  float rpm = (count - lastPulses) / 70.0 / dt * 60.0;
  lastPulses = count;
  lastTime = now;

  // PI control
  int pwm = 0;
  if (target > 0) {
    float error = target - rpm;
    integral = constrain(integral + KI * error * dt, 0, 1023);
    pwm = constrain(KP * error + integral, 0, 1023);
  } else {
    integral = 0;
  }
  ledcWrite(PIN_MOTOR, pwm);

  Serial.print("RPM:");     Serial.print(rpm, 0);
  Serial.print(",Target:"); Serial.print(target, 0);
  Serial.print(",PWM:");    Serial.println(pwm);
  delay(100);
}
