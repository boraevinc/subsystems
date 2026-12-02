/*
  BIOREACTOR - heating + stirring + pH in one sketch

  HEATING  (bang-bang)       A0 <- thermistor divider    D9  -> heater MOSFET
  STIRRING (PI speed)        D2 <- Hall sensor           D10 -> motor MOSFET
  pH       (try and wait)    A1 <- pH board              D5  -> acid pump
                                                         D6  -> alkali pump

  ESP32 link (UART):         D1 (TX) -> ESP32 GPIO26
                             D0 (RX) <- ESP32 GPIO27
                             GND     -- ESP32 GND

  Commands work from the USB Serial Monitor (115200 baud, "Newline")
  AND from the ESP32. The status line is sent to both.
    t 30     temperature target in C     (25 to 35,    t 0 = heater off)
    r 1000   stirring target in RPM      (500 to 1500, r 0 = motor off)
    p 5      pH target                   (3 to 7,      p 0 = pumps off)
    x        everything off
  A value outside the range is moved to the nearest limit.
*/

// ---------- Pins ----------
const int PIN_THERM  = A0;
const int PIN_HEATER = D9;
const int PIN_HALL   = D2;
const int PIN_MOTOR  = D10;
const int PIN_PH     = A1;
const int PIN_ACID   = D5;
const int PIN_BASE   = D6;

// ---------- Settings ----------
const float KP = 0.8;              // stirring: PWM per RPM of error
const float KI = 5.5;              // stirring: PWM per RPM of error, per second

const float VOLTS_AT_PH7 = 2.00;   // pH calibration (measure with ph_simple)
const float VOLTS_AT_PH4 = 1.14;
const float PH_BAND = 0.2;         // pH: close enough, don't dose
const int   DOSE_MS = 500;         // how long one squirt runs
const long  WAIT_MS = 30000;       // time to mix after a squirt
const float MIN_RPM_TO_DOSE = 100; // only dose while stirring, so the squirt mixes in

// ---------- Targets (0 = off) ----------
float tempTarget = 0;
float rpmTarget  = 0;
float phTarget   = 0;

// ---------- Readings (kept for printing) ----------
float temp = 0, rpm = 0, ph = 0;
int   pwm = 0;
bool  heaterOn = false;
int   pump = 0;                    // -1 acid, 1 alkali, 0 none (this second)

// ---------- Stirring state ----------
volatile unsigned long pulses = 0; // counted by the interrupt
unsigned long lastPulses = 0;
unsigned long lastStirTime = 0;
float integral = 0;

// ---------- Other state ----------
unsigned long lastDose = 0;
unsigned long lastSlow = 0;

void IRAM_ATTR onPulse() { pulses++; }

// ================= HEATING =================
float readTemp() {
  long sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(PIN_THERM);
  float mv = sum / 32.0;
  float r = 10000.0 * mv / (3300.0 - mv);                     // divider -> ohms
  float kelvin = 1.0 / (1.0 / 298.15 + log(r / 10000.0) / 4220.0);
  return kelvin - 273.15 - 1.3;                              // -1.3 calibration
}

void heating() {
  temp = readTemp();
  // Safety: a reading outside 5-40 C (e.g. unplugged thermistor) = heater off
  heaterOn = temp < tempTarget && temp > 5 && temp < 40;
  digitalWrite(PIN_HEATER, heaterOn ? HIGH : LOW);
}

// ================= STIRRING =================
void stirring() {
  // Speed = turns since last time / minutes since last time
  unsigned long now = millis();
  unsigned long count = pulses;
  float dt = (now - lastStirTime) / 1000.0;      // seconds
  rpm = (count - lastPulses) / 70.0 / dt * 60.0;
  lastPulses = count;
  lastStirTime = now;

  // PI control
  pwm = 0;
  if (rpmTarget > 0) {
    float error = rpmTarget - rpm;
    integral = constrain(integral + KI * error * dt, 0, 1023);
    pwm = constrain(KP * error + integral, 0, 1023);
  } else {
    integral = 0;
  }
  ledcWrite(PIN_MOTOR, pwm);
}

// ================= pH =================
float readPH() {
  long sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(PIN_PH);
  float v = sum / 32.0 / 1000.0;
  return 7.0 + (v - VOLTS_AT_PH7) * 3.0 / (VOLTS_AT_PH7 - VOLTS_AT_PH4);
}

// Blocks for DOSE_MS. That's fine: the motor keeps its speed and the
// heater keeps its state while the pump runs.
void squirt(int pin) {
  digitalWrite(pin, HIGH);
  delay(DOSE_MS);
  digitalWrite(pin, LOW);
  lastDose = millis();
}

void phControl() {
  ph = readPH();
  pump = 0;
  if (phTarget > 0 && rpm > MIN_RPM_TO_DOSE && millis() - lastDose > WAIT_MS) {
    if (ph > phTarget + PH_BAND)      { squirt(PIN_ACID); pump = -1; }
    else if (ph < phTarget - PH_BAND) { squirt(PIN_BASE); pump = 1; }
  }
}

// ================= SERIAL =================
// port is Serial (USB) or Serial0 (ESP32)
void readSerial(Stream &port) {
  if (!port.available()) return;
  String line = port.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char c = line[0];
  float v = line.substring(1).toFloat();
  if      (c == 't') tempTarget = (v <= 0) ? 0 : constrain(v, 25, 35);
  else if (c == 'r') rpmTarget  = (v <= 0) ? 0 : constrain(v, 500, 1500);
  else if (c == 'p') phTarget   = (v <= 0) ? 0 : constrain(v, 3, 7);
  else if (c == 'x') { tempTarget = 0; rpmTarget = 0; phTarget = 0; }
}

void printStatus(Print &out) {
  out.print("Temp:");        out.print(temp, 2);
  out.print(",TempTarget:"); out.print(tempTarget, 1);
  out.print(",Heater:");     out.print(heaterOn ? 1 : 0);
  out.print(",RPM:");        out.print(rpm, 0);
  out.print(",RPMTarget:");  out.print(rpmTarget, 0);
  out.print(",PWM:");        out.print(pwm);
  out.print(",pH:");         out.print(ph, 2);
  out.print(",pHTarget:");   out.print(phTarget, 1);
  out.print(",Pump:");       out.println(pump);
}

// ================= MAIN =================
void setup() {
  pinMode(PIN_HEATER, OUTPUT);  digitalWrite(PIN_HEATER, LOW);
  pinMode(PIN_ACID, OUTPUT);    digitalWrite(PIN_ACID, LOW);
  pinMode(PIN_BASE, OUTPUT);    digitalWrite(PIN_BASE, LOW);

  ledcAttach(PIN_MOTOR, 20000, 10);  // 20 kHz PWM, 0-1023
  ledcWrite(PIN_MOTOR, 0);
  pinMode(PIN_HALL, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL), onPulse, RISING);

  Serial.begin(115200);              // USB (laptop)
  Serial0.begin(115200);             // pins D0/D1 (ESP32)
  Serial0.setTimeout(50);            // don't stall waiting for an unfinished line
}

void loop() {
  readSerial(Serial);
  readSerial(Serial0);
  stirring();                        // every 100 ms

  if (millis() - lastSlow >= 1000) { // every 1 s
    lastSlow = millis();
    heating();
    phControl();
    printStatus(Serial);
    printStatus(Serial0);
  }
  delay(100);
}
