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
    p 5      pH target                   (4 to 7,      p 0 = pumps off)
    v 125    liquid in the vessel now, mL (type after emptying / refilling)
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

// Temperature calibration: two points, like pH. Put the thermistor and a
// thermometer in cool water, wait, write down "TempRaw" and the thermometer.
// Repeat in warm water. Until measured, raw = true (no correction).
const float RAW_LOW  = 21.1, TRUE_LOW  = 20.6;   // cool water: TempRaw, thermometer
const float RAW_HIGH = 31.25, TRUE_HIGH = 31.2;   // warm water: TempRaw, thermometer

const float VOLTS_AT_PH7 = 1.846;   // pH calibration: read "pHVolts" from THIS sketch's
const float VOLTS_AT_PH4 = 1.641;   // status line (not ph_simple - it scales volts differently)
const float PH_BAND = 0.2;         // pH: close enough, don't dose
const long  WAIT_MS = 10000;       // time to mix after a squirt

// Squirt size grows with how far off the pH is (bigger error = longer squirt).
// e.g. 0.5 pH off -> 1000 ms. Always between MIN and MAX.
const int   DOSE_MS_PER_PH = 2000;
const int   DOSE_MIN_MS    = 500;
const int   DOSE_MAX_MS    = 3000;

// Overflow guard. Volume is not measured - it is counted from pump run time.
const float FLOW_ML_PER_S = 1.0;   // measured with acid_flow.ino
const float START_ML      = 125;   // liquid in the vessel at power-on
const float MAX_ML        = 240;   // vessel is 250 mL, keep 10 mL spare

// ---------- Targets (0 = off) ----------
float tempTarget = 0;
float rpmTarget  = 0;
float phTarget   = 0;

// ---------- Readings (kept for printing) ----------
float temp = 0, tempRaw = 0, rpm = 0, ph = 0, phVolts = 0;
int   pwm = 0;
bool  heaterOn = false;
int   pump = 0;                    // -1 acid, 1 alkali, 0 none (this second)
float volume = START_ML;           // mL in the vessel (estimated)
bool  full = false;                // true = dosing stopped, vessel near full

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
// Uncorrected reading from the thermistor formula.
float readTempRaw() {
  long sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(PIN_THERM);
  float mv = sum / 32.0;
  float r = 10000.0 * mv / (3300.0 - mv);                     // divider -> ohms
  float kelvin = 1.0 / (1.0 / 298.15 + log(r / 10000.0) / 4220.0);
  return kelvin - 273.15;
}

// Straight line through the two calibration points.
float readTemp() {
  tempRaw = readTempRaw();
  return TRUE_LOW + (tempRaw - RAW_LOW) * (TRUE_HIGH - TRUE_LOW) / (RAW_HIGH - RAW_LOW);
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
  phVolts = sum / 32.0 / 1000.0;
  return 7.0 + (phVolts - VOLTS_AT_PH7) * 3.0 / (VOLTS_AT_PH7 - VOLTS_AT_PH4);
}

// mL one squirt adds. The two 0.3 s ramps count as roughly 0.3 s at full flow.
float squirtML(int ms) { return FLOW_ML_PER_S * (ms + 300) / 1000.0; }

// Same as ph_simple: ramp up over 0.3 s, run, ramp down (soft start).
// Blocks for ~ms + 0.6 s. That's fine: the motor keeps its speed and
// the heater keeps its state while the pump runs.
void squirt(int pin, int ms) {
  for (int i = 1; i <= 10; i++) { ledcWrite(pin, 255 * i / 10); delay(30); }
  delay(ms);
  for (int i = 9; i >= 0; i--)  { ledcWrite(pin, 255 * i / 10); delay(30); }
  volume += squirtML(ms);
  lastDose = millis();
}

void phControl() {
  ph = readPH();
  pump = 0;
  if (phTarget == 0 || millis() - lastDose <= WAIT_MS) return;

  float error = ph - phTarget;                 // + = too alkaline, - = too acidic
  if (abs(error) <= PH_BAND) return;           // close enough

  int ms = constrain(abs(error) * DOSE_MS_PER_PH, DOSE_MIN_MS, DOSE_MAX_MS);
  if (volume + squirtML(ms) > MAX_ML) {        // overflow guard
    if (!full) Serial.println("# VESSEL FULL - pumps stopped. Empty some, then send v <mL>");
    full = true;
    return;
  }

  if (error > 0) { Serial.println("# acid pump activates");   squirt(PIN_ACID, ms); pump = -1; }
  else           { Serial.println("# alkali pump activates"); squirt(PIN_BASE, ms); pump = 1; }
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
  else if (c == 'p') { phTarget = (v <= 0) ? 0 : constrain(v, 4, 7); lastDose = millis() - WAIT_MS - 1; }  // new target: first squirt right away
  else if (c == 'v') { volume = constrain(v, 0, MAX_ML); full = false; }
  else if (c == 'x') { tempTarget = 0; rpmTarget = 0; phTarget = 0; }
  else { port.println("# commands: t <C> | r <RPM> | p <pH> | v <mL> | x"); return; }
  Serial.print("# got: "); Serial.println(line);   // confirms the command arrived (from USB or ESP32)
}

void printStatus(Print &out) {
  out.print("Temp:");        out.print(temp, 2);
  out.print(",TempRaw:");    out.print(tempRaw, 2);
  out.print(",TempTarget:"); out.print(tempTarget, 1);
  out.print(",Heater:");     out.print(heaterOn ? 1 : 0);
  out.print(",RPM:");        out.print(rpm, 0);
  out.print(",RPMTarget:");  out.print(rpmTarget, 0);
  out.print(",PWM:");        out.print(pwm);
  out.print(",pH:");         out.print(ph, 2);
  out.print(",pHTarget:");   out.print(phTarget, 1);
  out.print(",pHVolts:");    out.print(phVolts, 3);
  out.print(",Pump:");       out.print(pump);
  out.print(",Volume:");     out.println(volume, 1);
}

// ================= MAIN =================
void setup() {
  pinMode(PIN_HEATER, OUTPUT);  digitalWrite(PIN_HEATER, LOW);
  pinMode(PIN_ACID, OUTPUT);    digitalWrite(PIN_ACID, LOW);
  pinMode(PIN_BASE, OUTPUT);    digitalWrite(PIN_BASE, LOW);
  ledcAttach(PIN_ACID, 1000, 8);     // pumps: 1 kHz PWM, 0-255 (same as ph_simple)
  ledcAttach(PIN_BASE, 1000, 8);
  ledcWrite(PIN_ACID, 0);
  ledcWrite(PIN_BASE, 0);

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
