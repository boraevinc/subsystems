/*
  HEATING - bang-bang
  A0 <- thermistor divider
  D9 -> heater MOSFET gate

  Type a temperature in the Serial Monitor (115200 baud, "Newline"),
  e.g. 30. Type 0 to turn the heater off.
  Heater ON when below the target, OFF when at or above it.
*/

const int PIN_THERM  = A0;
const int PIN_HEATER = D9;

float target = 0;   // 0 = off until you type a temperature

float readTemp() {
  long sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(PIN_THERM);
  float mv = sum / 32.0;
  float r = 10000.0 * mv / (3300.0 - mv);                     // divider -> ohms
  float kelvin = 1.0 / (1.0 / 298.15 + log(r / 10000.0) / 4220.0);
  return kelvin - 273.15 - 1.3;                              // -1.3 calibration
}

void setup() {
  pinMode(PIN_HEATER, OUTPUT);
  digitalWrite(PIN_HEATER, LOW);
  Serial.begin(115200);
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) target = line.toFloat();
  }

  float temp = readTemp();
  bool on = temp < target;
  digitalWrite(PIN_HEATER, on ? HIGH : LOW);

  Serial.print("Temp:");     Serial.print(temp, 2);
  Serial.print(",Target:");  Serial.print(target, 1);
  Serial.print(",Heater:");  Serial.println(on ? 1 : 0);
  delay(1000);
}
