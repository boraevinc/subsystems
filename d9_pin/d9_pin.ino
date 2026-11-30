/*
  D9 PIN TEST
  Turns D9 fully ON for 5 seconds, then OFF for 5 seconds, forever.
  The Serial Monitor (115200 baud) says which state it's in, so you can
  measure with a multimeter while it holds each state.

  While ON:  D9 to GND should read 3.3 V
  While OFF: D9 to GND should read 0 V
*/

const int PIN = D9;
const unsigned long HOLD_MS = 5000;   // time in each state

void setup() {
  pinMode(PIN, OUTPUT);
  digitalWrite(PIN, LOW);
  Serial.begin(115200);
  delay(1500);
  Serial.println("# D9 test: 5 s ON, 5 s OFF");
}

void loop() {
  digitalWrite(PIN, HIGH);
  Serial.println("D9 ON  (expect 3.3 V)");
  delay(HOLD_MS);

  digitalWrite(PIN, LOW);
  Serial.println("D9 OFF (expect 0 V)");
  delay(HOLD_MS);
}
