// The sketch behind sketch.hex, for own_sketch_check.py. After changing it, compile it again:
//   arduino-cli compile -b arduino:avr:uno --output-dir <somewhere> <folder>, then copy the .hex here
#include <Servo.h>

const int COILS[] = {10, 11, 12, 13}, OUTPUTS[] = {2, 3, 5, 6, 7, 10, 11, 12, 13};
Servo servo;
unsigned long nextStep = 0, nextSonar = 0, nextLine = 0, nextCoil = 0;
int stepsLeft = 625, coil = 0;
long distance = 0;
String heard;

void setup() {
  Serial.begin(115200);
  Serial.println("Sketch started");
  for (int pin : OUTPUTS) pinMode(pin, OUTPUT);
  pinMode(4, INPUT_PULLUP);
  digitalWrite(3, HIGH);
  servo.attach(9);
  servo.writeMicroseconds(2000);
}

void loop() {
  unsigned long now = micros();
  if (stepsLeft > 0 && now >= nextStep) {
    nextStep = now + 2000;
    stepsLeft--;
    digitalWrite(2, HIGH);
    digitalWrite(2, LOW);
  }
  if (coil < 128 && now >= nextCoil) {  // backwards, in half steps
    nextCoil = now + 5000;
    coil++;
    static const byte ORDER[] = {1, 3, 2, 6, 4, 12, 8, 9};
    byte on = ORDER[(128 - coil) % 8];
    for (int i = 0; i < 4; i++) digitalWrite(COILS[i], on >> i & 1);
  }
  if (now >= nextSonar) {
    nextSonar = now + 100000;
    digitalWrite(7, HIGH);
    delayMicroseconds(10);
    digitalWrite(7, LOW);
    distance = pulseIn(8, HIGH, 1500) * 10 / 58;  // it gives up after 25 cm, to keep the steps even
    analogWrite(5, distance ? 0 : 153);
  }
  if (now >= nextLine) {
    nextLine = now + 1000000;
    Serial.print("ir ");
    Serial.print(analogRead(A0) * 5.0 / 1023);
    Serial.print(" line ");
    Serial.print(analogRead(A1) * 5.0 / 1023);
    Serial.print(" bumper ");
    Serial.println(digitalRead(4) ? "free" : "pressed");
  }
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n') { heard += c; continue; }
    if (heard == "ping") Serial.println("pong");
    if (heard == "flood") for (int i = 0; i < 100; i++) Serial.println("line");
    heard = "";
  }
}
