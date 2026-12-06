#include <Servo.h>

Servo s1, s2;

// عدّلي أرقام البنات حسب التوصيل الفعلي عندك
const int PIN_S1 = 3;
const int PIN_S2 = 5;

String inputBuffer = "";

void setup() {
  Serial.begin(115200);

  s1.attach(PIN_S1);
  s2.attach(PIN_S2);

  s1.write(90);
  s2.write(90);
}

void parseAndMove(const String& line) {
  int a1 = -1, a2 = -1;

  int p1 = line.indexOf("J1:");
  int p2 = line.indexOf("J2:");

  if (p1 != -1) {
    int commaAfter1 = line.indexOf(',', p1);
    a1 = (commaAfter1 != -1)
      ? line.substring(p1 + 3, commaAfter1).toInt()
      : line.substring(p1 + 3).toInt();
  }

  if (p2 != -1) {
    int commaAfter2 = line.indexOf(',', p2);
    a2 = (commaAfter2 != -1)
      ? line.substring(p2 + 3, commaAfter2).toInt()
      : line.substring(p2 + 3).toInt();
  }

  if (a1 >= 0 && a1 <= 180) s1.write(a1);
  if (a2 >= 0 && a2 <= 180) s2.write(a2);
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      inputBuffer.trim();
      if (inputBuffer.length() > 0) {
        parseAndMove(inputBuffer);
      }
      inputBuffer = "";
    } else {
      inputBuffer += c;
    }
  }
}