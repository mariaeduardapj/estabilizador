#include <ESP32Servo.h>

Servo s;

void setup() {
  Serial.begin(115200);
  s.attach(26);   // ou 26
  delay(1000);

  Serial.println("Varrendo de 0 a 180 graus...");
  for (int ang = 0; ang <= 180; ang += 5) {
    s.write(ang);
    Serial.print("Angulo: "); Serial.println(ang);
    delay(800);
  }

  Serial.println("Varrendo de 180 a 0 graus...");
  for (int ang = 180; ang >= 0; ang -= 5) {
    s.write(ang);
    Serial.print("Angulo: "); Serial.println(ang);
    delay(800);
  }

  s.write(90);
  Serial.println("Fim. Servo em 90.");
}

void loop() {}