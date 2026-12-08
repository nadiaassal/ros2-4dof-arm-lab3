#include <Servo.h>
Servo s1, s2, s3, s4;
void setup() {
  Serial.begin(115200);
  s1.attach(3); s2.attach(5); s3.attach(6); s4.attach(9);
}
void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    int a[4] = {90, 90, 90, 90}, idx = 0, start = 0;
    for (int i = 0; i <= line.length() && idx < 4; i++) {
      if (i == line.length() || line.charAt(i) == ',') {
        a[idx++] = constrain(line.substring(start, i).toInt(), 0, 180);
        start = i + 1;
      }
    }
    s1.write(a[0]); s2.write(a[1]); s3.write(a[2]); s4.write(a[3]);
  }
}
