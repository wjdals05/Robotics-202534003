// ESP32Servo가 서보에 목표 각도에 맞는 펄스를 보낸다. write()의 인자는 각도(°)다.
// 10 ms마다 목표를 1°씩 올린 뒤 다음 loop에서 0°로 돌아간다. 실제 축의 속도는 서보에 따라 다르다.

#define SERVO_PIN 14

#include <ESP32Servo.h>

Servo myServo;


void setup() {
    myServo.attach(SERVO_PIN);
    myServo.write(0);
}

void loop() {
    for (int i = 0; i <= 180; i++)
    {
        myServo.write(i);
        delay(10);

    }
}
