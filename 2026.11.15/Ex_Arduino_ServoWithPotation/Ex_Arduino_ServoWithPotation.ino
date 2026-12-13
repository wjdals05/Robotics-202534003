// ESP32의 GPIO39에서 가변저항 전압을 읽는다. 전압 범위는 보드의 ADC 입력 사양에 맞춘다.

#define SERVO_PIN 14
#define POT_PIN 39

#include <ESP32Servo.h>



Servo myServo;


void setup() {
    analogReadResolution(12);
    myServo.attach(SERVO_PIN);
    myServo.write(0);
}

void loop() {
    int value = analogRead(POT_PIN);
    // 12비트 ADC는 0~4095를 출력한다. 중간값 2048을 각도로 바꾸면 약 90°다.
    int angle = map(value, 0, 4095, 0, 180);
    myServo.write(angle);
    delay(10);
}
