// 각도 명령을 1°씩 나눠 보낸다. 편도 명령 시간은 180 × 30 ms = 5.4초다.

#include <ESP32Servo.h>

const int SERVO_PIN = 14;
const int STEP_DELAY_MS = 30;
Servo myServo;

void setup() {
    myServo.attach(SERVO_PIN);
    myServo.write(0);
}

void loop() {
    for (int angle = 1; angle <= 180; angle++) {
        myServo.write(angle);
        delay(STEP_DELAY_MS);
    }
    // 180°를 이미 보냈으므로 179°부터 감소시켜 양 끝에서 같은 명령을 반복하지 않는다.
    for (int angle = 179; angle >= 0; angle--) {
        myServo.write(angle);
        delay(STEP_DELAY_MS);
    }
}
