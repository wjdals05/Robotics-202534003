// ESP32의 LEDC로 2 kHz 신호를 만든다. 주기는 0.5 ms로 고정하고 HIGH인 비율만 바꾼다.
// 8비트에서 32, 64, 128은 약 12.5%, 25%, 50%다. 실제 음량은 버저 종류에 따라 다르다.

#define BUZZER_PIN 5

#define BUZZER_FREQ 2000   // 2000 Hz
#define RESOLUTION  8      // 8-bit: duty 0~255


void setup() {
    ledcAttach(BUZZER_PIN, BUZZER_FREQ, RESOLUTION);
}

void loop() {
    // 작은 소리
    ledcWrite(BUZZER_PIN, 32);
    delay(1000);

    // 중간 소리
    ledcWrite(BUZZER_PIN, 64);
    delay(1000);

    // 큰 소리
    ledcWrite(BUZZER_PIN, 128);
    delay(1000);

    // 끄기
    ledcWrite(BUZZER_PIN, 0);
    delay(1000);
}
