#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define MPU_ADDR 0x68

bool imuReady = false;

bool wakeImu() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B);     // 전원 관리 레지스터(PWR_MGMT_1)
    Wire.write(0x00);     // sleep 비트 해제
    return Wire.endTransmission() == 0;
}

void setup() {
    Serial.begin(115200);

    // I2C 시작
    Wire.begin(SDA_PIN, SCL_PIN);
}

int16_t readSensorValue() {
    // MPU6050은 상위 바이트부터 보낸다. 두 바이트를 합친 뒤 부호 있는 16비트로 해석한다.
    const uint8_t highByte = Wire.read();
    const uint8_t lowByte = Wire.read();
    return int16_t((uint16_t(highByte) << 8) | lowByte);
}

void loop() {
    if (!imuReady) {
        imuReady = wakeImu();
        if (!imuReady) Serial.println("MPU6050 wake failed");
        delay(100);
        return;
    }

    // 가속도 X축 데이터가 시작되는 0x3B 레지스터부터 읽는다
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);

    // 통신을 끊지 않고 바로 이어서 데이터를 읽기 위해 false 사용
    if (Wire.endTransmission(false) != 0) {
        imuReady = false;
        Serial.println("MPU6050 register select failed");
        delay(100);
        return;
    }

    // 가속도 6바이트 + 온도 2바이트 + 자이로 6바이트
    Wire.requestFrom(MPU_ADDR, 14);

    // 필요한 14바이트를 모두 받지 못했으면 이번 측정은 건너뛴다
    if (Wire.available() < 14) {
        imuReady = false;
        Serial.println("MPU6050 read failed");
        delay(100);
        return;
    }

    // 각 센서 값은 상위 8bit와 하위 8bit 두 바이트로 저장되어 있다 (총 2 Byte)
    int16_t ax_raw = readSensorValue();
    int16_t ay_raw = readSensorValue();
    int16_t az_raw = readSensorValue();

    // 온도 데이터는 지금 사용하지 않는다 (읽어서 넘겨야 다음 자이로 데이터를 읽을 수 있음)
    readSensorValue();

    // 자이로 데이터 (마찬가지로 2 Byte 데이터)
    int16_t gx_raw = readSensorValue();
    int16_t gy_raw = readSensorValue();
    int16_t gz_raw = readSensorValue();

    // m/s^2으로 변환
    // 기본 ±2 g, ±250 °/s 범위 기준이다. 정지 시 세 축 가속도 크기는 중력가속도에 가깝다.
    float ax = (ax_raw / 16384.0) * 9.80665;
    float ay = (ay_raw / 16384.0) * 9.80665;
    float az = (az_raw / 16384.0) * 9.80665;

    // deg/s로 변환
    float gx = gx_raw / 131.0;
    float gy = gy_raw / 131.0;
    float gz = gz_raw / 131.0;

    // Acclerometer 출력
    Serial.print("Accel [m/s^2]: ");
    Serial.print(ax, 3);
    Serial.print(", ");
    Serial.print(ay, 3);
    Serial.print(", ");
    Serial.print(az, 3);

    // Gyroscope 출력
    Serial.print(" | Gyro [deg/s]: ");
    Serial.print(gx, 2);
    Serial.print(", ");
    Serial.print(gy, 2);
    Serial.print(", ");
    Serial.println(gz, 2);

    delay(100);
}
