// 가변저항 가운데 단자의 전압을 Uno의 A2에서 읽는다. 10비트 ADC의 최솟값은 0, 최댓값은 1023이다.

const int potPin = A2;

void setup()
{
  Serial.begin(115200);

}

void loop()
{
  int value = analogRead(potPin);
  // 115200 baud로 관찰한다. 50 ms마다 한 번씩 읽으면 1초에 약 20개 값이 찍힌다.
  Serial.println(value);

  delay(50);
}
