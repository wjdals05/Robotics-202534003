// 가변저항 가운데 단자의 전압을 Uno의 A2에서 읽는다. 10비트 ADC의 최솟값은 0, 최댓값은 1023이다.

const int potPin = A2;
const int ledPin = 9;

void setup()
{
  Serial.begin(115200);
  pinMode(ledPin, OUTPUT);

}

void loop()
{
  int value = analogRead(potPin);
  // D9의 PWM은 8비트다. 예를 들어 ADC 값 512를 정수로 변환하면 127이 된다.
  // LED에는 HIGH와 LOW가 반복되고, 켜진 시간의 비율인 듀티비가 밝기를 바꾼다.
  int ledValue = map(value, 0, 1023, 0, 255);
  analogWrite(ledPin, ledValue);
  Serial.println(ledValue);
  delay(50);
}
