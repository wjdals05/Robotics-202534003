// Uno D7에 직렬 저항과 LED를 연결한다. setup()은 전원을 켜거나 리셋할 때 한 번 실행된다.
const int ledPin = 7;

void setup()
{
  pinMode(ledPin, OUTPUT);
}

void loop()
{
  // HIGH 1초와 LOW 1초가 한 주기다. 2초에 한 번 깜박이므로 주파수는 0.5 Hz다.
  digitalWrite(ledPin, HIGH);
  delay(1000);
  digitalWrite(ledPin, LOW);
  delay(1000);
}
