// 버튼을 누르면 HIGH가 되는 외부 풀다운 회로다. 저항을 빼면 열린 입력 전압이 흔들릴 수 있다.
// 처음에는 HIGH도 LOW도 아닌 -1을 저장해 첫 측정값도 시리얼 모니터에 표시한다.

const int buttonPin = 7;
const int ledPin = 2;
int lastButtonState = -1;

void setup()
{
  pinMode(buttonPin, INPUT);
  pinMode(ledPin, OUTPUT);
  Serial.begin(115200);
}

void loop()
{
  int buttonState = digitalRead(buttonPin);

  // 상태가 달라진 순간에만 출력한다. 20 ms 간격으로 읽어 접점이 튀는 영향을 줄인다.
  if (buttonState != lastButtonState)
  {
    Serial.println(buttonState == HIGH ? "Pressed" : "Not Pressed");
    // 입력 D7의 논리값을 출력 D2에 그대로 전달하므로 누르고 있는 동안만 LED가 켜진다.
    digitalWrite(ledPin, buttonState);
    lastButtonState = buttonState;
  }

  delay(20);
}
