// Example: screen, LCD, climate, distance, light, servo and colour LEDs on one ESP32
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <Adafruit_NeoPixel.h>
#include <ESP32Servo.h>

const int TRIG = 5, ECHO = 18, POT = 34, LIGHT = 35, BUTTON = 27, LED = 2;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
LiquidCrystal_I2C lcd(0x27, 16, 2);
DHT dht(4, DHT22);
Adafruit_NeoPixel strip(8, 13, NEO_GRB + NEO_KHZ800);
Servo servo;
int page = 0;
bool lastButton = true;

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT); pinMode(BUTTON, INPUT_PULLUP); pinMode(LED, OUTPUT);
  Wire.begin(21, 22);
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("OLED not found");
  lcd.init(); lcd.backlight();
  dht.begin(); strip.begin(); servo.attach(12);
}

float distanceCm() {
  digitalWrite(TRIG, LOW); delayMicroseconds(5);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10); digitalWrite(TRIG, LOW);
  return pulseIn(ECHO, HIGH, 30000) / 58.0;
}

void loop() {
  float t = dht.readTemperature(), h = dht.readHumidity(), cm = distanceCm();
  int pot = analogRead(POT), light = analogRead(LIGHT);
  bool b = digitalRead(BUTTON);
  if (!b && lastButton) page = (page + 1) % 2;      // button switches the page
  lastButton = b;
  digitalWrite(LED, cm < 20);

  oled.clearDisplay(); oled.setTextColor(SSD1306_WHITE);
  if (page == 0) {
    oled.setTextSize(2); oled.setCursor(0, 0); oled.print(t, 1); oled.print(" C");
    oled.setTextSize(1); oled.setCursor(0, 22); oled.printf("Humidity  %3.0f %%", h);
    oled.setCursor(0, 34); oled.printf("Distance  %3.0f cm", cm);
    oled.drawRect(0, 50, 128, 12, SSD1306_WHITE); oled.fillRect(2, 52, map(pot, 0, 4095, 0, 124), 8, SSD1306_WHITE);
  } else {
    oled.setTextSize(1); oled.setCursor(0, 0); oled.println("Radar");
    oled.drawCircle(64, 63, 50, SSD1306_WHITE); oled.drawCircle(64, 63, 25, SSD1306_WHITE);
    oled.fillCircle(64, 63 - constrain((int)(cm / 4), 0, 60), 3, SSD1306_WHITE);
  }
  oled.display();

  lcd.setCursor(0, 0); lcd.print("Light "); lcd.print(light); lcd.print("    ");
  lcd.setCursor(0, 1); lcd.print("Servo "); lcd.print(map(pot, 0, 4095, 0, 180)); lcd.print(" deg  ");
  servo.write(map(pot, 0, 4095, 0, 180));
  for (int i = 0; i < 8; i++) strip.setPixelColor(i, strip.ColorHSV(i * 8192 + millis() * 20));
  strip.show();
  Serial.printf("%.1f C  %.0f %%  %.0f cm  pot %d  light %d\n", t, h, cm, pot, light);
  delay(100);
}
