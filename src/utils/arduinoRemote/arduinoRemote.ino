#include <SPI.h>
#include <WiFi101.h>
#include <WiFiUdp.h>

int period = 21;  // [ms]

int btnPins[] = {1, 2, 3, 4};
int btnCount = 4;

int potPins[] = {5, 6};
int potCount = 2;

int ledPins[] = {0, 5};
int ledCount = 2;

char ssid[] = "sam_b8:27:eb:80:01:a9";  // 2f:a0:36 Yaodong
char pass[] = "ISIR@xflr6";
int status = WL_IDLE_STATUS;

WiFiUDP Udp;
IPAddress remoteIP = IPAddress(10, 0, 0, 1);
unsigned int remotePort = 45458;
char payload[6];

void setup() {
  // Set modes on digital pins
  for (int i = 0; i < btnCount; i++) {
    pinMode(btnPins[i], INPUT);
  }
  for (int i = 0; i < ledCount; i++) {
    pinMode(ledPins[i], OUTPUT);
    digitalWrite(ledPins[i], LOW);  // Turn external LEDs off
  }
  // Turn built-in LED on to indicate program is running
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  // Attempt to connect to Wifi network every 5s
  while (status != WL_CONNECTED) {
    status = WiFi.begin(ssid, pass);
    delay(5000);
  }
  // Turn on green LED to indicate connection is successful
  digitalWrite(ledPins[0], HIGH);

  Udp = WiFiUDP();
  Udp.begin(remotePort);
}

void loop() {
  // Read button states and update payload
  for (int i = 0; i < btnCount; i++) {
    payload[i] = 255 * digitalRead(btnPins[i]);
  }
  // Read potentiometer values and update payload
  for (int i = 0; i < potCount; i++) {
    // Scale raw value down to byte range
    payload[btnCount + i] = analogRead(potPins[i]) / 4;
  }

  // Send payload as UDP packet
  Udp.beginPacket(remoteIP, remotePort);
  Udp.write(payload, btnCount + potCount);
  if (Udp.endPacket() == 0) {  // Turn on red LED if there was an error
    digitalWrite(ledPins[1], HIGH);
  } else {
    digitalWrite(ledPins[1], LOW);
  }
  
  delay(period);
}
