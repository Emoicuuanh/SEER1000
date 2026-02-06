#include <Arduino.h>
#include <SPI.h>
#include <Ethernet2.h>  // Ethernet2 library for W5500

// ==== W5500 SPI Pins ====
#define W5500_CS_PIN   10
#define W5500_RST_PIN   5
#define W5500_INT_PIN  41
#define W5500_CLK_PIN  12
#define W5500_MOSI_PIN 11
#define W5500_MISO_PIN 13

// ==== Static IP Config ====
byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress ip(192, 168, 0, 80);
IPAddress subnet(255, 255, 255, 0);
IPAddress gateway(0, 0, 0, 0);

EthernetServer server(3080);
bool eth_ok = false;

void ETHSetup() {
  pinMode(W5500_RST_PIN, OUTPUT);
  digitalWrite(W5500_RST_PIN, LOW);   // Reset W5500
  delay(100);
  digitalWrite(W5500_RST_PIN, HIGH);  // Release reset
  delay(100);

  // Initialize SPI
  SPI.begin(W5500_CLK_PIN, W5500_MISO_PIN, W5500_MOSI_PIN);

  // Initialize Ethernet with static IP
  Ethernet.init(W5500_CS_PIN);
  Ethernet.begin(mac, ip, gateway, subnet); // thiết lập IP tĩnh

  Serial.print("Ethernet IP: ");
  Serial.println(Ethernet.localIP());

  // Start TCP server
  server.begin();
  Serial.println("TCP Server listening on port 3080...");
  eth_ok = true;
}


void setup() {
  Serial.begin(9600);
  delay(500);
  Serial.println("=== ESP32-S3 W5500 TCP Server ===");
  ETHSetup();
}

void loop() {
  if (!eth_ok) return;

  EthernetClient client = server.available();
  if (client) {
    Serial.println("Client connected");
    while (client.connected()) {
      if (client.available()) {
        String data = client.readStringUntil('\n');
        Serial.print("Recv: ");
        Serial.println(data);
        client.println("ESP32 echo: " + data);
      }
    }
    Serial.println("Client disconnected");
    client.stop();
  }
}
