
/////// Test network connection only
#include <Arduino.h>
#include <Ethernet2.h>  // Thư viện cho W5500
#include <SPI.h>
#include "agv_arduino_define.h"

EthernetClient serverClient; // Kết nối tới server
bool serverConnected = false;
unsigned long lastServerCheck = 0;
const unsigned long serverCheckInterval = 2000; // Kiểm tra mỗi 2 giây

// 🧠 Kiểm tra trạng thái cáp W5500
bool checkLinkStatus() {
  digitalWrite(10, LOW);
  SPI.transfer(0x00);
  SPI.transfer(0x2E);
  SPI.transfer(0x00);
  uint8_t phy = SPI.transfer(0);
  digitalWrite(10, HIGH);
  return (phy & 0x01);
}

// 🧠 Kiểm tra hoặc duy trì kết nối với server
bool checkServerConnection() {
  if (serverClient.connected()) {
    serverClient.println("PING");
    return true;
  } else {
    Serial.println("🔌 Server disconnected — trying to reconnect...");
    serverClient.stop();
    if (serverClient.connect(IPAddress(SERVER_IP), SERVER_PORT)) {
      Serial.println("✅ Reconnected to server");
      return true;
    } else {
      Serial.println("⚠️ Failed to reconnect to server");
      return false;
    }
  }
}

void setup() {
  Serial.begin(BAUDRATE);
  while (!Serial) {}

  byte mac[] = MAC_ADDRESS;
  IPAddress arduinoIp(ARDUINO_IP);
  Ethernet.init(10);

  Serial.println("Initializing Ethernet...");
  Ethernet.begin(mac, arduinoIp);
  delay(1000);

  if (Ethernet.localIP() == IPAddress(0,0,0,0)) {
    Serial.println("Ethernet init failed");
    if (!checkLinkStatus())
      Serial.println("Cable disconnected or hardware error");
  } else {
    Serial.print("Arduino IP: ");
    Serial.println(Ethernet.localIP());
  }

  // Kết nối tới server lần đầu
  Serial.println("Connecting to monitoring server...");
  serverConnected = checkServerConnection();
}

void loop() {
  // Kiểm tra kết nối server định kỳ
  if (millis() - lastServerCheck >= serverCheckInterval) {
    lastServerCheck = millis();
    serverConnected = checkServerConnection();
    if (serverConnected) {
      Serial.println("🌐 Server connection OK");
    }
  }

  // Nếu server có phản hồi dữ liệu
  if (serverClient.available()) {
    Serial.print("📥 Server response: ");
    while (serverClient.available()) {
      Serial.write(serverClient.read());
    }
    Serial.println();
  }

  delay(100);
}


// /////// test server + SEER connection
// #include <Arduino.h>
// #include <Ethernet2.h> // Thư viện cho W5500
// #include <SPI.h>
// #include "agv_arduino_define.h"

// EthernetClient robotClient;  // Kết nối tới robot SEER
// EthernetClient serverClient; // Kết nối tới máy tính server

// bool serverConnected = false;
// unsigned long lastServerCheck = 0;
// const unsigned long serverCheckInterval = 2000; // Kiểm tra mỗi 3 giây

// int prevStart = -1;
// int prevStop = -1;
// int prevEmg = -1;
// int prevAuto = -1;

// // 🧠 Kiểm tra trạng thái cáp W5500
// bool checkLinkStatus() {
//   digitalWrite(10, LOW);
//   SPI.transfer(0x00);
//   SPI.transfer(0x2E);
//   SPI.transfer(0x00);
//   uint8_t phy = SPI.transfer(0);
//   digitalWrite(10, HIGH);
//   return (phy & 0x01);
// }

// // 🧠 Kiểm tra kết nối tới robot
// bool testSeerConnection() {
//   IPAddress robotIp(192, 168, 0, 100);
//   const int robotPort = 19206;
//   Serial.println("Testing connection to robot SEER...");
//   robotClient.stop();
//   if (robotClient.connect(robotIp, robotPort)) {
//     Serial.println("Connection test successful!");
//     robotClient.stop();
//     return true;
//   } else {
//     Serial.println("Connection test failed");
//     return false;
//   }
// }

// // 🧠 Kiểm tra hoặc duy trì kết nối với server
// bool checkServerConnection() {
//   if (serverClient.connected()) {
//     // Gửi heartbeat PING
//     serverClient.println("PING");
//     return true;
//   } else {
//     Serial.println("🔌 Server disconnected — trying to reconnect...");
//     serverClient.stop();
//     if (serverClient.connect(IPAddress(SERVER_IP), SERVER_PORT)) {
//       Serial.println("✅ Reconnected to server");
//       return true;
//     } else {
//       Serial.println("⚠️ Failed to reconnect to server");
//       return false;
//     }
//   }
// }

// // 🧠 Hàm gửi JSON tới robot SEER
// void sendSeerJsonCommand(const String &jsonStr, uint16_t msg_type, uint16_t req_id) {
//   IPAddress robotIp(192, 168, 0, 100);
//   const int robotPort = 19206;

//   uint32_t json_len = jsonStr.length();
//   uint8_t header[16];
//   header[0] = 0x5A;
//   header[1] = 0x01;
//   header[2] = (req_id >> 8) & 0xFF;
//   header[3] = req_id & 0xFF;
//   header[4] = (json_len >> 24) & 0xFF;
//   header[5] = (json_len >> 16) & 0xFF;
//   header[6] = (json_len >> 8) & 0xFF;
//   header[7] = json_len & 0xFF;
//   header[8] = (msg_type >> 8) & 0xFF;
//   header[9] = msg_type & 0xFF;
//   for (int i = 10; i < 16; i++) header[i] = 0x00;

//   robotClient.stop();
//   if (robotClient.connect(robotIp, robotPort)) {
//     robotClient.write(header, sizeof(header));
//     if (json_len > 0) robotClient.print(jsonStr);

//     Serial.print("📤 Sent JSON command: ");
//     Serial.println(jsonStr);
//     Serial.print("msg_type=0x");
//     Serial.print(msg_type, HEX);
//     Serial.print(" req_id=");
//     Serial.println(req_id);

//     unsigned long startTime = millis();
//     while (robotClient.available() == 0 && millis() - startTime < 3000);

//     if (robotClient.available()) {
//       Serial.print("📥 Response: ");
//       while (robotClient.available()) {
//         Serial.write(robotClient.read());
//       }
//       Serial.println();
//     } else {
//       Serial.println("⚠️ No response from robot SEER");
//     }
//   } else {
//     Serial.println("❌ Failed to connect to robot SEER");
//   }
//   robotClient.stop();
// }

// // 🧩 Gửi lệnh Cancel Mission (msg_type = 3003)
// void sendCancelMissionCommand() {
//   Serial.println("🛑 Sending CANCEL MISSION (msg_type=3003)...");
//   String emptyPayload = "";
//   sendSeerJsonCommand(emptyPayload, 3003, 1);
// }

// // 🧩 Lệnh nâng bàn nâng (JackLoad)
// void sendLiftUpCommand() {
//   sendCancelMissionCommand();  // ← Gửi huỷ mission trước
//   Serial.println("🆙 Sending LIFT UP command (JackLoad)");
//   String jsonPayload = "{\"id\":\"SELF_POSITION\",\"source_id\":\"SELF_POSITION\",\"task_id\":\"12345678abcdefgh\",\"operation\":\"JackLoad\"}";
//   sendSeerJsonCommand(jsonPayload, 3051, 200);
// }

// // 🧩 Lệnh hạ bàn nâng (JackUnload)
// void sendLiftDownCommand() {
//   sendCancelMissionCommand();  // ← Gửi huỷ mission trước
//   Serial.println("⬇️ Sending LIFT DOWN command (JackUnload)");
//   String jsonPayload = "{\"id\":\"SELF_POSITION\",\"source_id\":\"SELF_POSITION\",\"task_id\":\"12345678abcdefgh\",\"operation\":\"JackUnload\"}";
//   sendSeerJsonCommand(jsonPayload, 3051, 200);
// }

// // 🧠 Lệnh PAUSE / RESUME
// void sendSeerCommand(uint16_t msg_type, uint16_t req_id) {
//   IPAddress robotIp(192, 168, 0, 100);
//   const int robotPort = 19206;
//   uint32_t json_len = 2;  // "{}"

//   uint8_t header[16];
//   header[0] = 0x5A;
//   header[1] = 0x01;
//   header[2] = (req_id >> 8) & 0xFF;
//   header[3] = req_id & 0xFF;
//   header[4] = (json_len >> 24) & 0xFF;
//   header[5] = (json_len >> 16) & 0xFF;
//   header[6] = (json_len >> 8) & 0xFF;
//   header[7] = json_len & 0xFF;
//   header[8] = (msg_type >> 8) & 0xFF;
//   header[9] = msg_type & 0xFF;
//   for (int i = 10; i < 16; i++) header[i] = 0x00;

//   uint8_t payload[] = "{}";

//   robotClient.stop();
//   if (robotClient.connect(robotIp, robotPort)) {
//     robotClient.write(header, sizeof(header));
//     robotClient.write(payload, sizeof(payload));
//     Serial.print("✅ Sent msg_type=0x");
//     Serial.print(msg_type, HEX);
//     Serial.print(" req_id=");
//     Serial.println(req_id);
//   } else {
//     Serial.println("❌ Failed to connect to robot SEER");
//   }
//   robotClient.stop();
// }

// void setup() {
//   Serial.begin(BAUDRATE);
//   while (!Serial) {}

//   byte mac[] = MAC_ADDRESS;
//   IPAddress arduinoIp(ARDUINO_IP);
//   Ethernet.init(10);

//   Serial.println("Initializing Ethernet...");
//   Ethernet.begin(mac, arduinoIp);
//   delay(1000);

//   if (Ethernet.localIP() == IPAddress(0, 0, 0, 0)) {
//     Serial.println("Ethernet init failed");
//     if (!checkLinkStatus())
//       Serial.println("Cable disconnected or hardware error");
//   } else {
//     Serial.print("Arduino IP: ");
//     Serial.println(Ethernet.localIP());
//   }

//   pinMode(START_1_PIN, INPUT_PULLUP);
//   pinMode(STOP_1_PIN, INPUT_PULLUP);
//   pinMode(EMG_MATEHAN_PIN, INPUT_PULLUP);
//   pinMode(AUTO_MAN_SW, INPUT_PULLUP);

//   testSeerConnection();

//   // 🧠 Kết nối tới server
//   Serial.println("Connecting to monitoring server...");
//   if (serverClient.connect(IPAddress(SERVER_IP), SERVER_PORT)) {
//     Serial.println("✅ Connected to server");
//     serverConnected = true;
//   } else {
//     Serial.println("⚠️ Failed to connect to server at startup");
//     serverConnected = false;
//   }

//   prevEmg = digitalRead(EMG_MATEHAN_PIN);
//   prevAuto = digitalRead(AUTO_MAN_SW);
// }

// void loop() {
//   int startState = digitalRead(START_1_PIN);
//   int stopState = digitalRead(STOP_1_PIN);
//   int emgState = digitalRead(EMG_MATEHAN_PIN);
//   int autoState = digitalRead(AUTO_MAN_SW);

//   // 🔄 Kiểm tra kết nối đến server mỗi vài giây
//   if (millis() - lastServerCheck >= serverCheckInterval) {
//     lastServerCheck = millis();
//     bool prevServerConnected = serverConnected;
//     serverConnected = checkServerConnection();

//     // Nếu trước đó đang connected mà giờ mất kết nối → gửi lệnh PAUSE
//     if (prevServerConnected && !serverConnected) {
//       Serial.println("🚨 Lost connection to server → sending PAUSE to SEER");
//       sendSeerCommand(3001, 99); // PAUSE robot khi mất server
//     }
//   }

//   // START
//   if (prevStart == HIGH && startState == LOW) {
//     if (autoState == LOW) { // AUTO
//       if (emgState == HIGH) {
//         if (serverConnected) {
//           Serial.println("▶️ AUTO mode → sending RESUME command");
//           sendSeerCommand(3002, 2); // resume
//         } else {
//           Serial.println("⚠️ Server disconnected → cannot send RESUME");
//         }
//       }
//     } else { // MANUAL
//       Serial.println("🆙 MANUAL mode → lifting table");
//       sendLiftUpCommand();
//     }
//   }

//   // STOP
//   if (prevStop == HIGH && stopState == LOW) {
//     if (autoState == LOW) { // AUTO
//       if (serverConnected) {
//         Serial.println("⏸ AUTO mode → sending PAUSE command");
//         sendSeerCommand(3001, 3); // pause
//       } else {
//         Serial.println("⚠️ Server disconnected → cannot send PAUSE");
//       }
//     } else { // MANUAL
//       Serial.println("⬇️ MANUAL mode → lowering table");
//       sendLiftDownCommand();
//     }
//   }

//   // 🟥 EMG
//   if (autoState == LOW && emgState == LOW) {
//     Serial.println("🚨 EMERGENCY TRIGGERED → sending EMERGENCY PAUSE command");
//     sendSeerCommand(3001, 99);
//   }

//   // ⚙️ Khi chuyển từ AUTO → MANUAL → gửi lệnh PAUSE
//   if (prevAuto == LOW && autoState == HIGH) {
//     Serial.println("🔄 Switched from AUTO → MANUAL → sending PAUSE command");
//     sendSeerCommand(3001, 3);
//   }

//   prevStart = startState;
//   prevStop = stopState;
//   prevEmg = emgState;
//   prevAuto = autoState;

//   delay(20);
// }