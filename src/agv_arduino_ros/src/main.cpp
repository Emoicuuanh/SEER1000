//// CODE DONE 
#include <Arduino.h>
#include <SPI.h>
#include <Ethernet2.h>
#include "agv_arduino_define.h"

// ===== W5500 SPI Pins =====
#define W5500_CS_PIN   10
#define W5500_RST_PIN   5
#define W5500_INT_PIN  41
#define W5500_CLK_PIN  12
#define W5500_MOSI_PIN 11
#define W5500_MISO_PIN 13

// ===== Ethernet =====
byte mac[] = MAC_ADDRESS;
IPAddress arduinoIp(ARDUINO_IP);
IPAddress subnet(255,255,255,0);
IPAddress gateway(0,0,0,0);

EthernetClient serverClient;    // Client tới SEER
EthernetServer tcpServer(3080); // Server cho Python check
bool eth_ok = false;

// ===== TCP client timing =====
unsigned long lastConnectAttempt = 0;
const unsigned long reconnectInterval = 2000;
unsigned long lastSendTime = 0;
const unsigned long sendInterval = 500;
unsigned long lastPythonPrintTime = 0;

// ===== Heartbeat/Keepalive timing =====
unsigned long lastPythonHeartbeat = 0;
const unsigned long HEARTBEAT_TIMEOUT = 15000;  // 15 giây không nhận data = mất kết nối


// ===== Button / switch state =====
int prevStart1 = -1, prevStop1 = -1;
int prevStart2 = -1, prevStop2 = -1;
int prevEmg = -1, prevAuto = -1;
unsigned long startHoldTime = 0, stopHoldTime = 0;
bool startHolding = false, stopHolding = false;
const unsigned long HOLD_DURATION = 4000;

// ===== Ethernet / W5500 helper =====
bool checkLinkStatus() {
    digitalWrite(W5500_CS_PIN, LOW);
    SPI.transfer(0x00);
    SPI.transfer(0x2E);
    SPI.transfer(0x00);
    uint8_t phy = SPI.transfer(0);
    digitalWrite(W5500_CS_PIN, HIGH);
    return (phy & 0x01);
}

// ===== SEER connection test =====
bool testSeerConnection() {
    IPAddress robotIp(192,168,0,100);
    const int robotPort = 19206;
    serverClient.stop();
    if(serverClient.connect(robotIp, robotPort)){
        Serial.println("✅ SEER connected!");
        serverClient.stop();
        return true;
    }
    Serial.println("⚠️ SEER connection failed");
    return false;
}

// ===== Send JSON / commands =====
void sendSeerJsonCommand(const String &jsonStr, uint16_t msg_type, uint16_t req_id){
    IPAddress robotIp(192,168,0,100);
    const int robotPort = 19206;
    uint32_t json_len = jsonStr.length();

    uint8_t header[16];
    header[0] = 0x5A; header[1] = 0x01;
    header[2] = (req_id>>8)&0xFF; header[3] = req_id&0xFF;
    header[4] = (json_len>>24)&0xFF; header[5] = (json_len>>16)&0xFF;
    header[6] = (json_len>>8)&0xFF; header[7] = json_len&0xFF;
    header[8] = (msg_type>>8)&0xFF; header[9] = msg_type&0xFF;
    for(int i=10;i<16;i++) header[i]=0x00;

    serverClient.stop();
    if(serverClient.connect(robotIp, robotPort)){
        serverClient.write(header, sizeof(header));
        if(json_len>0) serverClient.print(jsonStr);

        Serial.print("📤 Sent JSON: "); Serial.println(jsonStr);
        unsigned long startTime = millis();
        while(serverClient.available()==0 && millis()-startTime<3000);
        if(serverClient.available()){
            Serial.print("📥 Response: ");
            while(serverClient.available()) Serial.write(serverClient.read());
            Serial.println();
        } else Serial.println("⚠️ No response");
    } else Serial.println("❌ Failed to connect SEER");
    serverClient.stop();
}

void sendCancelMissionCommand(){ sendSeerJsonCommand("", 3003,1); }
void sendLiftUpCommand(){
    sendCancelMissionCommand();
    String jsonPayload="{\"id\":\"SELF_POSITION\",\"source_id\":\"SELF_POSITION\",\"task_id\":\"12345678abcdefgh\",\"operation\":\"JackLoad\"}";
    sendSeerJsonCommand(jsonPayload,3051,200);
}
void sendLiftDownCommand(){
    sendCancelMissionCommand();
    String jsonPayload="{\"id\":\"SELF_POSITION\",\"source_id\":\"SELF_POSITION\",\"task_id\":\"12345678abcdefgh\",\"operation\":\"JackUnload\"}";
    sendSeerJsonCommand(jsonPayload,3051,200);
}
void sendSeerCommand(uint16_t msg_type, uint16_t req_id){
    uint8_t header[16]={0x5A,0x01,(uint8_t)((req_id>>8)&0xFF),(uint8_t)(req_id&0xFF),0,0,0,2,(uint8_t)((msg_type>>8)&0xFF),(uint8_t)(msg_type&0xFF),0,0,0,0,0,0};
    uint8_t payload[]="{}";
    serverClient.stop();
    if(serverClient.connect(IPAddress(192,168,0,100),19206)){
        serverClient.write(header,sizeof(header));
        serverClient.write(payload,sizeof(payload));
        Serial.print("✅ Sent msg_type=0x"); Serial.print(msg_type,HEX);
        Serial.print(" req_id="); Serial.println(req_id);
    } else Serial.println("❌ Failed to connect SEER");
    serverClient.stop();
}
void sendDeleteErrorCommand(){ sendSeerJsonCommand("{}",4009,5); }

// ===== Ethernet setup =====
void ETHSetup(){
    pinMode(W5500_RST_PIN,OUTPUT);
    digitalWrite(W5500_RST_PIN,LOW); delay(100);
    digitalWrite(W5500_RST_PIN,HIGH); delay(100);
    SPI.begin(W5500_CLK_PIN,W5500_MISO_PIN,W5500_MOSI_PIN);
    Ethernet.init(W5500_CS_PIN);
    Ethernet.begin(mac,arduinoIp,gateway,subnet);
    Serial.print("Ethernet IP: "); Serial.println(Ethernet.localIP());
    tcpServer.begin();
    Serial.println("TCP Server listening on 3080");
    eth_ok=true;
}

void setup() {
    Serial.begin(BAUDRATE);
    while(!Serial){}
    ETHSetup();

    pinMode(START_1_PIN,INPUT_PULLUP);
    pinMode(STOP_1_PIN,INPUT_PULLUP);
    pinMode(START_2_PIN,INPUT_PULLUP);
    pinMode(STOP_2_PIN,INPUT_PULLUP);
    pinMode(EMG_MATEHAN_PIN,INPUT_PULLUP);
    pinMode(AUTO_MAN_SW,INPUT_PULLUP);

    prevEmg = digitalRead(EMG_MATEHAN_PIN);
    prevAuto= digitalRead(AUTO_MAN_SW);
    prevStart1 = digitalRead(START_1_PIN);
    prevStop1 = digitalRead(STOP_1_PIN);
    prevStart2 = digitalRead(START_2_PIN);
    prevStop2 = digitalRead(STOP_2_PIN);

    sendDeleteErrorCommand();
    testSeerConnection();
}

void loop() {
    unsigned long now = millis();

    // === 1. TCP client gửi DATA_TO_SEER ===
    if (!serverClient.connected() && now - lastConnectAttempt >= reconnectInterval) {
        lastConnectAttempt = now;
        serverClient.stop();
        if (serverClient.connect(IPAddress(192,168,0,100), 19206)) {
            Serial.println("Connected to SEER server");
        } else {
            Serial.println("SEER connection failed");
        }
    }

    if (serverClient.connected() && now - lastSendTime >= sendInterval) {
        lastSendTime = now;
        serverClient.println("DATA_FROM_ARDUINO");
        Serial.println("Sent: DATA_FROM_ARDUINO");
    }

    // === 2. TCP server cho Python client - Giải pháp Heartbeat ===
    static EthernetClient pythonClient;
    static bool hasActiveClient = false;

    // Kiểm tra timeout - nếu quá lâu không nhận data
    if (hasActiveClient && (now - lastPythonHeartbeat >= HEARTBEAT_TIMEOUT)) {
        Serial.println("⏱️ Client timeout - no data received, closing connection");
        pythonClient.stop();
        hasActiveClient = false;
    }

    // Chỉ chấp nhận client mới khi KHÔNG có client đang hoạt động
    if (!hasActiveClient) {
        EthernetClient newClient = tcpServer.available();
        if (newClient) {
            pythonClient = newClient;
            hasActiveClient = true;
            lastPythonHeartbeat = now;  // Reset heartbeat
            Serial.println("✅ New Python client connected");
        }
    }

    // Xử lý dữ liệu từ client hiện tại
    if (hasActiveClient) {
        // Kiểm tra kết nối còn sống không
        if (!pythonClient.connected()) {
            Serial.println("❌ Python client disconnected");
            pythonClient.stop();
            hasActiveClient = false;
        } 
        // Đọc dữ liệu nếu có
        else if (pythonClient.available()) {
            while (pythonClient.available()) {
                String data = pythonClient.readStringUntil('\n');
                lastPythonHeartbeat = now;  // Cập nhật heartbeat mỗi khi nhận data
                
                if (now - lastPythonPrintTime >= 2000) {
                    Serial.print("Recv: "); Serial.println(data);
                    lastPythonPrintTime = now;
                }
                
                // Gửi phản hồi
                pythonClient.println("ESP32 echo: " + data);
            }
        }
    }

    // === 3. Đọc trạng thái nút / xử lý AUTO / MANUAL ===
    int start1 = digitalRead(START_1_PIN);
    int stop1  = digitalRead(STOP_1_PIN);
    int start2 = digitalRead(START_2_PIN);
    int stop2  = digitalRead(STOP_2_PIN);
    int emgState = digitalRead(EMG_MATEHAN_PIN);
    int autoState = digitalRead(AUTO_MAN_SW);

    if (autoState == LOW) { // AUTO mode
        // Start held
        if ((start1 == LOW || start2 == LOW) && !startHolding) {
            startHoldTime = now; startHolding = true;
        }
        if ((start1 == HIGH && start2 == HIGH) && startHolding) startHolding = false;
        if (startHolding && now - startHoldTime >= HOLD_DURATION) {
            sendDeleteErrorCommand(); startHolding = false;
        }

        // Stop held
        if ((stop1 == LOW || stop2 == LOW) && !stopHolding) {
            stopHoldTime = now; stopHolding = true;
        }
        if ((stop1 == HIGH && stop2 == HIGH) && stopHolding) stopHolding = false;
        if (stopHolding && now - stopHoldTime >= HOLD_DURATION) {
            sendCancelMissionCommand(); stopHolding = false;
        }
    }

    // START nút nhấn
    if ((prevStart1 == HIGH && start1 == LOW) || (prevStart2 == HIGH && start2 == LOW)) {
        if (autoState == LOW && emgState == HIGH) sendSeerCommand(3002, 2);
        else if (autoState == HIGH) sendLiftUpCommand();
    }

    // STOP nút nhấn
    if ((prevStop1 == HIGH && stop1 == LOW) || (prevStop2 == HIGH && stop2 == LOW)) {
        if (autoState == LOW) sendSeerCommand(3001, 3);
        else if (autoState == HIGH) sendLiftDownCommand();
    }

    // EMG
    if (autoState == LOW && emgState == LOW) sendSeerCommand(3001, 99);

    // AUTO → MANUAL
    if (prevAuto == LOW && autoState == HIGH) sendSeerCommand(3001, 3);

    // cập nhật trạng thái nút
    prevStart1 = start1; prevStop1 = stop1;
    prevStart2 = start2; prevStop2 = stop2;
    prevEmg = emgState; prevAuto = autoState;

    delay(20);
}


// //// CODE DONE 
// #include <Arduino.h>
// #include <SPI.h>
// #include <Ethernet2.h>
// #include "agv_arduino_define.h"

// // ===== W5500 SPI Pins =====
// #define W5500_CS_PIN   10
// #define W5500_RST_PIN   5
// #define W5500_INT_PIN  41
// #define W5500_CLK_PIN  12
// #define W5500_MOSI_PIN 11
// #define W5500_MISO_PIN 13

// // ===== Ethernet =====
// byte mac[] = MAC_ADDRESS;
// IPAddress arduinoIp(ARDUINO_IP);
// IPAddress subnet(255,255,255,0);
// IPAddress gateway(0,0,0,0);

// EthernetClient serverClient;    // Client tới SEER
// EthernetServer tcpServer(3080); // Server cho Python check
// bool eth_ok = false;

// // ===== TCP client timing =====
// unsigned long lastConnectAttempt = 0;
// const unsigned long reconnectInterval = 2000;
// unsigned long lastSendTime = 0;
// const unsigned long sendInterval = 500;
// unsigned long lastPythonPrintTime = 0;


// // ===== Button / switch state =====
// int prevStart1 = -1, prevStop1 = -1;
// int prevStart2 = -1, prevStop2 = -1;
// int prevEmg = -1, prevAuto = -1;
// unsigned long startHoldTime = 0, stopHoldTime = 0;
// bool startHolding = false, stopHolding = false;
// const unsigned long HOLD_DURATION = 4000;

// // ===== Ethernet / W5500 helper =====
// bool checkLinkStatus() {
//     digitalWrite(W5500_CS_PIN, LOW);
//     SPI.transfer(0x00);
//     SPI.transfer(0x2E);
//     SPI.transfer(0x00);
//     uint8_t phy = SPI.transfer(0);
//     digitalWrite(W5500_CS_PIN, HIGH);
//     return (phy & 0x01);
// }

// // ===== SEER connection test =====
// bool testSeerConnection() {
//     IPAddress robotIp(192,168,0,100);
//     const int robotPort = 19206;
//     serverClient.stop();
//     if(serverClient.connect(robotIp, robotPort)){
//         Serial.println("✅ SEER connected!");
//         serverClient.stop();
//         return true;
//     }
//     Serial.println("⚠️ SEER connection failed");
//     return false;
// }

// // ===== Send JSON / commands =====
// void sendSeerJsonCommand(const String &jsonStr, uint16_t msg_type, uint16_t req_id){
//     IPAddress robotIp(192,168,0,100);
//     const int robotPort = 19206;
//     uint32_t json_len = jsonStr.length();

//     uint8_t header[16];
//     header[0] = 0x5A; header[1] = 0x01;
//     header[2] = (req_id>>8)&0xFF; header[3] = req_id&0xFF;
//     header[4] = (json_len>>24)&0xFF; header[5] = (json_len>>16)&0xFF;
//     header[6] = (json_len>>8)&0xFF; header[7] = json_len&0xFF;
//     header[8] = (msg_type>>8)&0xFF; header[9] = msg_type&0xFF;
//     for(int i=10;i<16;i++) header[i]=0x00;

//     serverClient.stop();
//     if(serverClient.connect(robotIp, robotPort)){
//         serverClient.write(header, sizeof(header));
//         if(json_len>0) serverClient.print(jsonStr);

//         Serial.print("📤 Sent JSON: "); Serial.println(jsonStr);
//         unsigned long startTime = millis();
//         while(serverClient.available()==0 && millis()-startTime<3000);
//         if(serverClient.available()){
//             Serial.print("📥 Response: ");
//             while(serverClient.available()) Serial.write(serverClient.read());
//             Serial.println();
//         } else Serial.println("⚠️ No response");
//     } else Serial.println("❌ Failed to connect SEER");
//     serverClient.stop();
// }

// void sendCancelMissionCommand(){ sendSeerJsonCommand("", 3003,1); }
// void sendLiftUpCommand(){
//     sendCancelMissionCommand();
//     String jsonPayload="{\"id\":\"SELF_POSITION\",\"source_id\":\"SELF_POSITION\",\"task_id\":\"12345678abcdefgh\",\"operation\":\"JackLoad\"}";
//     sendSeerJsonCommand(jsonPayload,3051,200);
// }
// void sendLiftDownCommand(){
//     sendCancelMissionCommand();
//     String jsonPayload="{\"id\":\"SELF_POSITION\",\"source_id\":\"SELF_POSITION\",\"task_id\":\"12345678abcdefgh\",\"operation\":\"JackUnload\"}";
//     sendSeerJsonCommand(jsonPayload,3051,200);
// }
// void sendSeerCommand(uint16_t msg_type, uint16_t req_id){
//     uint8_t header[16]={0x5A,0x01,(uint8_t)((req_id>>8)&0xFF),(uint8_t)(req_id&0xFF),0,0,0,2,(uint8_t)((msg_type>>8)&0xFF),(uint8_t)(msg_type&0xFF),0,0,0,0,0,0};
//     uint8_t payload[]="{}";
//     serverClient.stop();
//     if(serverClient.connect(IPAddress(192,168,0,100),19206)){
//         serverClient.write(header,sizeof(header));
//         serverClient.write(payload,sizeof(payload));
//         Serial.print("✅ Sent msg_type=0x"); Serial.print(msg_type,HEX);
//         Serial.print(" req_id="); Serial.println(req_id);
//     } else Serial.println("❌ Failed to connect SEER");
//     serverClient.stop();
// }
// void sendDeleteErrorCommand(){ sendSeerJsonCommand("{}",4009,5); }

// // ===== Ethernet setup =====
// void ETHSetup(){
//     pinMode(W5500_RST_PIN,OUTPUT);
//     digitalWrite(W5500_RST_PIN,LOW); delay(100);
//     digitalWrite(W5500_RST_PIN,HIGH); delay(100);
//     SPI.begin(W5500_CLK_PIN,W5500_MISO_PIN,W5500_MOSI_PIN);
//     Ethernet.init(W5500_CS_PIN);
//     Ethernet.begin(mac,arduinoIp,gateway,subnet);
//     Serial.print("Ethernet IP: "); Serial.println(Ethernet.localIP());
//     tcpServer.begin();
//     Serial.println("TCP Server listening on 3080");
//     eth_ok=true;
// }

// void setup() {
//     Serial.begin(BAUDRATE);
//     while(!Serial){}
//     ETHSetup();

//     pinMode(START_1_PIN,INPUT_PULLUP);
//     pinMode(STOP_1_PIN,INPUT_PULLUP);
//     pinMode(START_2_PIN,INPUT_PULLUP);
//     pinMode(STOP_2_PIN,INPUT_PULLUP);
//     pinMode(EMG_MATEHAN_PIN,INPUT_PULLUP);
//     pinMode(AUTO_MAN_SW,INPUT_PULLUP);

//     prevEmg = digitalRead(EMG_MATEHAN_PIN);
//     prevAuto= digitalRead(AUTO_MAN_SW);
//     prevStart1 = digitalRead(START_1_PIN);
//     prevStop1 = digitalRead(STOP_1_PIN);
//     prevStart2 = digitalRead(START_2_PIN);
//     prevStop2 = digitalRead(STOP_2_PIN);

//     sendDeleteErrorCommand();
//     testSeerConnection();
// }

// void loop() {
//     unsigned long now = millis();

//     // === 1. TCP client gửi DATA_TO_SEER ===
//     if (!serverClient.connected() && now - lastConnectAttempt >= reconnectInterval) {
//         lastConnectAttempt = now;
//         serverClient.stop();
//         if (serverClient.connect(IPAddress(192,168,0,100), 19206)) {
//             Serial.println("Connected to SEER server");
//         } else {
//             Serial.println("SEER connection failed");
//         }
//     }

//     if (serverClient.connected() && now - lastSendTime >= sendInterval) {
//         lastSendTime = now;
//         serverClient.println("DATA_FROM_ARDUINO");
//         Serial.println("Sent: DATA_FROM_ARDUINO");
//     }

//     // === 2. TCP server cho Python client ===
//     static EthernetClient pythonClient; // giữ client
//     static bool clientConnected = false;

//     // kiểm tra kết nối mới
//     if (!pythonClient || !pythonClient.connected()) {
//         pythonClient = tcpServer.available();
//         if (pythonClient) {
//             clientConnected = true;
//             Serial.println("Python client connected");
//         }
//     }

//     // xử lý dữ liệu từ Python client
//     if (pythonClient && pythonClient.connected()) {
//         while (pythonClient.available()) {
//             String data = pythonClient.readStringUntil('\n');
//             if (now - lastPythonPrintTime >= 2000) { // in mỗi 2s
//                 Serial.print("Recv: "); Serial.println(data);
//                 lastPythonPrintTime = now;
//             }
//             pythonClient.println("ESP32 echo: " + data);
//         }
//     }

//     // nếu client ngắt kết nối
//     if (clientConnected && (!pythonClient || !pythonClient.connected())) {
//         Serial.println("Python client disconnected");
//         clientConnected = false;
//     }

//     // === 3. Đọc trạng thái nút / xử lý AUTO / MANUAL ===
//     int start1 = digitalRead(START_1_PIN);
//     int stop1  = digitalRead(STOP_1_PIN);
//     int start2 = digitalRead(START_2_PIN);
//     int stop2  = digitalRead(STOP_2_PIN);
//     int emgState = digitalRead(EMG_MATEHAN_PIN);
//     int autoState = digitalRead(AUTO_MAN_SW);

//     if (autoState == LOW) { // AUTO mode
//         // Start held
//         if ((start1 == LOW || start2 == LOW) && !startHolding) {
//             startHoldTime = now; startHolding = true;
//         }
//         if ((start1 == HIGH && start2 == HIGH) && startHolding) startHolding = false;
//         if (startHolding && now - startHoldTime >= HOLD_DURATION) {
//             sendDeleteErrorCommand(); startHolding = false;
//         }

//         // Stop held
//         if ((stop1 == LOW || stop2 == LOW) && !stopHolding) {
//             stopHoldTime = now; stopHolding = true;
//         }
//         if ((stop1 == HIGH && stop2 == HIGH) && stopHolding) stopHolding = false;
//         if (stopHolding && now - stopHoldTime >= HOLD_DURATION) {
//             sendCancelMissionCommand(); stopHolding = false;
//         }
//     }

//     // START nút nhấn
//     if ((prevStart1 == HIGH && start1 == LOW) || (prevStart2 == HIGH && start2 == LOW)) {
//         if (autoState == LOW && emgState == HIGH) sendSeerCommand(3002, 2);
//         else if (autoState == HIGH) sendLiftUpCommand();
//     }

//     // STOP nút nhấn
//     if ((prevStop1 == HIGH && stop1 == LOW) || (prevStop2 == HIGH && stop2 == LOW)) {
//         if (autoState == LOW) sendSeerCommand(3001, 3);
//         else if (autoState == HIGH) sendLiftDownCommand();
//     }

//     // EMG
//     if (autoState == LOW && emgState == LOW) sendSeerCommand(3001, 99);

//     // AUTO → MANUAL
//     if (prevAuto == LOW && autoState == HIGH) sendSeerCommand(3001, 3);

//     // cập nhật trạng thái nút
//     prevStart1 = start1; prevStop1 = stop1;
//     prevStart2 = start2; prevStop2 = stop2;
//     prevEmg = emgState; prevAuto = autoState;

//     delay(20); // vẫn giữ delay nhỏ để giảm tải loop
// }



/// CODE CU ANH HOANG

// #include <Arduino.h>
// #include <Ethernet2.h>
// #include <SPI.h>
// #include "agv_arduino_define.h"

// // TCP client
// EthernetClient serverClient;

// unsigned long lastConnectAttempt = 0;
// const unsigned long reconnectInterval = 2000; // thử reconnect mỗi 2 giây
// const unsigned long sendInterval = 500;       // gửi dữ liệu mỗi 500ms
// unsigned long lastSendTime = 0;

// void setup() {
//   Serial.begin(BAUDRATE);
//   while (!Serial) {}

//   byte mac[] = MAC_ADDRESS;
//   IPAddress arduinoIp(ARDUINO_IP);
//   Ethernet.init(10);

//   Serial.println("Initializing Ethernet...");
//   Ethernet.begin(mac, arduinoIp);
//   delay(1000);

//   Serial.print("Arduino IP: ");
//   Serial.println(Ethernet.localIP());
// }

// void loop() {
//   unsigned long now = millis();

//   // Nếu chưa kết nối, thử reconnect mỗi 2 giây
//   if (!serverClient.connected() && now - lastConnectAttempt >= reconnectInterval) {
//     lastConnectAttempt = now;

//     // Đóng kết nối cũ trước khi thử lại
//     serverClient.stop();

//     Serial.print("Attempting to connect to server ");
//     Serial.print(IPAddress(SERVER_IP));
//     Serial.print(":");
//     Serial.println(SERVER_PORT);

//     if (serverClient.connect(IPAddress(SERVER_IP), SERVER_PORT)) {
//       Serial.println("✅ Connected to server");
//     } else {
//       Serial.println("⚠️ Connection failed");
//     }
// }


//   // Nếu đã kết nối, gửi dữ liệu
//   if (serverClient.connected() && now - lastSendTime >= sendInterval) {
//     lastSendTime = now;

//     String data = "DATA_FROM_ARDUINO"; // Thay bằng dữ liệu thực
//     serverClient.println(data);

//     Serial.print("Sent: ");
//     Serial.println(data);
//   }

// }



// #include <Arduino.h>
// #include <Ethernet2.h> // Thư viện cho W5500
// #include <SPI.h>
// #include "agv_arduino_define.h"

// #include <Arduino.h>
// #include <Ethernet2.h> // Thư viện cho W5500
// #include <SPI.h>
// #include "agv_arduino_define.h"

// EthernetClient robotClient;

// // === Biến lưu trạng thái trước ===
// int prevStart1 = -1, prevStop1 = -1;
// int prevStart2 = -1, prevStop2 = -1;
// int prevEmg = -1;
// int prevAuto = -1;

// // 🧩 Biến kiểm tra nhấn giữ nút
// unsigned long startHoldTime = 0;
// unsigned long stopHoldTime  = 0;
// bool startHolding = false;
// bool stopHolding  = false;
// const unsigned long HOLD_DURATION = 4000; // 4 giây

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

// // 🧩 Gửi lệnh Cancel Mission
// void sendCancelMissionCommand() {
//   Serial.println("🛑 Sending CANCEL MISSION (msg_type=3003)...");
//   sendSeerJsonCommand("", 3003, 1);
// }

// // 🧩 Nâng bàn nâng
// void sendLiftUpCommand() {
//   sendCancelMissionCommand();
//   Serial.println("🆙 Sending LIFT UP command (JackLoad)");
//   String jsonPayload = "{\"id\":\"SELF_POSITION\",\"source_id\":\"SELF_POSITION\",\"task_id\":\"12345678abcdefgh\",\"operation\":\"JackLoad\"}";
//   sendSeerJsonCommand(jsonPayload, 3051, 200);
// }

// // 🧩 Hạ bàn nâng
// void sendLiftDownCommand() {
//   sendCancelMissionCommand();
//   Serial.println("⬇️ Sending LIFT DOWN command (JackUnload)");
//   String jsonPayload = "{\"id\":\"SELF_POSITION\",\"source_id\":\"SELF_POSITION\",\"task_id\":\"12345678abcdefgh\",\"operation\":\"JackUnload\"}";
//   sendSeerJsonCommand(jsonPayload, 3051, 200);
// }

// // 🧩 PAUSE / RESUME
// void sendSeerCommand(uint16_t msg_type, uint16_t req_id) {
//   IPAddress robotIp(192, 168, 0, 100);
//   const int robotPort = 19206;
//   uint32_t json_len = 2;
//   uint8_t header[16] = {
//     0x5A, 0x01,
//     (uint8_t)((req_id >> 8) & 0xFF),
//     (uint8_t)(req_id & 0xFF),
//     0x00, 0x00, 0x00, 0x02,
//     (uint8_t)((msg_type >> 8) & 0xFF),
//     (uint8_t)(msg_type & 0xFF),
//     0, 0, 0, 0, 0, 0
//   };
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

// // 🧩 🧹 Hàm DELETE ERROR (msg_type = 4009)
// void sendDeleteErrorCommand() {
//   Serial.println("🧹 Sending DELETE ERROR command (msg_type=4009)...");
//   sendSeerJsonCommand("{}", 4009, 5);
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
//   pinMode(START_2_PIN, INPUT_PULLUP);
//   pinMode(STOP_2_PIN, INPUT_PULLUP);
//   pinMode(EMG_MATEHAN_PIN, INPUT_PULLUP);
//   pinMode(AUTO_MAN_SW, INPUT_PULLUP);

//   testSeerConnection();

//   prevEmg = digitalRead(EMG_MATEHAN_PIN);
//   prevAuto = digitalRead(AUTO_MAN_SW);
//   prevStart1 = digitalRead(START_1_PIN);
//   prevStop1 = digitalRead(STOP_1_PIN);
//   prevStart2 = digitalRead(START_2_PIN);
//   prevStop2 = digitalRead(STOP_2_PIN);

//   // 🧹 Xoá lỗi khi khởi động
//   sendDeleteErrorCommand();
// }

// void loop() {
//   int start1 = digitalRead(START_1_PIN);
//   int stop1  = digitalRead(STOP_1_PIN);
//   int start2 = digitalRead(START_2_PIN);
//   int stop2  = digitalRead(STOP_2_PIN);
//   int emgState = digitalRead(EMG_MATEHAN_PIN);
//   int autoState = digitalRead(AUTO_MAN_SW);

//   // ====== Xử lý giữ nút RUN trong AUTO ======
//   if (autoState == LOW) {  // AUTO mode
//     if ((start1 == LOW || start2 == LOW) && !startHolding) {
//       startHoldTime = millis();
//       startHolding = true;
//     }
//     if ((start1 == HIGH && start2 == HIGH) && startHolding) {
//       startHolding = false;
//     }
//     if (startHolding && (millis() - startHoldTime >= HOLD_DURATION)) {
//       Serial.println("🧹 RUN held 4s in AUTO → DELETE ERROR command");
//       sendDeleteErrorCommand();
//       startHolding = false;
//     }

//     // ====== Xử lý giữ nút PAUSE trong AUTO ======
//     if ((stop1 == LOW || stop2 == LOW) && !stopHolding) {
//       stopHoldTime = millis();
//       stopHolding = true;
//     }
//     if ((stop1 == HIGH && stop2 == HIGH) && stopHolding) {
//       stopHolding = false;
//     }
//     if (stopHolding && (millis() - stopHoldTime >= HOLD_DURATION)) {
//       Serial.println("🛑 PAUSE held 4s in AUTO → CANCEL MISSION command");
//       sendCancelMissionCommand();
//       stopHolding = false;
//     }
//   }

//   // START → RESUME hoặc LIFT UP
//   if ((prevStart1 == HIGH && start1 == LOW) || (prevStart2 == HIGH && start2 == LOW)) {
//     if (autoState == LOW) {
//       if (emgState == HIGH) {
//         Serial.println("▶️ AUTO mode → sending RESUME command");
//         sendSeerCommand(3002, 2);
//       }
//     } else {
//       Serial.println("🆙 MANUAL mode → lifting table");
//       sendLiftUpCommand();
//     }
//   }

//   // STOP → PAUSE hoặc LIFT DOWN
//   if ((prevStop1 == HIGH && stop1 == LOW) || (prevStop2 == HIGH && stop2 == LOW)) {
//     if (autoState == LOW) {
//       Serial.println("⏸ AUTO mode → sending PAUSE command");
//       sendSeerCommand(3001, 3);
//     } else {
//       Serial.println("⬇️ MANUAL mode → lowering table");
//       sendLiftDownCommand();
//     }
//   }

//   // EMG
//   if (autoState == LOW && emgState == LOW) {
//     Serial.println("🚨 EMERGENCY TRIGGERED → sending EMERGENCY PAUSE command");
//     sendSeerCommand(3001, 99);
//   }

//   // AUTO → MANUAL
//   if (prevAuto == LOW && autoState == HIGH) {
//     Serial.println("🔄 Switched from AUTO → MANUAL → sending PAUSE command");
//     sendSeerCommand(3001, 3);
//   }

//   prevStart1 = start1;
//   prevStop1 = stop1;
//   prevStart2 = start2;
//   prevStop2 = stop2;
//   prevEmg = emgState;
//   prevAuto = autoState;

//   delay(20);
// }

// /*
//     This sketch shows the Ethernet event usage

// */


// #include <Arduino.h>
// #include <SPI.h>
// #include <Ethernet2.h>  // Ethernet2 library for W5500

// // ==== W5500 SPI Pins ====
// #define W5500_CS_PIN   10
// #define W5500_RST_PIN   5
// #define W5500_INT_PIN  41
// #define W5500_CLK_PIN  12
// #define W5500_MOSI_PIN 11
// #define W5500_MISO_PIN 13

// // ==== Static IP Config ====
// byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
// IPAddress ip(192, 168, 0, 80);
// IPAddress subnet(255, 255, 255, 0);
// IPAddress gateway(0, 0, 0, 0);

// EthernetServer server(3080);
// bool eth_ok = false;

// void ETHSetup() {
//   pinMode(W5500_RST_PIN, OUTPUT);
//   digitalWrite(W5500_RST_PIN, LOW);   // Reset W5500
//   delay(100);
//   digitalWrite(W5500_RST_PIN, HIGH);  // Release reset
//   delay(100);

//   // Initialize SPI
//   SPI.begin(W5500_CLK_PIN, W5500_MISO_PIN, W5500_MOSI_PIN);

//   // Initialize Ethernet with static IP
//   Ethernet.init(W5500_CS_PIN);
//   Ethernet.begin(mac, ip, gateway, subnet); // thiết lập IP tĩnh

//   Serial.print("Ethernet IP: ");
//   Serial.println(Ethernet.localIP());

//   // Start TCP server
//   server.begin();
//   Serial.println("TCP Server listening on port 3080...");
//   eth_ok = true;
// }


// void setup() {
//   Serial.begin(9600);
//   delay(500);
//   Serial.println("=== ESP32-S3 W5500 TCP Server ===");
//   ETHSetup();
// }

// void loop() {
//   if (!eth_ok) return;

//   EthernetClient client = server.available();
//   if (client) {
//     Serial.println("Client connected");
//     while (client.connected()) {
//       if (client.available()) {
//         String data = client.readStringUntil('\n');
//         Serial.print("Recv: ");
//         Serial.println(data);
//         client.println("ESP32 echo: " + data);
//       }
//     }
//     Serial.println("Client disconnected");
//     client.stop();
//   }
// }