#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Ethernet2.h>
#include "index.h"
#include "define.h"

// ================= define Serial =====================
#define monitor Serial
#define rs232 Serial3
#define rs485_1 Serial2
#define rs485_2 Serial1

// ================= define GPIO =====================
// uint8_t arr_output[17] = { Y3, Y2, Y6, Y5, Y0, Y1, Y7, Y4, Y16, Y14, Y15, Y13, Y12, Y11, Y9, Y10, Y8 };
uint8_t arr_output[17] = { Y0, Y1, Y2, Y3, Y4, Y5, Y6, Y7, Y8, Y9, Y10, Y11, Y12, Y13, Y14, Y15, Y16 };
uint8_t arr_input[20] = { X0, X1, X2, X3, X4, X5, X6, X7, X8, X9, X10, X11, X12, X13, X14, X15, X16, X17, X18, X19 };

// ================= Ethernet setup =====================
byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress ip(192, 168, 1, 37);  // Thay IP theo mạng bạn

EthernetServer server(80);
EthernetClient clients[4];
// ================ ADC setup ===========================
Adafruit_ADS1115 ads;
bool adcRunning = false;

// ================ HTML content ========================
// const char htmlPage[] PROGMEM = R"rawliteral(
// // --- nội dung HTML của bạn như đã gửi ở trên ---
// )rawliteral";

// ================ Setup ================================
void setup() {
  monitor.begin(9600);
  rs232.begin(9600);
  rs485_1.begin(9600);
  rs485_2.begin(9600);

  pinMode(10, OUTPUT);

  // while(1){
    digitalWrite(10, HIGH);
  //   delay(500);
  //   digitalWrite(10, LOW);
  //   delay(500);
  // }

  Wire.begin();

  // Khởi động ADS1115
  if (!ads.begin()) {
    monitor.println("Không tìm thấy ADS1115");
    while (1)
      ;
  }

  // ads.setGain(GAIN_ONE);

  for (int i = 0; i < sizeof(arr_output); i++) {
    pinMode(arr_output[i], OUTPUT);
    digitalWrite(arr_output[i], HIGH);
  }

  for (int i = 0; i < sizeof(arr_input); i++) {
    pinMode(arr_input[i], INPUT);
  }

  // Ethernet init
  Ethernet.init(53);
  Ethernet.begin(mac, ip);
  delay(1000);
  monitor.print("Server đang chạy tại: ");
  monitor.println(Ethernet.localIP());

  server.begin();
}

// ================ Gửi trang HTML ========================
void sendHTML(EthernetClient& client) {
  client.println(F("HTTP/1.1 200 OK"));
  client.println(F("Content-Type: text/html"));
  client.println(F("Connection: close"));
  client.println();

  // Gửi từng byte từ PROGMEM
  for (size_t i = 0; i < strlen_P(htmlPage); i++) {
    char c = pgm_read_byte_near(htmlPage + i);
    client.write(c);
  }
}


// ================ Gửi ADC JSON ==========================
#define GAIN_60V  18.85714
#define GAIN_10V 3.15

void sendADCJson(EthernetClient& client) {
  int16_t adc1 = ads.readADC_SingleEnded(0);
  int16_t adc2 = ads.readADC_SingleEnded(1);
  int16_t adc3 = ads.readADC_SingleEnded(2);
  int16_t adc4 = ads.readADC_SingleEnded(3);

  float v1 = GAIN_60V * ads.computeVolts(adc1);
  float v2 = GAIN_60V * ads.computeVolts(adc2);
  float v3 = GAIN_10V * ads.computeVolts(adc3);
  float v4 = GAIN_10V * ads.computeVolts(adc4);

  client.println(F("HTTP/1.1 200 OK"));
  client.println(F("Content-Type: application/json"));
  client.println(F("Connection: close"));
  client.println();

  client.print(F("{\"adc1\":"));
  client.print(v1);
  client.print(F(",\"adc2\":"));
  client.print(v2);
  client.print(F(",\"adc3\":"));
  client.print(v3);
  client.print(F(",\"adc4\":"));
  client.print(v4);
  client.println(F("}"));
}

void handleOutputCommand(EthernetClient& client, const String& request) {
  // Parse channel
  int chStart = request.indexOf("channel=") + 8;
  int chEnd = request.indexOf("&", chStart);
  String chStr = request.substring(chStart, chEnd);
  int channel = chStr.toInt();

  // Parse state
  int stateStart = request.indexOf("state=") + 6;
  int stateEnd = request.indexOf(' ', stateStart);  // đến khoảng trắng đầu tiên
  String stateStr = request.substring(stateStart, stateEnd);
  stateStr.toLowerCase();

  if (channel < 0 || channel >= 17) {
    client.println(F("HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\n\r\nChannel không hợp lệ"));
    return;
  }

  if (stateStr != "on" && stateStr != "off") {
    client.println(F("HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\n\r\nState phải là on hoặc off"));
    return;
  }

  digitalWrite(arr_output[channel], stateStr == "on" ? LOW : HIGH);

  client.println(F("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\n"));
  client.print(F("Channel "));
  client.print(channel);
  client.print(F(" đã "));
  client.println(stateStr == "on" ? "BẬT" : "TẮT");
}

void handleAllOutputCommand(EthernetClient& client, const String& request) {
  int stStart = request.indexOf("state=") + 6;
  int stEnd = request.indexOf(' ', stStart);  // hoặc '\r'
  String stateStr = request.substring(stStart, stEnd);
  stateStr.toLowerCase();

  if (stateStr != "on" && stateStr != "off") {
    client.println(F("HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\n\r\nGiá trị state phải là ON hoặc OFF"));
    return;
  }

  bool state = (stateStr == "on");

  for (int i = 0; i < 17; i++) {
    digitalWrite(arr_output[i], state ? LOW : HIGH);
  }

  client.println(F("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\n"));
  client.print(F("Tất cả output đã được "));
  client.println(state ? "BẬT" : "TẮT");
}

void sendInputStates(EthernetClient& client) {
  client.println(F("HTTP/1.1 200 OK"));
  client.println(F("Content-Type: application/json"));
  client.println(F("Connection: close\r\n"));

  client.print(F("{"));
  for (int i = 0; i < 20; i++) {
    int val = digitalRead(arr_input[i]) == LOW ? 1 : 0;  // Đảo nếu dùng INPUT_PULLUP
    client.print(F("\"X"));
    client.print(i);
    client.print(F("\":"));
    client.print(val);
    if (i < 19) client.print(F(","));
  }
  client.println(F("}"));
}

void handleCommandMessage(EthernetClient& client, const String& request) {
  int startIndex = request.indexOf("command=") + 8;
  int endIndex = request.indexOf(" HTTP", startIndex);
  String rawCommand = request.substring(startIndex, endIndex);

  // Decode chuỗi URL
  rawCommand.replace("%3A", ":");   // :
  rawCommand.replace("%0D", "\r");  // CR
  rawCommand.replace("%0A", "\n");  // LF
  rawCommand.replace("+", " ");

  monitor.print("Lệnh nhận: ");
  monitor.println(rawCommand);

  // Tách phần trước và sau dấu ':'
  int colonIndex = rawCommand.indexOf(':');
  if (colonIndex == -1) {
    client.println(F("HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\n\r\nLỗi định dạng command"));
    return;
  }

  String portId = rawCommand.substring(0, colonIndex);    // rs485-1 / rs485-2 / rs232
  String payload = rawCommand.substring(colonIndex + 1);  // phần lệnh thực

  // Gửi tới cổng tương ứng
  if (portId == "rs485-1") {
    rs485_1.print(payload);
  } else if (portId == "rs485-2") {
    rs485_2.print(payload);
  } else if (portId == "rs232") {
    rs232.print(payload);
  } else {
    client.println(F("HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\n\r\nKhông hỗ trợ port chỉ định"));
    return;
  }

  // Phản hồi
  client.println(F("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\n"));
  client.print("Đã gửi tới ");
  client.print(portId);
  client.print(": ");
  client.println(payload);
}

String buffer_rs232 = "";
String buffer_rs485_1 = "";
String buffer_rs485_2 = "";

void handlePollingReceive(EthernetClient& client, String& request) {
  String port = "";
  int index = request.indexOf("port=");
  if (index >= 0) {
    int end = request.indexOf(" ", index); // đến dấu cách trước HTTP/1.1
    port = request.substring(index + 5, end);
    port.trim();
  }

  client.println(F("HTTP/1.1 200 OK"));
  client.println(F("Content-Type: text/plain"));
  client.println(F("Connection: close\r\n"));

  if (port == "rs232") {
    client.print(buffer_rs232);
    buffer_rs232 = "";
  } else if (port == "rs485-1") {
    client.print(buffer_rs485_1);
    buffer_rs485_1 = "";
  } else if (port == "rs485-2") {
    client.print(buffer_rs485_2);
    buffer_rs485_2 = "";
  } else {
    client.print("Invalid port");
  }
}


// ================ Vòng lặp chính ========================
void loop() {
  EthernetClient client = server.available();
  if (client) {
    String request = "";
    while (client.connected()) {
      if (client.available()) {
        char c = client.read();
        request += c;

        // Kết thúc header
        if (request.endsWith("\r\n\r\n")) break;
      }
    }

    // Xử lý các request
    if (request.indexOf("GET /start-get-adc") >= 0) {
      adcRunning = true;
      client.println(F("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\nStarted ADC"));
    } else if (request.indexOf("GET /stop-get-adc") >= 0) {
      adcRunning = false;
      client.println(F("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\nStopped ADC"));
    } else if (request.indexOf("GET /get-adc") >= 0) {
      sendADCJson(client);
    } else if (request.indexOf("GET /set-output?channel=") >= 0) {
      handleOutputCommand(client, request);
    } else if (request.indexOf("GET /set-all-output?state=") >= 0) {
      handleAllOutputCommand(client, request);
    } else if (request.indexOf("GET /get-inputs") >= 0) {
      sendInputStates(client);
    } else if (request.indexOf("GET /send-command?command=") >= 0) {
      handleCommandMessage(client, request);
    } else if (request.indexOf("GET /get-receive?port=") >= 0) {
      handlePollingReceive(client, request);
    }

    else {
      sendHTML(client);
    }

    delay(1);
    client.stop();
  }

  // if (monitor.available()) {
  //   String monitor_mesage = monitor.readStringUntil('\n');
  //   rs485_1.println(monitor_mesage);
  //   rs485_1.flush();
  // }

  if (rs232.available()) {
    buffer_rs232 = rs232.readStringUntil('\n');
    buffer_rs232.replace("%20", " ");
  }

  if (rs485_1.available()) {
    buffer_rs485_1 = rs485_1.readStringUntil('\n');
    buffer_rs485_1.replace("%20", " ");
  }

  if (rs485_2.available()) {
    buffer_rs485_2 = rs485_2.readStringUntil('\n');
    buffer_rs485_2.replace("%20", " ");

  }

  delay(1);

  // Nếu đang bật đo ADC, gửi kết quả định kỳ (tùy ứng dụng)
}
