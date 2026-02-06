#ifndef AGV_CONFIG_H_
#define AGV_CONFIG_H_

#include "io_define.h"

/* Serial port baud rate */
#define BAUDRATE 9600

/* Ethernet configurations */
#define MAC_ADDRESS {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED} // MAC address cho Arduino
#define ARDUINO_IP 192, 168, 0, 80 // IP tĩnh cho Arduino
#define SERVER_IP 192, 168, 0, 1  // IP của máy tính server
#define SERVER_PORT 3010           // Port của server trên máy tính

/* Timing configurations */
#define READ_INTERVAL 1000 // Khoảng thời gian giữa các lần đọc input (ms)

#endif