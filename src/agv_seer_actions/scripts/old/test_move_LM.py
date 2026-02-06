#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import socket
import struct
import json

class SeerClient:
    def __init__(self, ip="192.86.10.2", port=3206):
        self.ROBOT_IP = ip
        self.ROBOT_PORT = port
        self.PACK_FMT_STR = "<BBHIH6s"

        self.SOCKET_TIMEOUT = 5
        self.SEND_RECEIVE_TIMEOUT = 5

    def send_json_obj(self, json_obj, msg_type=3051, req_id=99):
        """Gửi JSON tới robot theo header + payload"""
        try:
            # encode JSON payload
            json_bytes = json.dumps(json_obj).encode("utf-8")
            json_len = len(json_bytes)

            # build header
            header = struct.pack(
                self.PACK_FMT_STR,
                0x5A,       # head
                0x01,       # version
                req_id,     # req_id
                json_len,   # data_len
                msg_type,   # msg_type
                b"\x00" * 6 # reserved
            )

            addr = (self.ROBOT_IP, self.ROBOT_PORT)
            print(f"🔌 Connecting to {addr[0]}:{addr[1]}")
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.settimeout(self.SOCKET_TIMEOUT)
                sock.connect(addr)
                sock.settimeout(self.SEND_RECEIVE_TIMEOUT)

                # send header + body
                sock.sendall(header + json_bytes)
                print(f"✅ Sent JSON req_id={req_id}, msg_type={msg_type}, len={json_len}")
                print(f"   Payload: {json_bytes.decode()}")

                try:
                    resp_header = sock.recv(16)
                    if len(resp_header) == 16:
                        _, _, _, data_len, _, _ = struct.unpack(self.PACK_FMT_STR, resp_header)
                        if data_len > 0:
                            resp_body = sock.recv(data_len).decode()
                            print(f"📩 Response: {resp_body}")
                except socket.timeout:
                    print("⚠️ No response received (timeout).")

        except Exception as e:
            print(f"❌ Error sending JSON to robot: {e}")
            raise

if __name__ == "__main__":
    client = SeerClient()

    # JSON để robot move
    json_move_pre_charge = {
        "id": "LM1",
        "source_id": "SELF_POSITION"
    }

    client.send_json_obj(json_move_pre_charge)
