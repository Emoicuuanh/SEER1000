#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import socket
import struct
import json

IP = '192.86.10.2'          
PORT_SEND = 3205           
PACK_FMT_STR = '!BBHLH6s'   
CONNECT_TIMEOUT = 5
SEND_RECEIVE_TIMEOUT = 5


def send_json_obj(json_obj, msg_type=2002, req_id=1):
    """Gửi lệnh JSON đến robot SEER"""
    try:
        # Mã hóa JSON
        json_bytes = json.dumps(json_obj).encode('utf-8') if json_obj else b''
        json_len = len(json_bytes)

        # Tạo header theo định dạng SEER
        header = struct.pack(
            PACK_FMT_STR,
            0x5A,          # fixed header
            0x01,          # fixed header
            req_id,        # request id
            json_len,      # chiều dài dữ liệu JSON
            msg_type,      # mã lệnh (msgType)
            b'\x00' * 6    # padding
        )

        # Gửi dữ liệu qua TCP socket
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.settimeout(CONNECT_TIMEOUT)
            sock.connect((IP, PORT_SEND))
            sock.settimeout(SEND_RECEIVE_TIMEOUT)

            sock.sendall(header + json_bytes)
            print(f"📤 Đã gửi lệnh định vị (msg_type={msg_type}, req_id={req_id})")
            print(f"   JSON gửi đi: {json_obj}")

            # Nhận phản hồi từ robot
            resp_header = sock.recv(16)
            _, _, _, data_len, resp_msg_type, _ = struct.unpack(PACK_FMT_STR, resp_header)
            print(f"📥 Nhận phản hồi header: msg_type={resp_msg_type}, data_len={data_len}")

            if data_len > 0:
                resp_payload = sock.recv(data_len)
                try:
                    resp_json = json.loads(resp_payload.decode('utf-8'))
                    print(f"📥 Phản hồi JSON: {resp_json}")
                except Exception:
                    print(f"📥 Phản hồi raw: {resp_payload}")
    except Exception as e:
        print(f"❌ Lỗi khi gửi lệnh: {e}")


if __name__ == '__main__':
    # =======================
    reloc_cmd = {
        "x": -5.0,
        "y": 0.0,
        "angle": 0.0
    }
    send_json_obj(reloc_cmd, msg_type=2002, req_id=10)
