#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import socket
import struct
import json

# Thông tin robot
IP = '192.168.0.100'
PORT_SEND = 19206
PACK_FMT_STR = '!BBHLH6s'
CONNECT_TIMEOUT = 5
SEND_RECEIVE_TIMEOUT = 5

def send_json_obj(json_obj, msg_type=3051, req_id=99):
    """Gửi lệnh tới robot SEER"""
    try:
        # Nếu không có JSON (cancel/resume/pause), để payload rỗng
        if json_obj is None:
            json_bytes = b''
        else:
            json_bytes = json.dumps(json_obj).encode('utf-8')
        json_len = len(json_bytes)

        header = struct.pack(
            PACK_FMT_STR,
            0x5A,      # fixed
            0x01,      # fixed
            req_id,    # request id
            json_len,  # data length
            msg_type,  # msgType
            b'\x00' * 6
        )

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.settimeout(CONNECT_TIMEOUT)
            sock.connect((IP, PORT_SEND))
            sock.settimeout(SEND_RECEIVE_TIMEOUT)

            sock.sendall(header + json_bytes)
            print(f"📤 Đã gửi với req_id={req_id}, msg_type={hex(msg_type)}")
            print(f"   JSON = {json_obj}")

            # Nhận phản hồi từ robot
            resp_header = sock.recv(16)
            _, _, _, data_len, resp_msg_type, _ = struct.unpack(PACK_FMT_STR, resp_header)
            print(f"📥 Nhận phản hồi header: msg_type={hex(resp_msg_type)}, data_len={data_len}")

            if data_len > 0:
                resp_payload = sock.recv(data_len)
                try:
                    resp_json = json.loads(resp_payload.decode('utf-8'))
                    print(f"📥 Payload JSON: {resp_json}")
                except Exception:
                    print(f"📥 Payload raw: {resp_payload}")
    except Exception as e:
        print(f"❌ Lỗi khi gửi lệnh: {e}")


if __name__ == '__main__':
    # Gửi lệnh pause task (msg_type = 3001)
    send_json_obj(None, msg_type=3001, req_id=3)
