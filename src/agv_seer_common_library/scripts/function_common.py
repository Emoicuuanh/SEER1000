#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import socket
import struct
import json
import yaml
import rospkg
import os

# Tìm đường dẫn package ROS
rospack = rospkg.RosPack()
pkg_path = rospack.get_path("seer_adapter")  
config_file = pkg_path + "/config/robot_config_seer1000_01.yaml"
# Đọc file YAML
with open(config_file, "r") as f:
    cfg = yaml.safe_load(f)

ROBOT_IP = cfg.get("ROBOT_IP")
ROBOT_PORT_POST = cfg.get("ROBOT_PORT_POST")
ROBOT_PORT_STATUS = cfg.get("ROBOT_PORT_STATUS")
ROBOT_PORT_NAVIGATION = cfg.get("ROBOT_PORT_NAVIGATION")
ROBOT_PORT_CONFIG = cfg.get("ROBOT_PORT_CONFIG")


PACK_FMT_STR = "!BBHLH6s"
CONNECT_TIMEOUT = 5
SEND_RECEIVE_TIMEOUT = 5


def send_json_obj_206(json_obj, msg_type, req_id=99):
    """Hàm chung gửi lệnh tới robot SEER"""
    try:
        # Nếu không có JSON (cancel/resume/pause), để payload rỗng
        if json_obj is None:
            json_bytes = b""
        else:
            json_bytes = json.dumps(json_obj).encode("utf-8")
        json_len = len(json_bytes)

        header = struct.pack(
            PACK_FMT_STR,
            0x5A,      # fixed
            0x01,      # fixed
            req_id,    # request id
            json_len,  # data length
            msg_type,  # msgType
            b"\x00" * 6
        )

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.settimeout(CONNECT_TIMEOUT)
            sock.connect((ROBOT_IP, ROBOT_PORT_NAVIGATION))
            sock.settimeout(SEND_RECEIVE_TIMEOUT)

            sock.sendall(header + json_bytes)
            print(f"📤 Đã gửi req_id={req_id}, msg_type={hex(msg_type)} JSON={json_obj}")

            # Nhận phản hồi từ robot
            resp_header = sock.recv(16)
            _, _, _, data_len, resp_msg_type, _ = struct.unpack(PACK_FMT_STR, resp_header)
            print(f"📥 Header phản hồi: msg_type={hex(resp_msg_type)}, data_len={data_len}")

            if data_len > 0:
                resp_payload = sock.recv(data_len)
                try:
                    resp_json = json.loads(resp_payload.decode("utf-8"))
                    print(f"📥 Payload JSON: {resp_json}")
                    return resp_json
                except Exception:
                    print(f"📥 Payload raw: {resp_payload}")
                    return resp_payload
    except Exception as e:
        print(f"❌ Lỗi khi gửi lệnh: {e}")
        return None


def send_json_obj_207(json_obj, msg_type, req_id=99):
    """Gửi lệnh tới robot SEER"""
    try:
        # Nếu không có JSON (ví dụ cancel/resume), để payload rỗng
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
            sock.connect((ROBOT_IP, ROBOT_PORT_CONFIG))
            sock.settimeout(SEND_RECEIVE_TIMEOUT)

            sock.sendall(header + json_bytes)
            print(f"📤 Đã gửi với req_id={req_id}, msg_type={msg_type}")
            print(f"   JSON = {json_obj}")

            # Nhận phản hồi từ robot
            resp_header = sock.recv(16)
            _, _, _, data_len, resp_msg_type, _ = struct.unpack(PACK_FMT_STR, resp_header)
            print(f"📥 Nhận phản hồi header: msg_type={resp_msg_type}, data_len={data_len}")

            if data_len > 0:
                resp_payload = sock.recv(data_len)
                try:
                    resp_json = json.loads(resp_payload.decode('utf-8'))
                    print(f"📥 Payload JSON: {resp_json}")
                except Exception:
                    print(f"📥 Payload raw: {resp_payload}")
    except Exception as e:
        print(f"❌ Lỗi khi gửi lệnh: {e}")

# ==== Các API tiện ích ====
def cancel_task(req_id=1):
    return send_json_obj_206(None, msg_type=3003, req_id=req_id)

def pause_task(req_id=2):
    return send_json_obj_206(None, msg_type=3001, req_id=req_id)

def resume_task(req_id=3):
    return send_json_obj_206(None, msg_type=3002, req_id=req_id)

def delete_emg(req_id=4):
    return send_json_obj_207(None, msg_type=4009, req_id=req_id)

if __name__ == "__main__":
    # Ví dụ gọi thử
    cancel_task()
    # pause_task()
    # resume_task()
    # delete_emg()
    
