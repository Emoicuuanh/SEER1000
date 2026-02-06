import socket
import struct
import json
import time

IP = '192.86.8.101'
PORT_SEND = 19206
PACK_FMT_STR = '!BBHLH6s'
CONNECT_TIMEOUT = 5
SEND_RECEIVE_TIMEOUT = 5

# Hàm gửi lệnh chung
def send_json_obj(json_obj, msg_type=3051, req_id=99):
    try:
        json_bytes = json.dumps(json_obj).encode('utf-8')
        json_len = len(json_bytes)

        header = struct.pack(PACK_FMT_STR, 0x5A, 0x01, req_id, json_len, msg_type, b'\x00' * 6)

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.settimeout(CONNECT_TIMEOUT)
            sock.connect((IP, PORT_SEND))
            sock.settimeout(SEND_RECEIVE_TIMEOUT)

            sock.sendall(header + json_bytes)
            print(f"📤 Đã gửi Operation với req_id={req_id}")

            # Nhận phản hồi đơn giản
            resp_header = sock.recv(16)
            _, _, _, data_len, _, _ = struct.unpack(PACK_FMT_STR, resp_header)
            if data_len > 0:
                resp_data = sock.recv(data_len)
                print(f"📥 Phản hồi: {resp_data.decode('utf-8', errors='ignore')}")
    except Exception as e:
        print(f"❌ Lỗi khi gửi lệnh: {e}")


def send_operation_task(operation_name, task_id="op_12345678"):
    json_obj = {
        "id": "SELF_POSITION",
        "source_id": "SELF_POSITION",
        "task_id": task_id,
        "operation": operation_name
    }
    send_json_obj(json_obj, msg_type=3051, req_id=200)


if __name__ == "__main__":

    send_operation_task("JackUnload", task_id="12345678abcdefgh") #JackLoad
