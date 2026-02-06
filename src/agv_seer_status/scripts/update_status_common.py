#!/usr/bin/env python3
import socket
import struct
import json
import time
import yaml
import os
import rospy
import math
import rospkg

from std_stamped_msgs.msg import StringStamped
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from sensor_msgs.msg import BatteryState


   ####   #         ##     ####    ####
  #    #  #        #  #   #    #  #    #
  #       #       #    #  #       #
  #       #       ######   ###     ###
  #    #  #       #    #      #       #
   ####   ######  #    #  ####    ####

class RobotStatusPublisher:

    def __init__(self):
        """Initialize the control system with configuration and ROS setup."""
        rospy.init_node('robot_status_publisher', anonymous=True)
        self.robot_config_file_path = rospy.get_param('~robot_config_file')

        # Flag to reset cancel_mission_flag when mission_manager signals done
        self.cancel_mission_done = False
        self._mission_cancel_done_topic = None

        # Track running mission id from mission_manager
        self.running_mission_id = ""
        self._mission_manager_status_topic = None


        if not self._load_config(self.robot_config_file_path):
            rospy.logerr("Failed to load configuration, shutting down.")
            return
        print(f"robot_config_file: {self.robot_config_file_path}")
        
        # Get agv_name from server_config
        self.agv_name = self.server_config.get("agv_name", "")
        print(f"agv_name: {self.agv_name}")

        if not self.agv_name:
            rospy.logerr("agv_name is not defined in robot_config.yaml, shutting down.")
            return
        self._initialize_variables()
        # Subscribe to mission_cancel_done topic
        self._mission_cancel_done_topic = f'/{self.agv_name}/mission_cancel_done'
        rospy.Subscriber(self._mission_cancel_done_topic, StringStamped, self._cancel_done_callback)

        # Subscribe to mission_manager_status to get running_mission_id
        self._mission_manager_status_topic = f'/{self.agv_name}/mission_manager_status'
        rospy.Subscriber(self._mission_manager_status_topic, StringStamped, self._mission_manager_status_callback)

    def _mission_manager_status_callback(self, msg):
        try:
            data = json.loads(msg.data)
            self.running_mission_id = data.get("running_mission_id", "")
        except Exception as e:
            rospy.logwarn(f"[update_status_common] Failed to parse mission_manager_status: {e}")

    def _cancel_done_callback(self, msg):
        if msg.data == "done":
            rospy.loginfo("[update_status_common] Received mission_cancel_done signal, reset cancel_mission_flag")
            self.cancel_mission_done = True
        
    def _initialize_variables(self):
        # Load config
        cfg = self.server_config

        self.ROBOT_IP = cfg.get("ROBOT_IP")
        print(f"ROBOT_IP: {self.ROBOT_IP}")
        self.ROBOT_PORT_POST = cfg.get("ROBOT_PORT_POST")
        self.ROBOT_PORT_STATUS = cfg.get("ROBOT_PORT_STATUS")
        self.SOCKET_TIMEOUT = cfg.get("CONNECT_TIMEOUT", 5)
        self.PACK_FMT_STR = cfg.get("PACK_FMT_STR")
        self.TASK_STATUS_MAP = cfg.get("TASK_STATUS_MAP")
        self.JSON_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "agv_status.json")

        # Initialize publisher
        self.robot_status_pub  = rospy.Publisher(f'/{self.agv_name}/robot_status', StringStamped, queue_size=1)

        self.robot_mode_pub  = rospy.Publisher(f'/{self.agv_name}/robot_mode', StringStamped, queue_size=1)

        self.robot_pose_pub   = rospy.Publisher(f'/{self.agv_name}/robot_pose', PoseStamped, queue_size=1)

        self.battery_status_pub = rospy.Publisher(f'/{self.agv_name}/battery_status', BatteryState, queue_size=1)
        
        self.status_code_pub = rospy.Publisher(f'/{self.agv_name}/status_code', StringStamped, queue_size=5) ### trang thai hoat dong

        self.jack_status = rospy.Publisher(f'/{self.agv_name}/jack_status', StringStamped, queue_size=10) ### jack

        self.agv_io_pub = rospy.Publisher(f'/{self.agv_name}/agv_io', StringStamped, queue_size=10) ### IO

        self.cancel_mission_pub = rospy.Publisher(f'/{self.agv_name}/cancel_mission_flag', StringStamped, queue_size=5) ### cancel mission flag
        
        rospy.loginfo("Robot Status Publisher started")

    def _load_config(self, robot_config_file):
        # """Load robot configuration from YAML file."""
        config_path = robot_config_file
        try:
            with open(config_path, 'r') as file:
                self.server_config = yaml.safe_load(file)
            return bool(self.server_config)
        except Exception as e:
            rospy.logerr(f"Failed to load configuration from {config_path}: {e}")
            return False
        
    def connect_socket(self, ip, port, timeout, retries=10, delay=5):
        for attempt in range(retries):
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(timeout)
                sock.connect((ip, port))
                return sock
            except Exception as e:
                rospy.logwarn(f"Connection attempt {attempt + 1}/{retries} failed: {e}")
                time.sleep(delay)
        raise ConnectionError(f"Failed to connect to {ip}:{port} after {retries} retries")

    def read_msg(self, sock, msg_type_req, msg_type_res, payload=None):
        if payload is None:
            json_bytes = b''
            data_len = 0
        else:
            json_bytes = json.dumps(payload, ensure_ascii=False).encode('utf-8')
            data_len = len(json_bytes)

        req_header = struct.pack(self.PACK_FMT_STR, 0x5A, 0x01, 1, data_len, msg_type_req, b'\x00'*6)
        sock.sendall(req_header + json_bytes)

        header = sock.recv(16)
        if len(header) < 16:
            rospy.logwarn(f"Received incomplete header: got {len(header)} bytes, expected 16 bytes")
            return None

        _, _, _, data_len, msg_type, _ = struct.unpack(self.PACK_FMT_STR, header)
        if msg_type != msg_type_res:
            rospy.logwarn(f"Message type mismatch: got {msg_type}, expected {msg_type_res}")
            return None

        data = sock.recv(data_len)
        if len(data) < data_len:
            rospy.logwarn(f"Received incomplete data: got {len(data)} bytes, expected {data_len} bytes")
            return None
        try:
            return json.loads(data.decode('utf-8'))
        except json.JSONDecodeError as e:
            rospy.logwarn(f"JSON decode error: {e}")
            return None


    def read_robot_status(self, sock):
        try:
            # --- Đọc liên tục cho đến khi thấy magic 0x5A ---
            header = b''
            while True:
                chunk = sock.recv(1)
                if not chunk:
                    raise ConnectionError("Socket closed or no data while searching for magic byte")
                if chunk[0] == 0x5A:  # tìm thấy magic
                    header = chunk
                    break

            # Đọc nốt 15 byte còn lại của header
            while len(header) < 16:
                chunk = sock.recv(16 - len(header))
                if not chunk:
                    raise ConnectionError("Socket closed while reading header")
                header += chunk

            # --- Giải mã header ---
            try:
                magic, version, req_id, data_len, msg_type, _ = struct.unpack(self.PACK_FMT_STR, header)
            except struct.error as e:
                raise ConnectionError(f"Header unpack error: {e}")

            # --- Validate ---
            if data_len <= 0 or data_len > 10**6:
                raise ConnectionError(f"Invalid data_len={data_len}, bỏ qua gói tin")

            # --- Đọc payload ---
            data = b''
            while len(data) < data_len:
                chunk = sock.recv(data_len - len(data))
                if not chunk:
                    raise ConnectionError("Socket closed while reading payload")
                data += chunk

            # --- Parse JSON ---
            try:
                json_data = json.loads(data.decode('utf-8'))
            except (json.JSONDecodeError, UnicodeDecodeError) as e:
                raise ConnectionError(f"JSON decode error: {e}")

            return json_data

        except socket.timeout:
            raise ConnectionError("Socket read timeout")

        except Exception as e:
            # Các lỗi khác (ví dụ mất mạng, OSError)
            raise ConnectionError(f"Exception in read_robot_status: {e}")

  #####   #    #  #    #
  #    #  #    #  ##   #
  #####   #    #  # ## #
  #  #    #    #  #  # #
  #   #   #    #  #   ##
  #    #   ####   #    #
  

    def run(self):
        rate = rospy.Rate(10)
        sock = None
        sock_task = None
        mode_status_value = None
        cancel_mission_flag = False
        last_status_code = None
        cancel_flag_sent = False
        cancel_flag_start_time = None
        cancel_flag_duration = 5.0  # seconds

        while not rospy.is_shutdown():
            try:
                # --- (1) Tự động kết nối lại nếu socket bị None hoặc đóng ---
                if sock is None:
                    rospy.logwarn("🔌 Reconnecting to POST port...")
                    sock = self.connect_socket(self.ROBOT_IP, self.ROBOT_PORT_POST, self.SOCKET_TIMEOUT)
                    rospy.loginfo(f"✅ Connected to POST {self.ROBOT_IP}:{self.ROBOT_PORT_POST}")

                if sock_task is None:
                    rospy.logwarn("🔌 Reconnecting to STATUS port...")
                    sock_task = self.connect_socket(self.ROBOT_IP, self.ROBOT_PORT_STATUS, self.SOCKET_TIMEOUT)
                    rospy.loginfo(f"✅ Connected to STATUS {self.ROBOT_IP}:{self.ROBOT_PORT_STATUS}")

                json_data = self.read_robot_status(sock)
                if not json_data:
                    rospy.logwarn("No data received from robot")
                    continue

                filtered_data = json_data.copy()

                status_code = -1

                if json_data.get("emergency") is True or json_data.get("blocked") is True:
                    filtered_data["task_status"] = "EMG"
                elif "task_status" in filtered_data:
                    try:
                        status_code = int(filtered_data["task_status"])
                        filtered_data["task_status"] = self.TASK_STATUS_MAP.get(status_code, f"UNKNOWN({status_code})")
                    except Exception as e:
                        rospy.logwarn(f"Invalid task_status: {filtered_data.get('task_status')} ({e})")
                else:
                    filtered_data["task_status"] = "UNKNOWN"

                # --- Improved cancel mission flag logic ---
                # Detect rising edge of status_code==6 (cancel)
                now = time.time()
                
                # ✅ CHỈ XỬ LÝ CANCEL KHI CÓ MISSION ĐANG CHẠY
                has_running_mission = bool(self.running_mission_id)
                
                if status_code == 6 and not self.cancel_mission_done and has_running_mission:
                    if last_status_code != 6 and not cancel_flag_sent:
                        rospy.logwarn(f"[CANCEL_EDGE] Mission cancel detected (status_code=6). Mission ID: {self.running_mission_id}. Hold flag for {cancel_flag_duration}s.")
                        cancel_flag_sent = True
                        cancel_flag_start_time = now
                        cancel_mission_flag = True
                    elif cancel_flag_sent and cancel_flag_start_time is not None and (now - cancel_flag_start_time) < cancel_flag_duration:
                        # Đang trong thời gian hold 5s
                        cancel_mission_flag = True
                    elif cancel_flag_sent and cancel_flag_start_time is not None and (now - cancel_flag_start_time) >= cancel_flag_duration:
                        # ✅ HẾT 5s: TẮT FLAG VÀ RESET cancel_flag_sent
                        rospy.loginfo("[CANCEL_TIMEOUT] Cancel flag expired after 5s, resetting")
                        cancel_mission_flag = False
                        cancel_flag_sent = False
                        cancel_flag_start_time = None
                    else:
                        cancel_mission_flag = False
                else:
                    # status_code != 6 HOẶC cancel_mission_done == True HOẶC không có mission
                    cancel_mission_flag = False
                    cancel_flag_sent = False
                    cancel_flag_start_time = None
                    if status_code != 6:
                        self.cancel_mission_done = False  # Reset khi status_code trở lại bình thường
                
                last_status_code = status_code
                
                # Log để debug
                if cancel_mission_flag:
                    rospy.logwarn_throttle(2, f"[CANCEL_FLAG] Active - Mission: {self.running_mission_id}, Time elapsed: {now - cancel_flag_start_time:.1f}s")

                # Publish cancel mission flag liên tục (10 Hz)
                cancel_msg = StringStamped()
                cancel_msg.stamp = rospy.Time.now()
                cancel_msg.data = "true" if cancel_mission_flag else "false"
                self.cancel_mission_pub.publish(cancel_msg)

                #####   #    #  ####    #       ######   ####   #    #
                #    #  #    #  #   #   #         ##    #    #  #    #
                #    #  #    #  ####    #         ##    #       ######
                #####   #    #  #   #   #         ##     ###    #    #
                #       #    #  #   #   #         ##        #   #    #
                #        ####   ####    ######  ######  ####    #    #

                # ----------------------------

                # Lấy thông tin DI6
                # True = Auto, false = Manual
                raw_data = json.loads(filtered_data["data"]) if isinstance(filtered_data.get("data"), str) else filtered_data
                di6_status = False
                if "DI" in raw_data:
                    for d in raw_data["DI"]:
                        if d.get("id") == 6:
                            di6_status = bool(d.get("status", False))
                            break

                mode_robot = "AUTO" if di6_status else "MANUAL" 
                # mode_robot = "AUTO" # fake


                # Lấy thông tin IO
                if "DI" in filtered_data:
                    io_payload = {"DI": filtered_data["DI"]}
                    io_msg = StringStamped()
                    io_msg.stamp = rospy.Time.now()
                    io_msg.data = json.dumps(io_payload, ensure_ascii=False)

                # Lấy thông tin robot_status   
                detail_dict = {
                    # "task_status": str(filtered_data.get("task_status", "")),
                    # "target_id": str(filtered_data.get("target_id", "")),
                    "current_map": str(filtered_data.get("current_map", "")),
                    "vehicle_id": self.agv_name,
                    "mode_robot": mode_robot,  
                    # "target_point": list(filtered_data.get("target_point") or [0.0, 0.0, 0.0]),
                    "odom_moved": float(filtered_data.get("odo", 0.0)),
                    # "reloc_status": float(filtered_data.get("reloc_status", 1.0)),
                    # "loadmap_status": int(filtered_data.get("loadmap_status", 1)),
                    # "task_type": int(filtered_data.get("task_type", 0)),

                    "charging": bool(filtered_data.get("charging", False)),
                    "emergency": bool(filtered_data.get("emergency", False)),
                    "blocked": bool(filtered_data.get("blocked", False)),
                    "manual_charge": bool(filtered_data.get("manual_charge", False)),
                    "auto_charge": bool(filtered_data.get("auto_charge", False)),

                    "errors": [
                        json.dumps(err, ensure_ascii=False)
                        for err in (filtered_data.get("errors") or [])
                    ],
                    "motor_err": [
                        bool(motor.get("err", False))
                        for motor in (filtered_data.get("motor_info") or [])
                    ],
                }

                # RobotStatus
                robot_status_dict = {
                    "status": str(filtered_data.get("task_status", "")),
                    "detail_status": detail_dict
                }

                # Publish dưới dạng JSON StringStamped
                string_robot_status_msg = StringStamped()
                string_robot_status_msg.stamp = rospy.Time.now()
                string_robot_status_msg.data = json.dumps(robot_status_dict, ensure_ascii=False)


                # RobotMode
                robot_mode_msg = StringStamped()
                robot_mode_msg.stamp = rospy.Time.now()
                robot_mode_msg.data = detail_dict["mode_robot"]

                # RobotPose
                pose_stamped = PoseStamped()
                pose_stamped.header.stamp = rospy.Time.now()
                pose_stamped.header.frame_id = "map"

                x = float(filtered_data.get("x", 0.0))
                y = float(filtered_data.get("y", 0.0))
                yaw = float(filtered_data.get("angle", 0.0))

                pose_stamped.pose.position = Point(x=x, y=y, z=0.0)
                qz = math.sin(yaw / 2.0)
                qw = math.cos(yaw / 2.0)
                pose_stamped.pose.orientation = Quaternion(x=0.0, y=0.0, z=qz, w=qw)

                # BatteryStatus
                battery_state_msg = BatteryState()
                battery_state_msg.header.stamp = rospy.Time.now()
                battery_state_msg.header.frame_id = "base_link"  

                battery_state_msg.percentage = float(filtered_data.get("battery_level"))*100
                battery_state_msg.voltage = float(filtered_data.get("voltage"))
                battery_state_msg.current = float(filtered_data.get("current"))


                # Publish lên topic
                self.robot_status_pub.publish(string_robot_status_msg)
                self.robot_mode_pub.publish(robot_mode_msg)
                self.robot_pose_pub.publish(pose_stamped)
                self.battery_status_pub.publish(battery_state_msg)
                self.agv_io_pub.publish(io_msg)



                status_code_msg = StringStamped()
                status_code_msg.stamp = rospy.Time.now()
                status_code_msg.data = str(status_code)
                self.status_code_pub.publish(status_code_msg)
                
                # jack
                jack_info = filtered_data.get("jack", {})
                jack_isFull = jack_info.get("jack_isFull", {})

                jack_msg = StringStamped()
                jack_msg.stamp = rospy.Time.now()
                jack_msg.data = str(jack_isFull)
                self.jack_status.publish(jack_msg)
                rospy.loginfo_throttle(2, "Update respone data from AGV done")

            except (socket.timeout, ConnectionError, OSError) as e:
                rospy.logerr(f"⚠️ Socket connection lost: {e}")
                # --- Đóng và đặt lại để reconnect ---
                if sock:
                    sock.close()
                    sock = None
                if sock_task:
                    sock_task.close()
                    sock_task = None
                rospy.logwarn(f"🔁 Reconnecting after 3s...")
                time.sleep(3)

            except Exception as e:
                rospy.logerr(f"❌ Unexpected error: {e}")
                time.sleep(2)

            rate.sleep()

if __name__ == '__main__':
    try:
        publisher = RobotStatusPublisher()
        publisher.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("Robot status publisher node shut down")

