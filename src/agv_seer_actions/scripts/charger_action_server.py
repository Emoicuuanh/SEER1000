#!/usr/bin/env python3
import json
import os
import yaml
import math
import numpy as np
import rospy
import rospkg
import actionlib
from std_stamped_msgs.msg import MissionAction, MissionGoal, MissionResult, MissionFeedback
import socket
import struct
import uuid
import copy
import time
import tf.transformations as tf_trans
from std_stamped_msgs.msg import StringStamped
from geometry_msgs.msg import PoseStamped, Point, Quaternion
import sys

common_func_dir = os.path.join(
    rospkg.RosPack().get_path("agv_common_library"), "scripts"
)
if not os.path.isdir(common_func_dir):
    common_func_dir = os.path.join(
        rospkg.RosPack().get_path("agv_common_library"), "release"
    )
sys.path.insert(0, common_func_dir)

from common_function import (
    EnumString,
    lockup_pose,
    offset_pose_x,
    offset_pose_yaw,
    SENSOR_DEACTIVATE,
    SENSOR_ACTIVATE,
    delta_angle,
    dict_to_obj,
    merge_two_dicts,
    print_debug,
    print_info,
    print_warn,
    print_error,
    obj_to_dict,
    offset_pose_xy_theta,
    distance_two_pose,
    YamlDumper,
    distance_two_points,
)

common_seer_func = os.path.join(
    rospkg.RosPack().get_path("agv_seer_common_library"), "scripts"
)
sys.path.insert(0, common_seer_func)

from function_common import *


class MainState(EnumString):
    NONE = -1
    INIT = 0
    DOCKING_TO_CHARGE = 1
    DONE = 2
    EMG_AGV = 5
    DOCKING_CHARGE_EMG = 6
    MOVE_PRE_TO_CHARGE = 4


"""
  #####  #          #     #####   #####
 #     # #         # #   #     # #     #
 #       #        #   #  #       #
 #       #       #     #  #####   #####
 #       #       #######       #       #
 #     # #       #     # #     # #     #
  #####  ####### #     #  #####   #####

"""
class ChargeActionServer:
    def __init__(self):
        """Khởi tạo Hub Action Server."""
        rospy.init_node('charge_action_server', anonymous=True)
        
        # Lấy đường dẫn file cấu hình từ tham số ROS
        self.robot_config_file = rospy.get_param('~robot_config_file', '')
        if not self._load_config(self.robot_config_file):
            rospy.logerr("Failed to load configuration, shutting down.")
            rospy.signal_shutdown("Configuration load failed")
            return
        rospy.loginfo(f"robot_config_file: {self.robot_config_file}")
        
        # Get agv_name from server_config
        self.agv_name = self.server_config.get("agv_name", "")
        rospy.loginfo(f"agv_name: {self.agv_name}")

        if not self.agv_name:
            rospy.logerr("agv_name is not defined in robot_config.yaml, shutting down.")
            rospy.signal_shutdown("agv_name not defined")
            return
        
        self._initialize_variables()

        self.status_code = -1
        self.emg_status = False

        self.robot_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/status_code', StringStamped, self.status_callback
        )

        self.emg_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/robot_status', StringStamped, self.emg_callback
        )
        # khởi tạo json send to charger
        template_path = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "cfg/3051_send_move_template.json"
        )
        try:
            with open(template_path, 'r', encoding='utf-8') as f:
                self.template = json.load(f)
        except Exception as e:
            rospy.logerr(f"Failed to load JSON template {template_path}: {e}")
            raise

        # Khởi tạo action server
        self._action_name = f"/{self.agv_name}/docking_charger"
        self._as = actionlib.SimpleActionServer(
            self._action_name,
            MissionAction,
            execute_cb=self.execute_cb,
            auto_start=False
        )
        self._as.start()
        rospy.loginfo(f"Khởi động ChargeActionServer tại {self._action_name}")
        
        rospy.on_shutdown(self._shutdown)
    """
    .########.##.....##.##....##..######..########.####..#######..##....##
    .##.......##.....##.###...##.##....##....##.....##..##.....##.###...##
    .##.......##.....##.####..##.##..........##.....##..##.....##.####..##
    .######...##.....##.##.##.##.##..........##.....##..##.....##.##.##.##
    .##.......##.....##.##..####.##..........##.....##..##.....##.##..####
    .##.......##.....##.##...###.##....##....##.....##..##.....##.##...###
    .##........#######..##....##..######.....##....####..#######..##....##
    """

    def _initialize_variables(self):
        """Khởi tạo các biến từ file cấu hình."""
        cfg = self.server_config
        self.ROBOT_IP = cfg.get("ROBOT_IP")
        self.CHARGE_ADDRESS = cfg.get("CHARGE_ADDRESS")
        self.ROBOT_PORT_POST = cfg.get("ROBOT_PORT_POST")
        self.ROBOT_PORT_STATUS = cfg.get("ROBOT_PORT_STATUS")
        self.ROBOT_PORT_NAVIGATION = cfg.get("ROBOT_PORT_NAVIGATION")
        self.SOCKET_TIMEOUT = cfg.get("CONNECT_TIMEOUT", 5)
        self.SEND_RECEIVE_TIMEOUT = cfg.get("SEND_RECEIVE_TIMEOUT", 5)
        self.PACK_FMT_STR = cfg.get("PACK_FMT_STR", "!BBHII6s")
        self.TASK_STATUS_MAP = cfg.get("TASK_STATUS_MAP", {"completed": 4, "paused": 3, "error": -1})
        self.JSON_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "agv_status.json")
        rospy.loginfo("Action Charge started")

    def _load_config(self, robot_config_file):
        """Tải cấu hình robot từ file YAML."""
        if not robot_config_file:
            rospy.logerr("No robot config file specified")
            return False
        try:
            with open(robot_config_file, 'r') as file:
                self.server_config = yaml.safe_load(file)
            return bool(self.server_config)
        except Exception as e:
            rospy.logerr(f"Failed to load configuration from {robot_config_file}: {e}")
            return False

    def status_callback(self, msg):
        """Callback xử lý dữ liệu từ topic status_code."""
        try:
            self.status_code = int(msg.data)
        except ValueError as e:
            rospy.logerr(f"Error parsing status_code: {e}")
            self.status_code = -1

    def emg_callback(self, msg):
        """Callback xử lý dữ liệu từ topic robot_status để lấy giá trị emergency."""
        try:
            robot_status_dict = json.loads(msg.data)
            emergency_status = robot_status_dict.get("detail_status", {}).get("emergency", False)
            # Gán giá trị emergency vào self.emg_status
            self.emg_status = emergency_status            
        except Exception as e:
            rospy.logerr(f"Unexpected error in emg_callback: {e}")
            self.emg_status = None

    def send_json_obj(self, json_obj, msg_type=3051, req_id=99):
        """Gửi JSON tới robot SEER."""
        try:
            json_bytes = json.dumps(json_obj).encode('utf-8')
            json_len = len(json_bytes)

            header = struct.pack(self.PACK_FMT_STR, 0x5A, 0x01, req_id, json_len, msg_type, b'\x00' * 6)

            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.settimeout(self.SOCKET_TIMEOUT)
                rospy.loginfo(f"Connecting to {self.ROBOT_IP}:{self.ROBOT_PORT_NAVIGATION}")
                sock.connect((self.ROBOT_IP, self.ROBOT_PORT_NAVIGATION))
                sock.settimeout(self.SEND_RECEIVE_TIMEOUT)

                sock.sendall(header + json_bytes)
                rospy.loginfo(f"📤 Sent command with req_id={req_id}")

                # Nhận phản hồi
                resp_header = sock.recv(16)
                _, _, _, data_len, _, _ = struct.unpack(self.PACK_FMT_STR, resp_header)
                if data_len > 0:
                    _ = sock.recv(data_len)  # Bỏ qua nội dung phản hồi
        except Exception as e:
            rospy.logerr(f"❌ Error sending command to {self.ROBOT_IP}:{self.ROBOT_PORT_NAVIGATION}: {e}")
            raise
    """

     ###### #    # ######  ####  #    # ##### ######          ####  #####
     #       #  #  #      #    # #    #   #   #              #    # #    #
     #####    ##   #####  #      #    #   #   #####          #      #####
     #        ##   #      #      #    #   #   #              #      #    #
     #       #  #  #      #    # #    #   #   #              #    # #    #
     ###### #    # ######  ####   ####    #   ######          ####  #####
                                                     #######
    """
    def execute_cb(self, goal):
        """Xử lý goal từ action client."""
        feedback = MissionFeedback()
        result = MissionResult()
        rate = rospy.Rate(10)
        _state = MainState.INIT
        try:
            # Nhiệm vụ 1: Di chuyển tới sạc
            _state_when_error = MainState.NONE
            _state_when_emg_agv = MainState.NONE

            """
             ######  ######  #######     #####  #     #    #    ######   #####  #######
             #     # #     # #          #     # #     #   # #   #     # #     # #
             #     # #     # #          #       #     #  #   #  #     # #       #
             ######  ######  #####      #       ####### #     # ######  #  #### #####
             #       #   #   #          #       #     # ####### #   #   #     # #
             #       #    #  #          #     # #     # #     # #    #  #     # #
             #       #     # #######     #####  #     # #     # #     #  #####  #######

            """ 
            mission_data = json.loads(goal.mission_json)
            # rospy.logerr(f"Received mission data: {mission_data}")
            try:
                pos_data = mission_data["position"]

                # Trường hợp 1: có lồng "position" con
                if isinstance(pos_data.get("position"), dict):
                    rospy.loginfo(" Detected nested position format (position.position.x)")
                    charge_x = pos_data["position"]["x"]
                    charge_y = pos_data["position"]["y"]
                    ori_data = pos_data.get("orientation", {"x": 0, "y": 0, "z": 0, "w": 1})

                # Trường hợp 2: position phẳng
                else:
                    rospy.loginfo(" Detected flat position format (position.x)")
                    charge_x = pos_data["x"]
                    charge_y = pos_data["y"]
                    ori_data = pos_data.get("orientation", {"x": 0, "y": 0, "z": 0, "w": 1})

            except Exception as e:
                rospy.logwarn(f"Primary position parse failed: {e}")
                # Thử trường hợp đặc biệt khác (VD: chỉ có waiting_position)
                try:
                    rospy.loginfo("Trying waiting_position format...")
                    pos_data = mission_data["waiting_position"]
                    charge_x = pos_data["x"]
                    charge_y = pos_data["y"]
                    ori_data = {"x": 0, "y": 0, "z": 0, "w": 1}
                except Exception as e2:
                    rospy.logerr(f" Failed to parse mission data: {e2}")
                    return

            # --- LẤY ORIENTATION ---
            qx = ori_data["x"]
            qy = ori_data["y"]
            qz = ori_data["z"]
            qw = ori_data["w"]

            # --- CHUYỂN SANG YAW ---
            (roll, pitch, yaw) = tf_trans.euler_from_quaternion([qx, qy, qz, qw])

            # --- TÍNH ĐIỂM TRƯỚC SẠC (lùi 0.75m) ---
            distance_pre = 0.6
            pre_hub_x = charge_x + distance_pre * math.cos(yaw)
            pre_hub_y = charge_y + distance_pre * math.sin(yaw)

            # --- HƯỚNG ROBOT TẠI ĐIỂM TRƯỚC SẠC ---
            pre_hub_theta = -((yaw + math.pi) % (2 * math.pi) - math.pi)

            reachAngle = 0.05
            reachDist = 0.02
            backMode = 0 
            
            while not rospy.is_shutdown():
                if _state == MainState.INIT:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state INIT")
                    _state = MainState.MOVE_PRE_TO_CHARGE                       
                elif _state == MainState.MOVE_PRE_TO_CHARGE:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state MOVE_PRE_TO_CHARGE")
                    _state = MainState.DOCKING_TO_CHARGE 
                    
                    """
                        ######  #######  #####  #    # ### #     #  #####
                        #     # #     # #     # #   #   #  ##    # #     #
                        #     # #     # #       #  #    #  # #   # #
                        #     # #     # #       ###     #  #  #  # #  ####
                        #     # #     # #       #  #    #  #   # # #     #
                        #     # #     # #     # #   #   #  #    ## #     #
                        ######  #######  #####  #    # ### #     #  #####

                    """  
                elif _state == MainState.DOCKING_TO_CHARGE:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state DOCKING_TO_CHARGE")
                    # Nhiệm vụ 3: Docking vào sạc
                    json_moving_charge = {
                        "id": f"{self.CHARGE_ADDRESS }",
                        "source_id": "SELF_POSITION",
                        "task_id": f"{int(time.time())}",
                        "method": "backward",
                        "recognize": True,
                        "recfile": f"charger/charger_camel1000.charger"
                    }
                    self.status_code = -2
                    pre_status = int(self.status_code)
                    self.send_json_obj(json_moving_charge, msg_type=3051, req_id=223)
                    # time.sleep(2)
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during docking to charge: status={self.status_code}, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        if self.emg_status:
                            _state_when_error = _state
                            _state = MainState.EMG_AGV
                            break
                        if self._as.is_preempt_requested():
                            feedback.feedback = f"Mission preempted during moving to charge, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during moving to charge")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for moving to charge: {status}")
                        if status == 4 and status != pre_status:
                            feedback.feedback = f"Completed moving to charge at charge {self.CHARGE_ADDRESS}, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"✅ moving to charge completed")
                            pre_status = status
                            # Nhiệm vụ SET DO
                            # time.sleep(1)
                            # SET OFF DO7
                            json_set_DO = {
                                "script_name": "syspy/setDO.py",
                                "script_args": {
                                    "DO": [
                                    {
                                        "id": 7,
                                        "status": False
                                    },

                                    ]
                                },
                                "operation": "Script",
                                "id": "SELF_POSITION",
                                "source_id": "SELF_POSITION",
                                "task_id": "12344321"
                            }
                            self.send_json_obj(json_set_DO, msg_type=3051, req_id=252)
                            rate.sleep()
                            _state = MainState.DONE
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during moving to charge: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                        else:
                            pre_status = status
                        rate.sleep()
                        """
                         ####### #     #  #####
                         #       ##   ## #     #
                         #       # # # # #
                         #####   #  #  # #  ####
                         #       #     # #     #
                         #       #     # #     #
                         ####### #     #  #####

                        """
                elif _state == MainState.EMG_AGV:
                    rospy.logwarn_throttle(2.0, f"Thuc hien state EMG_AGV")
                    if self.emg_status:
                        rospy.logwarn("⛔ EMG_AGV active — AGV is in emergency stop!")
                        continue
                    # Khi tín hiệu EMG đã được gỡ bỏ (OFF)
                    else:
                        rospy.logwarn("✅ EMG_AGV cleared — Resuming task...")
                        delete_emg()
                        self.emg_status = False
                        _state = MainState.DOCKING_CHARGE_EMG
                        continue
                elif _state == MainState.DOCKING_CHARGE_EMG:
                    rospy.logwarn_throttle(2.0, f"Thuc hien state DOCKING_CHARGE_EMG")
                    json_obj_backward = {
                        "script_name": "syspy/goPath.py",
                        "script_args": {
                            "x": pre_hub_x,
                            "y": pre_hub_y,
                            "theta": pre_hub_theta,
                            "reachAngle": 0.003,
                            "reachDist": 0.03,
                            "backMode": 0,
                            "max_speed": 0.1,
                            "coordinate": "world"
                        },
                        "operation": "Script",
                        "id": "SELF_POSITION",
                        "source_id": "SELF_POSITION",
                        "task_id": str(int(time.time()) + 1025)
                    }
                    # Gửi lệnh tới robot
                    self.send_json_obj(json_obj_backward, msg_type=3051, req_id = 56782)
                    pause_task()
                    pre_status = int(self.status_code)
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during docking charge EMG: status={self.status_code}, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        if self.emg_status:
                            _state_when_error = _state
                            _state = MainState.EMG_AGV
                            break
                        if self._as.is_preempt_requested():
                            feedback.feedback = f"Mission preempted during moving to pre charge, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during moving to pre charge")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = int(self.status_code)
                        # rospy.loginfo(f"Checking status for moving to pre charge: {status}")
                        if status == 4 and status != pre_status:
                            feedback.feedback = f"Completed moving to pre charge at charge {self.CHARGE_ADDRESS }, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"✅ moving to pre charge completed")
                            pre_status = status
                            _state = MainState.DOCKING_TO_CHARGE 
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during moving to pre charge : status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.logerr(f"Failed during moving to pre charge : status={status}")
                            self._as.set_aborted(MissionResult(success=False))
                            return
                        else:
                            pre_status = status
                        rate.sleep()
                elif _state == MainState.DONE:
                    rospy.loginfo("All tasks completed successfully.")
                    # time.sleep(3)
                    break
            """
            .########.########.########.########..########.....###.....######..##....##
            .##.......##.......##.......##.....##.##.....##...##.##...##....##.##...##.
            .##.......##.......##.......##.....##.##.....##..##...##..##.......##..##..
            .######...######...######...##.....##.########..##.....##.##.......#####...
            .##.......##.......##.......##.....##.##.....##.#########.##.......##..##..
            .##.......##.......##.......##.....##.##.....##.##.....##.##....##.##...##.
            .##.......########.########.########..########..##.....##..######..##....##
            """
            # Feedback và result cuối cùng
            feedback.feedback = f"Mission completed: moving charge {self.CHARGE_ADDRESS} and action charge, Success: True"
            self._as.publish_feedback(feedback)
            rospy.loginfo(f"Mission completed: charge {self.CHARGE_ADDRESS} and action action charge")
            result.success = True
            self._as.set_succeeded(result)

        except json.JSONDecodeError as e:
            feedback.feedback = f"Error processing mission: JSON decode error: {str(e)}, Success: False"
            self._as.publish_feedback(feedback)
            rospy.logerr(f"Error processing mission: JSON decode error: {str(e)}")
            self._as.set_aborted(result)
        except Exception as e:
            feedback.feedback = f"Error processing mission: {str(e)}, Success: False"
            self._as.publish_feedback(feedback)
            rospy.logerr(f"Error processing mission: {str(e)}")
            self._as.set_aborted(result)

    def _shutdown(self):
        """Xử lý khi node tắt."""
        rospy.loginfo("Đang tắt ChargeActionServer.")

    def run(self):
        """Chạy vòng lặp chính."""
        rospy.spin()

if __name__ == '__main__':
    try:
        server = ChargeActionServer()
        server.run()
    except rospy.ROSInterruptException:
        pass