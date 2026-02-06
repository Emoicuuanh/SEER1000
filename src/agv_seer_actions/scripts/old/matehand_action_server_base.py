#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import os
import yaml
import math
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
from std_stamped_msgs.srv import UpdateCart
from geometry_msgs.msg import PoseStamped, Point, Quaternion, Twist, Pose, PoseWithCovarianceStamped
from std_stamped_msgs.srv import StringService, StringServiceResponse
from enum import Enum
from std_msgs.msg import Int16MultiArray
import sys
import requests
import random



from std_stamped_msgs.msg import (
    StringAction,
    StringStamped,
    StringResult,
    StringFeedback,
    StringGoal,
    Int8Stamped,
    EmptyStamped,
)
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
    SEND_DOCKING_HUB = 0
    DOCKING_TO_HUB = 1
    CHECK_CART = 2
    LIFT_MAX = 3
    LIFT_MIN = 4
    DONE = 8
    MOVING_ERROR = 10
    PAUSED = 12
    WAITING = 13
    SEND_GOTO_WAITING = 14
    GOING_TO_WAITING = 15
    SEND_GOTO_OUT_OF_HUB = 23
    GOING_TO_OUT_OF_HUB = 24
    MOVING_DISCONNECTED = 28
    INIT = 29
    LIFT_POSITION_WRONG = 30
    NO_CART = 31
    OPTICAL_SENSOR_ERROR = 32
    EMG_AGV = 33
    EMG_MATEHAN = 34
    LIFT_MIN_END = 36
    LIFT_MIN_FIRST = 37
    LIFT_MAX_FIRST = 38
    LECH_TAM = 39
    ALIGNMENT_SENSOR = 40
    RESET_AGV_WHEN_EMG_MATEHAN = 41
    LIFT_MAX_EMG = 42
    LIFT_MIN_EMG = 43
    UPDATE_CART_ERROR = 44
    UNABLE_PLACE_CART = 47
    WRONG_CART = 48
    COLLISION_POSSIBLE = 50
    ROTATE_TO_GOAL_ANGLE = 51
    READ_CART_ERROR = 52
    SPIN_CART = 54
    CART_HOME = 55
    RESUME_TASK_AFTER_EMG = 56
    LIFT_MAX_END = 57
    GOING_TO_OUT_OF_HUB_EMG = 58
    COMMUNICATE_MATEHAN = 59
    GOING_TO_OUT_OF_AFTER_HUB_EMG = 60
    SEND_DOCKING_HUB_EMG = 61
    DOCKING_TO_HUB_EMG = 62
    GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN = 63

class RobotMode(Enum):
    AUTO = "auto"
    MANUAL = "manual"
    UNKNOWN = "unknown"

class RunType(Enum):
    NONE = -1
    GO_NOMAL = 0
    GO_DOCKING = 1
    GO_OUT_DOCKING = 2
    STOP_ACCURACY = 3
    STOP_BY_CROSS_LINE = 4


PICK = 1
PLACE = 0
ON = 1
OFF = 0
LIFT_UP = 1
LIFT_DOWN = 2

FORWARD = 1
BACKWARD = 0

FAKE_QR_CODE = True
USE_TF_LIDAR = 1
USE_TF_QR_CODE = 0
"""
..######..##..........###.....######...######.
.##....##.##.........##.##...##....##.##....##
.##.......##........##...##..##.......##......
.##.......##.......##.....##..######...######.
.##.......##.......#########.......##.......##
.##....##.##.......##.....##.##....##.##....##
..######..########.##.....##..######...######.
"""
class MatehanAction(object):
    def __init__(self):
        """Khởi tạo matehand Action Server."""
        rospy.init_node('matehand_action_server', anonymous=True)
        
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
        self.api_url = self.server_config["server_address"]
        self.header = {
            "X-Parse-Application-Id": "APPLICATION_ID",
            "X-Parse-Master-Key": "YOUR_MASTER_KEY",
            "Content-Type": "application/json",
        }
        if not self.agv_name:
            rospy.logerr("agv_name is not defined in robot_config.yaml, shutting down.")
            rospy.signal_shutdown("agv_name not defined")
            return
        
        self.data = self.agv_name
        self._initialize_variables()

        """
        ..######..##.....##.########................########..##.....##.########.
        .##....##.##.....##.##.....##...............##.....##.##.....##.##.....##
        .##.......##.....##.##.....##...............##.....##.##.....##.##.....##
        ..######..##.....##.########.....#######....########..##.....##.########.
        .......##.##.....##.##.....##...............##........##.....##.##.....##
        .##....##.##.....##.##.....##...............##........##.....##.##.....##
        ..######...#######..########................##.........#######..########.
        """
        # init
        self.jack_status = None
        self.status_code = -1
        self.current_pose = None  # Lưu vị trí hiện tại của robot

        # PUB
        self.fastech_control_pub = rospy.Publisher(
            f"/{self.agv_name}/fastech_control_multiarray", Int16MultiArray, queue_size=10
        )

        # Subscriber

        self.jack_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/jack_status', StringStamped, self.jack_callback
        )

        self.robot_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/status_code', StringStamped, self.status_callback
        )
        
        self.emg_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/robot_status', StringStamped, self.emg_callback
        )
        
        # Subscribe robot_mode để detect AUTO/MANUAL
        self.robot_mode_sub = rospy.Subscriber(
            f'/{self.agv_name}/robot_status', StringStamped, self.robot_mode_callback
        )
        
        # Subscribe robot_pose để lấy vị trí hiện tại cho việc tính khoảng cách lùi
        self.robot_pose_sub = rospy.Subscriber(
            f'/{self.agv_name}/robot_pose', PoseStamped, self.robot_pose_callback
        )
        rospy.Subscriber(
            f"/{self.agv_name}/fastech_input", Int16MultiArray, self.optical_sensor_cb
        )
        # rospy.Subscriber(
        #     f"/{self.agv_name}/fastech_input_gui", Int16MultiArray, self.optical_sensor_cb
        # )
        rospy.Subscriber(
            f"/{self.agv_name}/fastech_output", Int16MultiArray, self.read_fastech_output_cb
        )

        # Khởi tạo action server
        self._action_name = f"/{self.agv_name}/matehand"
        self._as = actionlib.SimpleActionServer(
            self._action_name,
            MissionAction,
            execute_cb=self.execute_cb,
            auto_start=False
        )
        self._as.start()
        self._feedback = MissionFeedback()
        self._result   = MissionResult()
        rospy.loginfo(f"Khởi động MatehandActionServer tại {self._action_name}")
        
        rospy.on_shutdown(self._shutdown)

        # Timer for continuous publishing (every 25ms)
        self.data_optical = Int16MultiArray()
        self.data_optical.data = [0, 0, 0, 0, 0, 0, 0, 0]
        self._fastech_pub_timer = rospy.Timer(rospy.Duration(0.5), self._timer_publish_fastech)
        
        # Bật động cơ nâng hạ
        # self.enable_motors()

    def _timer_publish_fastech(self, event):
        try:
            self.fastech_control_pub.publish(self.data_optical)
        except Exception as e:
            rospy.logerr(f"Timer publish failed: {e}")

    def _initialize_variables(self):
        """Khởi tạo các biến từ file cấu hình."""
        cfg = self.server_config
        self.ROBOT_IP = cfg.get("ROBOT_IP")
        self.ROBOT_PORT_POST = cfg.get("ROBOT_PORT_POST")
        self.ROBOT_PORT_ROBUST = cfg.get("ROBOT_PORT_ROBUST")
        self.ROBOT_PORT_STATUS = cfg.get("ROBOT_PORT_STATUS")
        self.ROBOT_PORT_NAVIGATION = cfg.get("ROBOT_PORT_NAVIGATION")
        self.SOCKET_TIMEOUT = cfg.get("CONNECT_TIMEOUT", 5)
        self.SEND_RECEIVE_TIMEOUT = cfg.get("SEND_RECEIVE_TIMEOUT", 5)
        self.PACK_FMT_STR = cfg.get("PACK_FMT_STR", "!BBHII6s")
        self.TASK_STATUS_MAP = cfg.get("TASK_STATUS_MAP", {"completed": 4, "paused": 3, "error": -1})
        self.JSON_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "agv_status.json")
        
        self.emg_status = True
        self.type_lift = LIFT_UP
        self.liftup_finish = False
        self.liftup_finish_first_check = False
        self.liftdown_finish = False
        self.liftdown_finish_first_check = False
        self.detect_vrack = False
        self.enable_safety = True
        self.vel_move_base = 0.0
        self.digial_input = Int16MultiArray()
        self.read_fastech_value_fb = [0, 0, 0, 0, 0, 0, 0, 0]
        self.digial_input.data = [0, 0, 0, 0, 0, 0, 0, 0]
        self.lift_msg = Int8Stamped()
        self.disable_qr_code_msg = Int8Stamped()
        self.last_time_get_lift_up = rospy.get_time()
        self.last_time_get_lift_down = rospy.get_time()

        self.emg_matehan_paused = False  
        self.recovering_from_emg = False

        # ===== MODE TRACKING & TASK VALIDITY =====
        self.robot_mode = RobotMode.AUTO  # Giả định ban đầu là AUTO
        self.previous_robot_mode = RobotMode.AUTO
        self.task_valid = True  # Task completion signals chỉ valid khi True
        self.state_before_manual = None  # Lưu state trước khi chuyển MANUAL
        self.auto_mode_start_time = rospy.get_time()  # Thời điểm bắt đầu ở AUTO mode
        self.min_auto_duration = 2.0  # Tối thiểu 2s trong AUTO mode mới accept completion
        self.manual_intervention_flag = False  # Flag đánh dấu đã có can thiệp manual
        
        rospy.loginfo("Action matehand started")

    """
    .########.##.....##.##....##..######..########.####..#######..##....##
    .##.......##.....##.###...##.##....##....##.....##..##.....##.###...##
    .##.......##.....##.####..##.##..........##.....##..##.....##.####..##
    .######...##.....##.##.##.##.##..........##.....##..##.....##.##.##.##
    .##.......##.....##.##..####.##..........##.....##..##.....##.##..####
    .##.......##.....##.##...###.##....##....##.....##..##.....##.##...###
    .##........#######..##....##..######.....##....####..#######..##....##
    """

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

    def jack_callback(self, msg):
        """Callback xử lý dữ liệu từ topic jack_status."""
        try:
            self.jack_status = str(msg.data)
        except ValueError as e:
            rospy.logerr(f"Error parsing jack_status: {e}")
            self.jack_status = None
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
    
    def robot_mode_callback(self, msg):
        """Callback xử lý mode change (AUTO/MANUAL) từ robot_status."""
        try:
            robot_status_dict = json.loads(msg.data)
            # Lấy mode từ robot_status, có thể là "auto", "manual", etc.
            mode_str = robot_status_dict.get("detail_status", {}).get("mode", "auto").lower()
            
            # Parse mode
            if "auto" in mode_str:
                new_mode = RobotMode.AUTO
            elif "manual" in mode_str:
                new_mode = RobotMode.MANUAL
            else:
                new_mode = RobotMode.UNKNOWN
            
            # Detect mode change
            if new_mode != self.robot_mode:
                self._handle_mode_change(self.robot_mode, new_mode)
                self.previous_robot_mode = self.robot_mode
                self.robot_mode = new_mode
                
        except Exception as e:
            rospy.logerr(f"Error in robot_mode_callback: {e}")
    
    def _handle_mode_change(self, old_mode, new_mode):
        """Xử lý khi có mode change."""
        rospy.logwarn(f"🔄 MODE CHANGE: {old_mode.value} → {new_mode.value}")
        
        # Case 1: AUTO → MANUAL
        if old_mode == RobotMode.AUTO and new_mode == RobotMode.MANUAL:
            rospy.logwarn("⚠️ Chuyển từ AUTO → MANUAL: Invalidating task state")
            self.task_valid = False
            self.manual_intervention_flag = True
            # Pause robot tại vị trí hiện tại
            self._pause_robot_at_current_position()
            rospy.logwarn("❌ Task completion signals sẽ bị REJECT cho đến khi quay lại AUTO")
        
        # Case 2: MANUAL → AUTO
        elif old_mode == RobotMode.MANUAL and new_mode == RobotMode.AUTO:
            rospy.logwarn("✅ Chuyển từ MANUAL → AUTO: Resetting task validity")
            self.task_valid = True
            self.auto_mode_start_time = rospy.get_time()
            rospy.loginfo(f"⏱️ Auto mode timer reset. Cần ít nhất {self.min_auto_duration}s trong AUTO để accept completion")
    
    def _pause_robot_at_current_position(self):
        """Gửi lệnh pause/stop robot tại vị trí hiện tại."""
        try:
            # Gửi lệnh stop di chuyển qua API SEER
            stop_cmd = {
                "dist": 0.0,
                "vx": 0.0,
                "vy": 0.0,
                "mode": 0  # Stop mode
            }
            self.send_json_obj(stop_cmd, msg_type=3055, req_id=9999)
            rospy.loginfo("🛑 Đã gửi lệnh stop robot tại vị trí hiện tại")
        except Exception as e:
            rospy.logerr(f"❌ Lỗi khi pause robot: {e}")
    
    def _is_task_completion_valid(self, action_name=""):
        """
        Kiểm tra xem task completion signal có hợp lệ không.
        Returns: (valid, reason_if_invalid)
        """
        # Check 1: Phải ở AUTO mode
        if self.robot_mode != RobotMode.AUTO:
            reason = f"Robot đang ở {self.robot_mode.value} mode, không phải AUTO"
            rospy.logwarn(f"❌ [{action_name}] Completion REJECTED: {reason}")
            return False, reason
        
        # Check 2: Task phải valid (không bị invalidate bởi mode change)
        if not self.task_valid:
            reason = "Task đã bị invalidate do mode change trước đó"
            rospy.logwarn(f"❌ [{action_name}] Completion REJECTED: {reason}")
            return False, reason
        
        # Check 3: Phải ở AUTO mode đủ lâu (tránh false positive)
        auto_duration = rospy.get_time() - self.auto_mode_start_time
        if auto_duration < self.min_auto_duration:
            reason = f"Chỉ ở AUTO mode {auto_duration:.1f}s (cần ít nhất {self.min_auto_duration}s)"
            rospy.logwarn(f"❌ [{action_name}] Completion REJECTED: {reason}")
            return False, reason
        
        # Check 4: Nếu có manual intervention flag, cần reset lại task
        if self.manual_intervention_flag:
            reason = "Có manual intervention trước đó, cần restart task"
            rospy.logwarn(f"❌ [{action_name}] Completion REJECTED: {reason}")
            return False, reason
        
        # Tất cả checks pass
        rospy.loginfo(f"✅ [{action_name}] Completion ACCEPTED (AUTO mode, valid task, {auto_duration:.1f}s duration)")
        return True, ""
    def enable_motors(self):
        # motors = ["left", "right", "lift", "spin"] # con 1000 so 1
        motors = ["lift", "spin"] 
        for motor_name in motors:
            json_obj = {
                "motor_name": motor_name,
                "enable": True
            }
            try:
                self.send_json_motor(json_obj, msg_type=6201, req_id=200 + motors.index(motor_name))
                rospy.loginfo(f"✅ Đã gửi lệnh bật động cơ: {motor_name}")
            except Exception as e:
                rospy.logerr(f"❌ Lỗi khi bật động cơ {motor_name}: {e}")
    def send_json_motor(self, json_obj, msg_type=6201, req_id=299):
            """Gửi JSON tới robot SEER."""
            try:
                json_bytes = json.dumps(json_obj).encode('utf-8')
                json_len = len(json_bytes)

                header = struct.pack(self.PACK_FMT_STR, 0x5A, 0x01, req_id, json_len, msg_type, b'\x00' * 6)

                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                    sock.settimeout(self.SOCKET_TIMEOUT)
                    # rospy.loginfo(f"Connecting to {self.ROBOT_IP}:{self.ROBOT_PORT_NAVIGATION}")
                    sock.connect((self.ROBOT_IP, self.ROBOT_PORT_ROBUST))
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

    def robot_pose_callback(self, msg):
        """Callback để lấy vị trí hiện tại của robot."""
        try:
            self.current_pose = {
                'x': msg.pose.position.x,
                'y': msg.pose.position.y,
                'z': msg.pose.position.z
            }
        except Exception as e:
            rospy.logerr(f"Error in robot_pose_callback: {e}")
            self.current_pose = None

    def status_callback(self, msg):
        """Callback xử lý dữ liệu từ topic status_code."""
        try:
            self.status_code = int(msg.data)
        except ValueError as e:
            rospy.logerr(f"Error parsing status_code: {e}")
            self.status_code = -1

    def send_feedback(self, action, msg):
        self._feedback.feedback = msg
        action.publish_feedback(self._feedback)

    def optical_sensor_cb(self, msg):
        self.digial_input = msg

    def read_fastech_output_cb(self, msg):
        self.read_fastech_value_fb = list(msg.data)

    def upDateCart(self, type, name, cell, cart_no, lot_no):
        data = {
            "function": "UPDATE_CART",
            "type": type,
            "name": name,
            "cell": cell,
            "cart": cart_no,
            "lot": lot_no,
        }
        try:
            response = requests.post(
                self.api_url + "functions/agvapi",
                data=json.dumps(data),
                headers=self.header,
                timeout=1,
            )  # TOCHECK
            _temp = json.loads(response.text)
            print_debug(_temp)
            if _temp["result"] == "OK":
                return True
            else:
                return False
        except requests.exceptions.RequestException as e:
            rospy.logerr_throttle(10.0, e)
            return False

    def confirm_jack_task(self, operation_name, task_id):
        """Gửi lệnh operation (JackLoad/JackUnload)."""
        json_obj = {
            "id": "SELF_POSITION",
            "source_id": "SELF_POSITION",
            "task_id": task_id,
            "operation": operation_name
        }
        self.send_json_obj(json_obj, msg_type=3051, req_id=(23455))

    def spin_jack(self, angle_spin, task_id="454998"):
        """Gửi lệnh quay cart"""
        spin_cmd = {
            # "increase_spin_angle": 1.57,   # dương- quay thêm (ngược chiều kim đồng hồ)
            "robot_spin_angle": angle_spin,     # quay trong  trong robot frame
            # "global_spin_angle": 0     # quay trong global frame
            # "AutoSpinToZeroInUnload": False, # tham số thay đổi di chuyên giữ hướng bàn nâng
            # "AutoSpinToZero": False,
            "spin_direction": 0            # 0 = gần nhất # 1 là ngược chiều  # -1 là cùng chiều
        }
        self.send_json_obj(spin_cmd, msg_type=3051, req_id=1256)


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
    ....########.##.....##.########..######..##.....##.########.########
    ....##........##...##..##.......##....##.##.....##....##....##......
    ....##.........##.##...##.......##.......##.....##....##....##......
    ....######......###....######...##.......##.....##....##....######..
    ....##.........##.##...##.......##.......##.....##....##....##......
    ....##........##...##..##.......##....##.##.....##....##....##......
    ....########.##.....##.########..######...#######.....##....########
    """

    def execute_cb(self, goal):
        """Xử lý goal từ action client."""
        feedback = MissionFeedback()
        result = MissionResult()
        rate = rospy.Rate(10)
        rospy.loginfo("Recieved Goal")
        try:
            """
            .########..########....###....########......######....#######.....###....##......
            .##.....##.##.........##.##...##.....##....##....##..##.....##...##.##...##......
            .##.....##.##........##...##..##.....##....##........##.....##..##...##..##......
            .########..######...##.....##.##.....##....##...####.##.....##.##.....##.##......
            .##...##...##.......#########.##.....##....##....##..##.....##.#########.##......
            .##....##..##.......##.....##.##.....##....##....##..##.....##.##.....##.##......
            .##.....##.########.##.....##.########......######....#######..##.....##.########
            """
            mission_data = json.loads(goal.mission_json)
            pick_or_place = mission_data.get("pick_or_place")

            # Map action load/unload
            if pick_or_place:
                goal_type = PICK
                action_type = "JackLoad"
            else:
                goal_type = PLACE
                action_type = "JackUnload"

            position = mission_data.get("position", {})
            waypoint = mission_data.get("waiting_position", {})
            name_matehand = mission_data.get("name")
            cell = mission_data.get("cell")
            cart = mission_data.get("cart")
            lot = mission_data.get("lot")
            pre_matehand_x = waypoint.get("x")
            pre_matehand_y = waypoint.get("y")
            x = position.get("x")
            y = position.get("y")
            self.type = "MATEHAN"
            self.name = name_matehand
            self.cell = cell
            self.cart = cart
            self.lot = lot
            # matehand_name = position.get("name") # doc tu goal
            matehand_name = name_matehand
            # spin_pre_cart = mission_data.get("spin_cart") # gia su doc tu goal
            spin_pre_cart = "True" # co quay card khong ?
            # angle_spin = mission_data.get("angle_spin") # goc quay cart
            angle_spin = 1.57
            # Kiểm tra param
            
            if pick_or_place is None:
                feedback.feedback = "No valid action Load or Unload"
                self._as.publish_feedback(feedback)
                rospy.logerr("No valid position found in mission JSON")
                self._as.set_aborted(MissionResult(success=False))
                return
            """

              ####  #    # ######  ####  #    #         #   ##    ####  #    #
             #    # #    # #      #    # #   #          #  #  #  #    # #   #
             #      ###### #####  #      ####           # #    # #      ####
             #      #    # #      #      #  #           # ###### #      #  #
             #    # #    # #      #    # #   #     #    # #    # #    # #   #
              ####  #    # ######  ####  #    #     ####  #    #  ####  #    #

            """
            # Nhiệm vụ 1: Kiểm tra và điều chỉnh trạng thái bàn nâng
            while self.jack_status is None and not rospy.is_shutdown():
                rospy.logwarn("Đang chờ dữ liệu jack status...")
                rospy.sleep(0.2)

            if self.jack_status is None:
                rospy.logerr("Jack status vẫn chưa có dữ liệu sau 5 giây!")
            else:
                pre_status = self.status_code
                if action_type == "JackLoad" and self.jack_status == "True":
                    # Bàn nâng đang nâng, cần hạ trước khi vào matehand để nâng
                    rospy.loginfo("Hạ bàn nâng trước khi nâng hàng")
                    self.confirm_jack_task("JackUnload", task_id=str(34453))
                    while not rospy.is_shutdown():
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during JackUnload, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during JackUnload")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for JackUnload: {status}")
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed JackUnload before docking, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ JackUnload completed")
                            pre_status = status
                            _state = MainState.INIT
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.1)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status == -1:  # Lỗi
                            feedback.feedback = f"Failed during JackLoad: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                        else:
                            pre_status = status
                        rate.sleep()

                elif action_type == "JackUnload" and self.jack_status == "False":
                    # Bàn nâng đang hạ, cần nâng trước khi vào matehand để hạ
                    rospy.loginfo("Nâng bàn nâng trước khi hạ hàng")
                    self.confirm_jack_task("JackLoad", task_id=str(45545))
                    while not rospy.is_shutdown():
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during JackLoad, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during JackLoad")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed JackLoad before docking, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ JackLoad completed")
                            pre_status = status
                            _state = MainState.INIT
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.1)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during JackLoad: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                        else:
                            pre_status = status
                        rate.sleep()

            rospy.loginfo("Bàn nâng đã ở trạng thái phù hợp")
            _state = MainState.INIT
            # Nhiệm vụ 2: MATEHAND
            # COMMUNICATE
            rospy.loginfo("Begin commnicate matehand")
            self.data_optical = Int16MultiArray()
            self.data_optical.data = [0, 0, 0, 0, 0, 0, 0, 0]
            r = rospy.Rate(15)
            success = False
            _state = MainState.INIT
            _prev_state = MainState.NONE
            _state_when_pause = MainState.NONE
            _state_when_error = MainState.NONE
            _state_bf_error = MainState.NONE
            _state_when_emg_matehan = MainState.NONE

            self.last_pub_fastech_control = rospy.get_time()
            last_time_pub_safety_job = rospy.get_time()

            """
            .########..##.....##.##....##
            .##.....##.##.....##.###...##
            .##.....##.##.....##.####..##
            .########..##.....##.##.##.##
            .##...##...##.....##.##..####
            .##....##..##.....##.##...###
            .##.....##..#######..##....##
            """
            while not rospy.is_shutdown():
                # print(f"data: {self.digial_input}")
                # State INIT
                if _state == MainState.INIT:
                    rospy.loginfo(f"Thuc hien state INIT")
                    if self.digial_input.data[4] == ON:
                        _state_when_error = _state
                        _state_when_emg_matehan = _state
                        _state_when_emg_agv = _state
                        _state = MainState.EMG_MATEHAN
                    _state = MainState.SEND_GOTO_WAITING

                # State: SEND_GOTO_WAITING
                elif _state == MainState.SEND_GOTO_WAITING:
                    rospy.loginfo(f"Thuc hien state SEND_GOTO_WAITING")
                    self.data_optical.data = [0, 0, 0, 0, 0, 0, 0, 0]
                    if self.data_optical.data != self.read_fastech_value_fb:
                        rospy.logwarn("self.data_optical: {}".format(self.data_optical.data))
                        rospy.logwarn(
                            "read_fastech_value_fb: {}".format(
                                self.read_fastech_value_fb
                            )
                        )
                        # if rospy.get_time() - self.last_pub_fastech_control >= 0.5:
                        self.fastech_control_pub.publish(self.data_optical)
                        self.last_pub_fastech_control = rospy.get_time()
                    else:
                        self.last_moving_control_fb = rospy.get_time()
                        _state = MainState.GOING_TO_WAITING

                # State: GOING_TO_WAITING
                elif _state == MainState.GOING_TO_WAITING:
                    rospy.loginfo(f"Thuc hien state GOING_TO_WAITING")
                    # rospy.loginfo(f"Digital input: {self.digial_input.data}")
                    if self.digial_input.data[4] == ON:
                        _state_when_error = _state
                        _state = MainState.EMG_MATEHAN
                        continue
                    elif rospy.get_time() - self.last_moving_control_fb >= 5.0:
                        rospy.logerr("Moving pre matehand expired time, next state")
                    rospy.loginfo(f"Completed GOING_TO_WAITING")
                    _state = MainState.SEND_DOCKING_HUB

                # State: SEND_DOCKING_HUB
                elif _state == MainState.SEND_DOCKING_HUB:
                    if not hasattr(self, "last_log_time"):
                        self.last_log_time = 0
                    # if time.time() - self.last_log_time >= 2:
                    #     rospy.loginfo("state SEND_DOCKING_HUB")
                    #     self.last_log_time = time.time()
                    try:
                        # rospy.loginfo(f"Digital input: {self.digial_input.data}")
                        # sẵn sàng giao tiếp với matehand
                        if self.digial_input.data[0] == ON:
                            #  SET OUTPUT 1 = ON robot đã đến điểm
                            rospy.logwarn_throttle(2.0,"Reached waitpoint pre matehand")
                            # cập nhật đến vị trí chờ
                            self.data_optical.data[0] = 1
                            # cập nhật có hàng hay không trên xe
                            if goal_type == PLACE:
                                    # SET OUTPUT 2 = ON
                                self.data_optical.data[1] = 1
                            else:
                                #   SET OUTPUT 2 = OFF
                                self.data_optical.data[1] = 0
                            # Bật tín hiệu đi vào máy
                            # SET OUTPUT 3 = ON
                            self.data_optical.data[2] = 1
                            # Tín hiệu cho phép vào máy từ matehand
                            if self.digial_input.data[1] == ON:
                                # SET OUTPUT 1 = OFF
                                # Tắt tín hiệu đã đến vị trí chờ
                                self.data_optical.data[0] = 0
                                # rospy.loginfo(f"Data input after SEND_DOCKING_HUB: {self.digial_input.data}")
                                self.last_moving_control_fb = rospy.get_time()
                                _state = MainState.SPIN_CART
                        else:
                            rospy.logwarn_throttle(3, f"Sensor not ready")
                        if self.digial_input.data[4] == ON:
                            rospy.sleep(0.5)
                            _state_when_emg_matehan = _state
                            _state_when_error = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            rospy.logwarn(f"Matendhan EMG before DOCKING_TO_HUB")
                            continue
                    except Exception as e:
                        rospy.logerr(f"Error processing mission in SEND_DOCKING_HUB: {e}")

                # State: Quay cart
                elif _state == MainState.SPIN_CART:
                    # Thêm logic timeout 2s sau khi gửi lệnh quay cart
                    _state = MainState.DOCKING_TO_HUB
                    time.sleep(1)
                    if spin_pre_cart:
                        rospy.loginfo(f" Quay cart pre matehan")
                        self.spin_jack(angle_spin, task_id="45998")
                        start_spin_time = time.time()
                        entered_spin = False
                        while not rospy.is_shutdown():
                            if self.digial_input.data[4] == ON:
                                _state_when_error = _state
                                _state_when_emg_matehan = _state
                                _state_when_emg_agv = _state
                                _state = MainState.EMG_MATEHAN
                                break
                            if self._as.is_preempt_requested():
                                feedback.feedback = f"Mission preempted during {action_type}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo(f"Mission preempted during {action_type}")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            if status == 2:
                                entered_spin = True
                            if entered_spin:
                                if status == 4 and status != pre_status:  # Hoàn thành
                                    feedback.feedback = f"Completed spin cart, Success: True"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo(f"✅Completed spin cart completed")
                                    pre_status = status
                                    rospy.loginfo("Completed spin cart")
                                    _state = MainState.DOCKING_TO_HUB
                                    break
                                elif status == 3:  # Pause
                                    rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                    while self.status_code == 3 and not rospy.is_shutdown():
                                        rospy.sleep(0.5)
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                elif status in [-1]:  # Tạm dừng hoặc lỗi
                                    feedback.feedback = f"Failed during spin cart, Success: False"
                                    self._as.publish_feedback(feedback)
                                else:
                                    pre_status = status
                                rate.sleep()
                            else:
                                if (time.time() - start_spin_time) > 2.0:
                                    rospy.logwarn("Không phát hiện status_code=2 sau khi gửi lệnh quay cart, bỏ qua và chuyển state tiếp theo!")
                                    _state = MainState.DOCKING_TO_HUB
                                    break
                                rate.sleep()
                    else:
                        rospy.loginfo(f"Kiem tra xong cart truoc matehand, khong quay")
                        _state = MainState.DOCKING_TO_HUB

                    """
                     ######  #######  #####  #    # ### #     #  #####
                     #     # #     # #     # #   #   #  ##    # #     #
                     #     # #     # #       #  #    #  # #   # #
                     #     # #     # #       ###     #  #  #  # #  ####
                     #     # #     # #       #  #    #  #   # # #     #
                     #     # #     # #     # #   #   #  #    ## #     #
                     ######  #######  #####  #    # ### #     #  #####

                    """
                # State: DOCKING_TO_HUB
                elif _state == MainState.DOCKING_TO_HUB:
                    rospy.loginfo(f"Thuc hien state DOCKING_TO_HUB")
                    json_obj_load = {
                        "id": f"{matehand_name}",
                        "source_id": "SELF_POSITION",
                        "task_id": f"{2341}",
                        "recognize": True,
                        "recfile": f"shelf/s0002.shelf"
                    }
                    start_time_pre_matehand = time.time()
                    while not rospy.is_shutdown():
                        # 1️⃣ Chờ matehand accept
                        if (self.digial_input.data[1] == OFF):
                            rospy.logerr_throttle(2.0, f"Waiting matehand accept {action_type} in {matehand_name}")
                            continue
                        # 2️⃣ Khi matehand đã sẵn sàng
                        if (self.digial_input.data[1] == ON):
                            rospy.loginfo(f"Thực hiện {action_type} matehand {matehand_name}")
                            self.send_json_obj(json_obj_load, msg_type=3051, req_id=2220)
                            while not rospy.is_shutdown():
                                if self._as.is_preempt_requested():
                                    feedback.feedback = f"Mission preempted during {action_type}, Success: False"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo(f"Mission preempted during {action_type}")
                                    self._as.set_preempted(MissionResult(success=False))
                                    return
                                status = self.status_code
                                if self.digial_input.data[4] == ON:
                                    _state_when_error = _state
                                    _state_when_emg_matehan = _state
                                    _state_when_emg_agv = _state
                                    _state = MainState.EMG_MATEHAN
                                    break
                                # rospy.loginfo(f"Checking status for {action_type}: {status}")
                                if status == 4 and status != pre_status:  # Hoàn thành
                                    feedback.feedback = f"Completed {action_type} at matehand {matehand_name}, Success: True"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo(f"✅ {action_type} completed")
                                    pre_status = status
                                    rospy.loginfo(f"Set output completed docking to matehand")
                                    # tắt yêu đi vào matehand
                                    self.data_optical.data[2] = 0
                                    # SET OUTPUT 4 = ON
                                    # SET OUTPUT 3 = OFF
                                    # SET OUTPUT 5 = ON
                                    # Bật đã đến vị trí nhả xe
                                    self.data_optical.data[3] = 1
                                    # self.data_optical.data[2] = 0
                                    # tín hiệu yêu cầu nhả xe
                                    self.data_optical.data[4] = 1
                                    self.last_moving_control_fb = rospy.get_time()
                                    _state = MainState.ROTATE_TO_GOAL_ANGLE
                                    break
                                elif status == 3:  # Pause
                                    rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                    while self.status_code == 3 and not rospy.is_shutdown():
                                        rospy.sleep(0.5)
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    continue
                                elif status in [-1]:  # Tạm dừng hoặc lỗi
                                    feedback.feedback = f"Failed during {action_type}: status={status}, Success: False"
                                    self._as.publish_feedback(feedback)
                                else:
                                    pre_status = status
                                rate.sleep()
                            break

                # State: ROTATE_TO_GOAL_ANGLE
                elif _state == MainState.ROTATE_TO_GOAL_ANGLE:
                    _state = MainState.CHECK_CART

                # State: CHECK CART
                elif _state == MainState.CHECK_CART:
                    rospy.loginfo(f"Thuc hien state CHECK_CART")
                    if self.digial_input.data[4] == ON:
                        _state_when_error = _state
                        _state_when_emg_matehan = _state
                        _state_when_emg_agv = _state
                        _state = MainState.EMG_MATEHAN
                        continue

                    start_time_accept_pick_or_place = time.time()
                    while (self.digial_input.data[2] == OFF):
                        rospy.loginfo(f"Waiting matehand accept {action_type} in {matehand_name}")
                        # if (time.time() - start_time_accept_pick_or_place) > 5:
                        #     rospy.logwarn("Đã chờ matehand quá 5 giây rồi!")
                        #     start_time_accept_pick_or_place = time.time()  # reset sau 5s
                        rospy.sleep(0.2) 

                    if goal_type == PICK:
                        rospy.logwarn("goal type: PICK")
                        _state = MainState.LIFT_MAX

                    elif goal_type == PLACE:
                        rospy.logwarn("goal type: PLACE")
                        _state = MainState.LIFT_MIN
                    """
                     #       ### ####### #######
                     #        #  #          #
                     #        #  #          #
                     #        #  #####      #
                     #        #  #          #
                     #        #  #          #
                     ####### ### #          #

                    """
                elif _state == MainState.LIFT_MAX:
                    rospy.loginfo("Thuc hien state LIFT_MAX")
                    if self.digial_input.data[2] == ON:
                        rospy.loginfo("Nâng bàn nâng trong matehand")
                        self.confirm_jack_task("JackLoad", task_id=str(32123))                      
                        rospy.logerr(f"self.status_code tại max: {self.status_code}")
                        while not rospy.is_shutdown():
                            if self.digial_input.data[4] == ON:
                                _state_when_error = _state
                                _state_when_emg_matehan = _state
                                _state_when_emg_agv = _state
                                _state = MainState.EMG_MATEHAN
                                break
                            if self._as.is_preempt_requested():
                                feedback.feedback = "Mission preempted during JackLoad, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("Mission preempted during JackLoad")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            # rospy.logerr(f"self.status_code tại max loop: {self.status_code}")
                            # rospy.logwarn(f"status tại min loop: {status}")
                            if status == 4 and status != pre_status:
                                # ✅ VALIDATE COMPLETION TRƯỚC KHI ACCEPT
                                is_valid, reason = self._is_task_completion_valid("LIFT_MAX")
                                if not is_valid:
                                    rospy.logwarn(f"⚠️ LIFT_MAX completion rejected: {reason}")
                                    rospy.logwarn("⚠️ Ignoring completion signal, waiting for valid state...")
                                    pre_status = status
                                    rate.sleep()
                                    continue
                                
                                feedback.feedback = f"Completed JackLoad in matehand, Success: True"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("✅ JackLoad completed")
                                pre_status = status
                                # Bắn bit như cũ
                                self.data_optical.data[4] = 0
                                self.data_optical.data[5] = 1
                                self.data_optical.data[6] = 1
                                self.data_optical.data[1] = 1
                                # UPDATE CART
                                if self.server_config is not None:
                                    if self.upDateCart(self.type, self.name, self.cell, "", "") and \
                                    self.upDateCart("AGV", self.data, 0, self.cart, self.lot):
                                        _state = MainState.SEND_GOTO_OUT_OF_HUB
                                    else:
                                        rospy.logwarn("UPDATE_CART_ERROR --> RETRY")
                                rospy.loginfo("Nâng xong trong matehand")
                                _state = MainState.SEND_GOTO_OUT_OF_HUB
                                break
                            elif status == 3:
                                rospy.logwarn("⚠️ Task paused, waiting to resume mai mai o day...")
                                resume_task()
                                # while self.status_code == 3 and not rospy.is_shutdown():
                                #     self.confirm_jack_task("JackLoad", task_id=unique_task_id)
                                #     break
                                # rospy.loginfo("✅ Task resumed, continue process...")
                                # continue
                            elif status in [-1]:
                                feedback.feedback = f"Failed during JackLoad: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.logerr(f"Failed during JackLoad: status={status}")
                                # self._as.set_aborted(MissionResult(success=False))
                                # return
                            else:
                                pre_status = status
                            # rate.sleep()

                elif _state == MainState.LIFT_MIN:
                    rospy.loginfo("Thuc hien state LIFT_MIN")
                    rospy.loginfo("Ha bàn nâng trong matehand")
                    if self.digial_input.data[2] == ON:
                        self.confirm_jack_task("JackUnload", task_id=str(34355))
                        while not rospy.is_shutdown():
                            if self.digial_input.data[4] == ON:
                                _state_when_error = _state
                                _state_when_emg_matehan = _state
                                _state_when_emg_agv = _state
                                _state = MainState.EMG_MATEHAN
                                break
                            if self._as.is_preempt_requested():
                                feedback.feedback = "Mission preempted during JackUnload, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("Mission preempted during JackUnload")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            # rospy.logerr(f"self.status_code tại min loop: {self.status_code}")
                            # rospy.logwarn(f"status tại min loop: {status}")
                            if status == 4 and status != pre_status:
                                # ✅ VALIDATE COMPLETION TRƯỚC KHI ACCEPT
                                is_valid, reason = self._is_task_completion_valid("LIFT_MIN")
                                if not is_valid:
                                    rospy.logwarn(f"⚠️ LIFT_MIN completion rejected: {reason}")
                                    rospy.logwarn("⚠️ Ignoring completion signal, waiting for valid state...")
                                    pre_status = status
                                    rate.sleep()
                                    continue
                                
                                feedback.feedback = f"Completed JackUnload in matehand, Success: True"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("✅ JackUnload completed")
                                pre_status = status
                                # Bắn bit như cũ
                                self.data_optical.data[4] = 0
                                self.data_optical.data[5] = 1
                                self.data_optical.data[1] = 0
                                self.data_optical.data[6] = 1
                                # UPDATE CART
                                if self.server_config is not None:
                                    if self.upDateCart(self.type, self.name, self.cell, self.cart, self.lot) and \
                                    self.upDateCart("AGV", self.data, 0, self.cart, self.lot):
                                        _state = MainState.SEND_GOTO_OUT_OF_HUB
                                    else:
                                        rospy.logwarn("UPDATE_CART_ERROR --> RETRY")
                                rospy.loginfo("Ha xong trong matehand")
                                _state = MainState.SEND_GOTO_OUT_OF_HUB
                                break
                            elif status == 3:
                                rospy.logwarn("⚠️ Task paused, waiting to resume. mai mai o day..")
                                resume_task()
                                # while self.status_code == 3 and not rospy.is_shutdown():
                                #     self.confirm_jack_task("JackUnload", task_id=unique_task_id)
                                #     break
                                # rospy.loginfo("✅ Task resumed, continue process...")
                                # continue
                            elif status in [-1]:
                                feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.logerr(f"Failed during JackUnload: status={status}")
                                # self._as.set_aborted(MissionResult(success=False))
                                # return
                            else:
                                pre_status = status
                            # rate.sleep()
                          
                    """
                    #       ### ####### #######    ####### #     #  #####
                    #        #  #          #       #       ##   ## #     #
                    #        #  #          #       #       # # # # #
                    #        #  #####      #       #####   #  #  # #  ####
                    #        #  #          #       #       #     # #     #
                    #        #  #          #       #       #     # #     #
                    ####### ### #          #       ####### #     #  #####

                    """
                # State: LIFT_MIN_END
                elif _state == MainState.LIFT_MIN_END:
                    rospy.loginfo("Ha cart xong ra khoi matehand")
                    rospy.loginfo("Thực hiện LIFT_MIN_END")
                    self.confirm_jack_task("JackUnload", task_id=str(12342))
                    # pause_task()
                    while not rospy.is_shutdown():
                        if self.digial_input.data[4] == ON:
                            _state_when_error = _state
                            _state_when_emg_matehan = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            break
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during back matehand, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for Script: {status}")
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed to waypoint from matehand, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Back matehand completed")
                            pre_status = status
                            self.data_optical.data[1] = 0
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN
                            break
                        elif status == 3:  # Pause
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    rospy.sleep(0.5)
                                rospy.loginfo("✅ Task resumed, continue process...")
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                        else:
                            pre_status = status
                        rate.sleep()
                            
                        if self.digial_input.data[5] == ON:
                            self.data_optical.data[7] = 0
                            if self.data_optical.data != self.read_fastech_value_fb:
                                rospy.logwarn(
                                    "self.data_optical: {}".format(self.data_optical.data)
                                )
                                rospy.logwarn(
                                    "read_fastech_value_fb: {}".format(
                                        self.read_fastech_value_fb
                                    )
                                )
                                # if (
                                #     rospy.get_time() - self.last_pub_fastech_control
                                #     >= 0.5
                                # ):
                                self.fastech_control_pub.publish(self.data_optical)
                                self.last_pub_fastech_control = rospy.get_time()
                            else:
                                _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN

                # State: LIFT_MAX_END
                elif _state == MainState.LIFT_MAX_END:
                    rospy.loginfo("Thực hiện LIFT_MAX_END")
                    self.confirm_jack_task("JackLoad", task_id=str(23344))
                    # pause_task()
                    while not rospy.is_shutdown():
                        if self.digial_input.data[4] == ON:
                            _state_when_error = _state
                            _state_when_emg_matehan = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            break
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during matehand, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted ")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for Script: {status}")
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed liftmax from matehand, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ matehand completed")
                            pre_status = status
                            self.data_optical.data[1] = 1
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN
                            break
                        elif status == 3:  # Pause
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    rospy.sleep(0.5)
                                rospy.loginfo("✅ Task resumed, continue process...")
                                continue
                    if self.digial_input.data[5] == ON:
                        self.data_optical.data[7] = 0
                        if self.data_optical.data != self.read_fastech_value_fb:
                            rospy.logwarn(
                                "self.data_optical: {}".format(self.data_optical.data)
                            )
                            rospy.logwarn(
                                "read_fastech_value_fb: {}".format(
                                    self.read_fastech_value_fb
                                )
                            )
                            # if (
                            #     rospy.get_time() - self.last_pub_fastech_control
                            #     >= 0.5
                            # ):
                            self.fastech_control_pub.publish(self.data_optical)
                            self.last_pub_fastech_control = rospy.get_time()
                        else:
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN

                # State: SEND_GOTO_OUT_OF_HUB
                elif _state == MainState.SEND_GOTO_OUT_OF_HUB:
                    rospy.loginfo(f"state SEND_GOTO_OUT_OF_HUB")
                    self.last_moving_control_fb = rospy.get_time()                        
                    _state = MainState.GOING_TO_OUT_OF_HUB
                    if self.digial_input.data[4] == ON:
                        _state_when_error = _state
                        _state_when_emg_matehan = _state
                        _state_when_emg_agv = _state
                        _state = MainState.EMG_MATEHAN
                        break
                    """
                      #####  #######    ####### #     # #######
                     #     # #     #    #     # #     #    #
                     #       #     #    #     # #     #    #
                     #  #### #     #    #     # #     #    #
                     #     # #     #    #     # #     #    #
                     #     # #     #    #     # #     #    #
                      #####  #######    #######  #####     #

                    """
                # State: GOING_TO_OUT_OF_HUB
                elif _state == MainState.GOING_TO_OUT_OF_HUB:
                    rospy.loginfo(f"state GOING_TO_OUT_OF_HUB")
                    json_obj_out_matehand = {
                        "dist": 1.5,
                        "vx": -0.1,
                        "vy": 0.0,
                        "mode": 1
                    }
                    start_time_out_matehand = time.time()
                    while (self.digial_input.data[3] == OFF):
                        rospy.loginfo(f"Waiting matehand accept go out matehand")
                        rospy.sleep(0.5) 
                    # SET OUTPUT 4 = OFF, 
                    # self.data_optical.data[3] = 0
                    # SET OUTPUT 5 = OFF
                    # self.data_optical.data[4] = 0
                    #   SET OUTPUT 8 = OFF
                    #   SET OUTPUT 7 = OFF
                    #   SET OUTPUT 6 = OFF
                    # tắt tính hiệu đã đến vị trí nhả
                    self.data_optical.data[3] = 0
                    # Tắt tín hiệu yêu cầu lấy/nhả xe
                    self.data_optical.data[5] = 0
                    if (self.digial_input.data[3] == ON):
                        self.data_optical.data[5] = 0
                        self.send_json_obj(json_obj_out_matehand, msg_type=3055, req_id=2537)
                        rospy.loginfo(f"Thực hiện lùi ra từ matehand")
                        pre_status = self.status_code
                        while not rospy.is_shutdown():
                            if self.digial_input.data[4] == ON:
                                _state_when_error = _state
                                _state_when_emg_matehan = _state
                                _state_when_emg_agv = _state
                                _state = MainState.EMG_MATEHAN
                                break
                            if self._as.is_preempt_requested():
                                feedback.feedback = "Mission preempted during back matehand, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("Mission preempted during Script")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            # rospy.loginfo(f"Checking status for Script: {status}")
                            if status == 4 and status != pre_status:  # Hoàn thành
                                feedback.feedback = f"Completed to waypoint from matehand, Success: True"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("✅ Back matehand completed")
                                pre_status = status
                                _state = MainState.CART_HOME
                                break
                            elif status == 3:  # Pause
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    rospy.sleep(0.5)
                                rospy.loginfo("✅ Task resumed, continue process...")
                                continue
                            elif status in [-1]:  # Tạm dừng hoặc lỗi
                                feedback.feedback = f"Failed during Script: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                            else:
                                pre_status = status
                            rate.sleep()
                        if (self.digial_input.data[5] == ON):
                                    self.data_optical.data[7] = 0
                                    if self.data_optical.data != self.read_fastech_value_fb:
                                        rospy.logwarn(
                                            "self.data_optical: {}".format(self.data_optical.data)
                                        )
                                        rospy.logwarn(
                                            "read_fastech_value_fb: {}".format(
                                                self.read_fastech_value_fb
                                            )
                                        )
                                        # if (
                                        #     rospy.get_time() - self.last_pub_fastech_control
                                        #     >= 0.5
                                        # ):
                                        self.fastech_control_pub.publish(self.data_optical)
                                        self.last_pub_fastech_control = rospy.get_time()
                                    else:
                                        _state = MainState.CART_HOME

                # State: Cart_HOME
                elif _state == MainState.CART_HOME:
                    spin_cmd_home = {
                        "robot_spin_angle": 0,     # quay trong  trong robot frame
                        "spin_direction": 0            # 0 = gần nhất # 1 là ngược chiều  # -1 là cùng chiều
                    }
                    self.send_json_obj(spin_cmd_home, msg_type=3051, req_id=12647)
                    rospy.loginfo(f"Thực hiện Cart home")
                    pre_status = self.status_code
                    while not rospy.is_shutdown():
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during Cart home, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Complte Cart home, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Cart home completed")
                            #   SET OUTPUT 8 = OFF
                            #   SET OUTPUT 7 = OFF
                            #   SET OUTPUT 6 = OFF
                            #   bật tín hiệu kết thúc
                            self.data_optical.data[7] = 1
                            # Tắt yêu cầu đi ra
                            self.data_optical.data[6] = 0
                            # tắt tín hiệu nhả xe hoàn thành
                            self.data_optical.data[5] = 0
                            pre_status = status
                            _state = MainState.DONE
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during Script: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                        else:
                            pre_status = status
                        rate.sleep()

                        """
                          #####  ####### ####### #     # #######    ####### #     #  #####
                         #     # #     # #     # #     #    #       #       ##   ## #     #
                         #       #     # #     # #     #    #       #       # # # # #
                         #  #### #     # #     # #     #    #       #####   #  #  # #  ####
                         #     # #     # #     # #     #    #       #       #     # #     #
                         #     # #     # #     # #     #    #       #       #     # #     #
                          #####  ####### #######  #####     #       ####### #     #  #####

                        """
                # State: GOING_TO_OUT_OF_HUB_EMG
                elif _state == MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN:
                    # === TÍNH KHOẢNG CÁCH LÙI ĐỘNG TỪ VỊ TRÍ HIỆN TẠI ĐẾN WAITING_POSITION ===
                    rospy.logwarn(f"[MATEHAND - EMG] Tính khoảng cách lùi từ vị trí hiện tại đến waiting_position")
                    
                    # Tính khoảng cách từ vị trí hiện tại đến waiting_position
                    if self.current_pose and pre_matehand_x is not None and pre_matehand_y is not None:
                        current_x = self.current_pose['x']
                        current_y = self.current_pose['y']
                        
                        # Khoảng cách Euclidean
                        distance_to_waiting = math.sqrt(
                            (pre_matehand_x - current_x)**2 + (pre_matehand_y - current_y)**2
                        )
                        
                        # Đảm bảo lùi ít nhất 0.5m, tối đa 1.5m
                        backup_distance = max(0, min(distance_to_waiting, 1.8))
                        
                        rospy.logwarn(f"[MATEHAND - EMG] Vị trí hiện tại: ({current_x:.2f}, {current_y:.2f})")
                        rospy.logwarn(f"[MATEHAND - EMG] Waiting position: ({pre_matehand_x:.2f}, {pre_matehand_y:.2f})")
                        rospy.logwarn(f"[MATEHAND - EMG] Khoảng cách cần lùi: {backup_distance:.2f}m")
                    else:
                        # Fallback: nếu không có current_pose, dùng khoảng cách mặc định
                        backup_distance = 1.8
                        rospy.logwarn(f"[MATEHAND - EMG] Không có current_pose, dùng khoảng cách mặc định: {backup_distance}m")
                    
                    json_obj_out_matehand = {
                                            "dist": backup_distance,
                                            "vx": -0.1,
                                            "vy": 0.0,
                                            "mode": 1
                                        } 
                    self.send_json_obj(json_obj_out_matehand, msg_type=3055, req_id=25137)
                    rospy.loginfo(f"Thực hiện lùi ra từ matehand")
                    pre_status = self.status_code
                    while not rospy.is_shutdown():
                        if self.digial_input.data[4] == ON:
                            _state_when_error = _state
                            _state_when_emg_matehan = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            break
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during back matehand, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for Script: {status}")
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed to waypoint from matehand, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Back matehand completed")
                            pre_status = status
                            # bật tín hiệu đến vị trí đi vào
                            self.data_optical.data[0] = 1
                            # bật tín hiệu yêu cầu đi vào máy
                            self.data_optical.data[2] = 1
                            _state = MainState.SEND_DOCKING_HUB_EMG
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during Script: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            return
                        else:    
                            pre_status = status
                        rate.sleep()
                    
                    # state GOING_TO_OUT_OF_AFTER_HUB_EMG
                elif _state == MainState.GOING_TO_OUT_OF_AFTER_HUB_EMG:
                    # === TÍNH KHOẢNG CÁCH LÙI ĐỘNG SAU KHI ĐÃ HOÀN THÀNH LIFT ===
                    rospy.logwarn(f"[MATEHAND - EMG AFTER] Tính khoảng cách lùi từ vị trí hiện tại đến waiting_position")
                    
                    # Tính khoảng cách từ vị trí hiện tại đến waiting_position
                    if self.current_pose and pre_matehand_x is not None and pre_matehand_y is not None:
                        current_x = self.current_pose['x']
                        current_y = self.current_pose['y']
                        
                        # Khoảng cách Euclidean
                        distance_to_waiting = math.sqrt(
                            (pre_matehand_x - current_x)**2 + (pre_matehand_y - current_y)**2
                        )
                        
                        # Đảm bảo lùi ít nhất 0.5m, tối đa 2.0m
                        backup_distance = max(0, min(distance_to_waiting, 1.8))
                        
                        rospy.logwarn(f"[MATEHAND - EMG AFTER] Vị trí hiện tại: ({current_x:.2f}, {current_y:.2f})")
                        rospy.logwarn(f"[MATEHAND - EMG AFTER] Waiting position: ({pre_matehand_x:.2f}, {pre_matehand_y:.2f})")
                        rospy.logwarn(f"[MATEHAND - EMG AFTER] Khoảng cách cần lùi: {backup_distance:.2f}m")
                    else:
                        # Fallback: nếu không có current_pose, dùng khoảng cách mặc định
                        backup_distance = 1.8
                        rospy.logwarn(f"[MATEHAND - EMG AFTER] Không có current_pose, dùng khoảng cách mặc định: {backup_distance}m")
                    
                    json_obj_out_matehand = {
                                            "dist": backup_distance,
                                            "vx": -0.1,
                                            "vy": 0.0,
                                            "mode": 1
                                        }
                    # while (self.digial_input.data[3] == OFF or _state_when_emg_matehan == MainState.SEND_GOTO_OUT_OF_HUB):
                    start_time_out_matehand = time.time()
                    while (self.digial_input.data[3] == OFF):
                        rospy.loginfo(f"Waiting matehand accept go out matehand")
                        # if (time.time() - start_time_out_matehand) > 5:
                        #     rospy.logwarn("Time expired waiting matehand accept go out matehand: 5s")
                        #     start_time_out_matehand = time.time()
                        rospy.sleep(0.5) 
                    # SET OUTPUT 4 = OFF, tắt tính hiệu đã đến vị trí nhả
                    self.data_optical.data[3] = 0
                    # SET OUTPUT 5 = OFF, Tắt tín hiệu yêu cầu lấy/nhả xe
                    self.data_optical.data[4] = 0
                    self.send_json_obj(json_obj_out_matehand, msg_type=3055, req_id=25037)
                    # pause_task()
                    rospy.loginfo(f"Thực hiện lùi ra từ matehand")
                    pre_status = self.status_code
                    while not rospy.is_shutdown():
                        if self.digial_input.data[4] == ON:
                            _state_when_error = _state
                            _state_when_emg_matehan = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            break
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during back matehand, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for Script: {status}")
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed to waypoint from matehand, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Back matehand completed")
                            pre_status = status
                            _state = MainState.CART_HOME
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during Script: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            return
                        else:
                            pre_status = status
                        rate.sleep()
                    if (self.digial_input.data[5] == ON):
                        self.data_optical.data[7] = 0
                        if self.data_optical.data != self.read_fastech_value_fb:
                            rospy.logwarn(
                                "self.data_optical: {}".format(self.data_optical.data)
                            )
                            rospy.logwarn(
                                "read_fastech_value_fb: {}".format(
                                    self.read_fastech_value_fb
                                )
                            )
                            # if (
                            #     rospy.get_time() - self.last_pub_fastech_control
                            #     >= 0.5
                            # ):
                            self.fastech_control_pub.publish(self.data_optical)
                            self.last_pub_fastech_control = rospy.get_time()
                        else:
                            _state = MainState.CART_HOME

                elif _state == MainState.SEND_DOCKING_HUB_EMG:
                    rospy.loginfo(f"Thuc hien state SEND_DOCKING_HUB_EMG")
                    try:
                        # rospy.loginfo(f"Digital input: {self.digial_input.data}")
                        if self.digial_input.data[0] == ON:
                            if goal_type == PLACE:
                                    # SET OUTPUT 2 = ON
                                self.data_optical.data[1] = 1
                            else:
                                #   SET OUTPUT 1 = OFF
                                self.data_optical.data[1] = 0
                            
                            if self.digial_input.data[1] == ON:
                                # Tắt tín hiệu đến vị trí đi vào
                                # SET OUTPUT 1 = OFF
                                self.data_optical.data[0] = 0
                                # Tắt tín hiệu đi vào máy matehand
                                self.data_optical.data[2] = 0
                                # rospy.loginfo(f"Data input after SEND_DOCKING_HUB: {self.digial_input.data}")
                                self.last_moving_control_fb = rospy.get_time()
                                _state = MainState.DOCKING_TO_HUB_EMG
                            if self.digial_input.data[4] == ON:
                                rospy.sleep(0.5)
                                _state_when_emg_matehan = _state
                                _state_when_error = _state
                                _state_when_emg_agv = _state
                                _state = MainState.EMG_MATEHAN
                                rospy.logwarn(f"Matendhan EMG before SEND_DOCKING_HUB_EMG")
                                continue
                    except Exception as e:
                        rospy.logerr(f"Error processing mission in SEND_DOCKING_HUB_EMG: {e}")

                # State: DOCKING_TO_HUB_EMG
                elif _state == MainState.DOCKING_TO_HUB_EMG:
                    rospy.loginfo(f"Thuc hien state DOCKING_TO_HUB_EMG")
                    json_obj_load = {
                        "id": f"{matehand_name}",
                        "source_id": "SELF_POSITION",
                        "task_id": f"{5674}",
                        "recognize": True,
                        "recfile": f"shelf/s0002.shelf"
                    }
                    start_time_pre_matehand = time.time()
                    while not rospy.is_shutdown():
                        # 1️⃣ Chờ matehand accept
                        if (self.digial_input.data[1] == OFF):
                            rospy.loginfo(f"Waiting matehand accept {action_type} in {matehand_name}")
                            continue
                        # 2️⃣ Khi matehand đã sẵn sàng
                        if (self.digial_input.data[1] == ON):
                            rospy.loginfo(f"Thực hiện {action_type} matehand {matehand_name}")
                            self.send_json_obj(json_obj_load, msg_type=3051, req_id=2220)
                            pause_task()
                            while not rospy.is_shutdown():
                                if self._as.is_preempt_requested():
                                    feedback.feedback = f"Mission preempted during {action_type}, Success: False"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo(f"Mission preempted during {action_type}")
                                    self._as.set_preempted(MissionResult(success=False))
                                    return
                                status = self.status_code
                                if self.digial_input.data[4] == ON:
                                    _state_when_error = _state
                                    _state_when_emg_matehan = _state
                                    _state_when_emg_agv = _state
                                    _state = MainState.EMG_MATEHAN
                                    break
                                # rospy.loginfo(f"Checking status for {action_type}: {status}")
                                if status == 4 and status != pre_status:  # Hoàn thành
                                    feedback.feedback = f"Completed {action_type} at matehand {matehand_name}, Success: True"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo(f"✅ {action_type} completed")
                                    pre_status = status
                                    rospy.loginfo(f"Set output completed docking to matehand")
                                    # SET OUTPUT 4 = ON
                                    # SET OUTPUT 3 = OFF
                                    # SET OUTPUT 5 = ON
                                    # Tắt yêu cầu đi vào
                                    self.data_optical.data[2] = 0
                                    # Bật tín hiệu nhả xe
                                    self.data_optical.data[3] = 1
                                    ## Bật tín hiệu lấy xe
                                    self.data_optical.data[4] = 1
                                    self.last_moving_control_fb = rospy.get_time()
                                    _state = MainState.ROTATE_TO_GOAL_ANGLE
                                    break
                                elif status == 3:  # Pause
                                    rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                    while self.status_code == 3 and not rospy.is_shutdown():
                                        rospy.sleep(0.5)
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    continue
                                elif status in [-1]:  # Tạm dừng hoặc lỗi
                                    feedback.feedback = f"Failed during {action_type}: status={status}, Success: False"
                                    self._as.publish_feedback(feedback)
                                else:
                                    pre_status = status
                                rate.sleep()
                            break

                elif _state == MainState.ALIGNMENT_SENSOR:
                    rospy.logwarn("state ALIGNMENT_SENSOR")
                    pass

                elif _state == MainState.UNABLE_PLACE_CART:
                    rospy.logwarn("state UNABLE_PLACE_CART")
                    pass

                elif _state == MainState.MOVING_ERROR:
                    rospy.logwarn("state MOVING_ERROR")
                    pass

                elif _state == MainState.COLLISION_POSSIBLE:
                    rospy.logwarn("state COLLISION_POSSIBLE")
                    pass

                elif _state == MainState.MOVING_DISCONNECTED:
                    rospy.logwarn("state MOVING_DISCONNECTED")
                    pass
                elif _state == MainState.LIFT_POSITION_WRONG:
                    rospy.logwarn("state LIFT_POSITION_WRONG")
                    pass
                elif _state == MainState.NO_CART:
                    rospy.logwarn("state NO_CART")
                    pass
                elif _state == MainState.WRONG_CART:
                    rospy.logwarn("state WRONG_CART")
                    pass
                elif _state == MainState.READ_CART_ERROR:
                    rospy.logwarn("state READ_CART_ERROR")
                    pass
                elif _state == MainState.PAUSED:
                    rospy.logwarn("state PAUSED")
                    if self.digial_input.data[4] == ON:
                        _state_when_error = _state
                        _state = MainState.EMG_MATEHAN
                        _state_when_emg_matehan = _state
                    if self.digial_input.data[4] == OFF:
                        _state_when_error = _state
                        _state = MainState.EMG_MATEHAN
                        _state_when_emg_matehan = _state
                    """
                    ####### #     #  #####        #     #####  #     #
                    #       ##   ## #     #      # #   #     # #     #
                    #       # # # # #           #   #  #       #     #
                    #        #  #  # #  ####    #     # #  #### #     #
                    #       #     # #     #    ####### #     #  #   #
                    #       #     # #     #    #     # #     #   # #
                    ####### ### #          #       ####### #     #  #####

                    """                 

                elif _state == MainState.EMG_MATEHAN:
                    if self.digial_input.data[4] == ON:
                        if not self.emg_matehan_paused:
                            rospy.logwarn("state EMG_MATEHAN")
                            pause_task() # dừng nhiệm vụ đang làm
                            self.emg_matehan_paused = True
                        continue
                    elif self.digial_input.data[4] == OFF:
                        delete_emg()
                        # resume_task()   # Tiếp tục nhiệm vu đang làm                 
                        rospy.logwarn("Continue, emg matehand ended")
                        _state = MainState.RESET_AGV_WHEN_EMG_MATEHAN
                        # Reset biến này NGAY khi ra khỏi EMG_MATEHAN
                        self.emg_matehan_paused = False
                        # continue 

                elif _state == MainState.LIFT_MIN_EMG:
                    rospy.logwarn("state LIFT_MIN_EMG")
                    if self.jack_status == "False":
                        _state = MainState.SEND_GOTO_WAITING
                    else:
                        pass
                elif _state == MainState.LIFT_MAX_EMG:
                    rospy.logwarn("state LIFT_MAX_EMG")
                    if self.jack_status == "True":
                        _state = MainState.SEND_GOTO_WAITING
                    pass
                    """
                     ######  #######  #####  ####### #######
                     #     # #       #     # #          #
                     #     # #       #       #          #
                     ######  #####    #####  #####      #
                     #   #   #       #     # #          #
                     #    #  #       #     # #          #
                     #     # #######  #####  #######    #

                    """
                # RESET AGV WHEN MATEHAND EMG
                elif _state == MainState.RESET_AGV_WHEN_EMG_MATEHAN:
                    if not self.emg_matehan_paused and self.digial_input.data[4] == OFF: # thêm kiểm tra I/O
                        rospy.logwarn("✅ Matehand error cleared (bit 5 OFF) — Resuming task...")
                        delete_emg()
                        if  _state_when_error == MainState.DOCKING_TO_HUB:
                            rospy.loginfo("🔁 Resume: AGV was entering LD → now exiting and continuing")
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN
                        elif  _state_when_error == MainState.GOING_TO_OUT_OF_HUB:
                            rospy.loginfo("🔁 Resume: AGV was entering LD → now exiting and continuing")
                            _state = MainState.GOING_TO_OUT_OF_AFTER_HUB_EMG
                        elif  _state_when_error == MainState.DOCKING_TO_HUB_EMG:
                            rospy.loginfo("🔁 Resume: GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN")
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN
                        elif _state_when_error == MainState.LIFT_MIN:
                            rospy.loginfo("🔁 Resume: AGV was unloading → lift table up then exit")
                            _state = MainState.LIFT_MAX_END

                        elif _state_when_error == MainState.LIFT_MAX:
                            rospy.loginfo("🔁 Resume: AGV was unloading → lift table up then exit")
                            _state = MainState.LIFT_MIN_END
                        else:
                            rospy.loginfo(f"🔁 Resume default: continue previous state: {_state_when_error}")
                            _state = _state_when_error

                        self.emg_matehan_paused = False
                        continue

                # State: DONE
                elif _state == MainState.DONE:
                    rospy.loginfo("state DONE")
                    # start_time_accept_complete = time.time()
                    while (self.digial_input.data[5] == OFF):
                        rospy.loginfo(f"Waiting matehand accepted complete")
                        rospy.sleep(0.2) 
                    if (self.digial_input.data[5] == ON):
                        if self.data_optical.data != self.read_fastech_value_fb:
                            # if rospy.get_time() - self.last_pub_fastech_control >= 0.5:
                            self.fastech_control_pub.publish(self.data_optical)
                            self.last_pub_fastech_control = rospy.get_time()
                        r.sleep()
                        # Tát tín hiệu yêu cầu kết thúc
                        self.data_optical.data[7] = 0
                        self.data_optical.data = [0, 0, 0, 0, 0, 0, 0, 0]
                        # Feedback và result cuối cùng
                        if self._as.is_active():  
                            feedback.feedback = f"Mission completed: matehand {matehand_name} and action {action_type}, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission completed: matehand {matehand_name} and action {action_type}")
                            result.success = True
                            self._as.set_succeeded(result)
                            return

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
        rospy.loginfo("Đang tắt matehandActionServer.")

    def run(self):
        """Chạy vòng lặp chính."""
        rospy.spin()

if __name__ == '__main__':
    try:
        server = MatehanAction()
        server.run()
    except rospy.ROSInterruptException:
        pass


