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
    DONE_EMG = 64
    CART_HOME_EMG = 65
    SEND_DOCKING_CANCEL = 66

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
            # rospy.loginfo(f"[DATA OPTICAL] {self.data_optical.data}")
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
        # rospy.loginfo(f"[DIGITAL INPUT] {self.digial_input.data}")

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

    def confirm_jack_task(self, operation_name, task_id="45497"):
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

    def abort_on_shutdown(self, result, feedback_msg="Node matehan shutdown"):
        if not self._as.is_active():
            return
        result.success = False
        feedback = MissionFeedback()
        feedback.feedback = feedback_msg
        self._as.publish_feedback(feedback)
        self._as.set_aborted(result)
        rospy.logwarn("Action matehan aborted due to node shutdown")
        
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
                            rospy.logerr("Preempt requested")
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
                                status = self.status_code
                                if self.status_code == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = "Mission cancelled during pause, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                elif status != 3:  # Thoát khi không còn Pause
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    break
                                rospy.sleep(0.1)
                            continue
                        elif status == -1:  # Lỗi
                            feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            continue
                        elif status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during JackUnload pre matehan: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        else:
                            pre_status = status
                        rate.sleep()

                elif action_type == "JackUnload" and self.jack_status == "False":
                    # Bàn nâng đang hạ, cần nâng trước khi vào matehand để hạ
                    rospy.loginfo("Nâng bàn nâng trước khi hạ hàng")
                    self.confirm_jack_task("JackLoad", task_id=str(45545))
                    while not rospy.is_shutdown():
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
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
                                status = self.status_code
                                if self.status_code == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = "Mission cancelled during pause, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                elif status != 3:  # Thoát khi không còn Pause
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    break
                                rospy.sleep(0.1)
                            continue
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during JackLoad: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            continue
                        elif status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during JackLoad pre matehan: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        else:
                            pre_status = status
                        rate.sleep()
            rospy.loginfo("Bàn nâng đã ở trạng thái phù hợp")
            _state = MainState.INIT
            """
              #####  ####### #     # #     # #     # #     # ###  #####     #    ####### #######
             #     # #     # ##   ## ##   ## #     # ##    #  #  #     #   # #      #    #
             #       #     # # # # # # # # # #     # # #   #  #  #        #   #     #    #
             #       #     # #  #  # #  #  # #     # #  #  #  #  #       #     #    #    #####
             #       #     # #     # #     # #     # #   # #  #  #       #######    #    #
             #     # #     # #     # #     # #     # #    ##  #  #     # #     #    #    #
              #####  ####### #     # #     #  #####  #     # ###  #####  #     #    #    #######

            """
            # Nhiệm vụ 2: MATEHAND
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
                rospy.logwarn_throttle(2.0,f" state code current: {self.status_code}")
                # Logic hủy nhiệm vụ khi có hủy goal
                if self._as.is_preempt_requested():
                    rospy.logerr("Preempt requested")
                    result.success = False
                    feedback.feedback = "Mission cancelled by client."
                    self._as.publish_feedback(feedback)
                    self._as.set_aborted(result)
                    rospy.logwarn("MatehanActionServer: Mission cancelled by client.")
                    return
                # State INIT
                if _state == MainState.INIT:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state INIT")
                    if self.digial_input.data[4] == ON:
                        _state_when_error = _state
                        _state_when_emg_matehan = _state
                        _state_when_emg_agv = _state
                        _state = MainState.EMG_MATEHAN
                    _state = MainState.SEND_GOTO_WAITING

                # State: SEND_GOTO_WAITING
                elif _state == MainState.SEND_GOTO_WAITING:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state SEND_GOTO_WAITING")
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
                    rospy.loginfo_throttle(2.0, f"Thuc hien state GOING_TO_WAITING")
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
                    rospy.loginfo_throttle(2.0, f"Thuc hien state SEND_DOCKING_HUB")
                    try:
                        rospy.logwarn_throttle(2.0,"Reached waitpoint pre matehand")
                        # SET OUTPUT 1 = ON -- AGV đang ở vị trí chờ
                        self.data_optical.data[0] = 1
                        # cập nhật có hàng hay không trên xe
                        if goal_type == PLACE:
                                # SET OUTPUT 2 = ON -- AGV đang có hàng trên xe
                            self.data_optical.data[1] = 1
                        else:
                            # SET OUTPUT 2 = OFF -- AGV không có hàng trên xe
                            self.data_optical.data[1] = 0
                        # SET OUTPUT 3 = ON -- AGV yêu cầu đi vào
                        self.data_optical.data[2] = 1
                        # Tín hiệu cho phép vào máy từ matehand
                        _state = MainState.SEND_DOCKING_CANCEL
                        if self.digial_input.data[4] == ON:
                            rospy.sleep(0.5)
                            _state_when_emg_matehan = _state
                            _state_when_error = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            rospy.logwarn(f"Matendhan EMG before SEND_DOCKING_HUB")
                            continue
                    except Exception as e:
                        rospy.logerr(f"Error processing mission in SEND_DOCKING_HUB: {e}")
                # State: SEND_DOCKING_CANCEL
                elif _state == MainState.SEND_DOCKING_CANCEL:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state SEND_DOCKING_CANCEL")
                    try:
                        # sẵn sàng giao tiếp với matehand
                        if self.digial_input.data[0] == ON:
                            #  SET OUTPUT 1 = ON robot đã đến điểm
                            rospy.logwarn_throttle(2.0,"Reached waitpoint pre matehand")
                            # SET OUTPUT 1 = ON -- AGV đang ở vị trí chờ
                            self.data_optical.data[0] = 1
                            # cập nhật có hàng hay không trên xe
                            if goal_type == PLACE:
                                    # SET OUTPUT 2 = ON -- AGV đang có hàng trên xe
                                self.data_optical.data[1] = 1
                            else:
                                # SET OUTPUT 2 = OFF -- AGV không có hàng trên xe
                                self.data_optical.data[1] = 0
                            # SET OUTPUT 3 = ON -- AGV yêu cầu đi vào
                            self.data_optical.data[2] = 1
                            # Gửi lệnh quay nhẹ để fake chuyển trạng thái
                            self.spin_jack(angle_spin = 0.0174, task_id="44998") ## giả sử quay nhẹ để chuyển status_code nhằm hủy
                            pause_task()
                            while not rospy.is_shutdown() and self.digial_input.data[1] == ON:
                                rospy.loginfo_throttle(2.0, f"Matehan accepted AGV to dock")
                                if self._as.is_preempt_requested():
                                    rospy.logerr("Preempt requested")
                                    feedback.feedback = f"Mission preempted during SEND_DOCKING_CANCEL, Success: False"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo(f"Mission preempted during SEND_DOCKING_CANCEL")
                                    self._as.set_preempted(MissionResult(success=False))
                                    return
                                resume_task() # Ép tiếp tục nhiệm vụ
                                if self.status_code == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = f"Failed during SEND_DOCKING_CANCEL: status={self.status_code}, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                status = self.status_code
                                if status == 4 and status != pre_status:  # Hoàn thành
                                    feedback.feedback = f"Completed ca, Success: True"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo("send SEND_DOCKING_CANCEL completed")
                                    pre_status = status
                                    self.spin_jack(angle_spin = -0.0174, task_id="44998")
                                    time.sleep(1)
                                    _state = MainState.SPIN_CART
                                    break
                                elif status == 3 and not rospy.is_shutdown():  # Pause
                                    rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                    if self.status_code == 6:
                                        rospy.loginfo("✅ Task cancelled .")
                                        feedback.feedback = "Mission cancelled during pause, Success: False"
                                        self._as.publish_feedback(feedback)
                                        result.success = False
                                        self._as.set_aborted(result)
                                        return
                                    continue
                                elif status in [-1]:  # Tạm dừng hoặc lỗi
                                    feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                                    self._as.publish_feedback(feedback)
                                    continue
                                else:
                                    pre_status = status
                                rate.sleep()
                        else:
                            rospy.logwarn_throttle(3, f"Sensor AGV not ready")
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
                    rospy.loginfo_throttle(2.0, f"Thuc hien state SPIN_CART")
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
                                rospy.logerr("Preempt requested")
                                feedback.feedback = f"Mission preempted during {action_type}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo(f"Mission preempted during {action_type}")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            if status == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = f"Failed during spin cart: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            if status == 2:
                                entered_spin = True
                            if entered_spin:
                                if status == 4 and status != pre_status:  # Hoàn thành
                                    feedback.feedback = f"Completed spin cart, Success: True"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo(f"✅Completed spin cart completed")
                                    pre_status = status
                                    # SET OUTPUT 1 = OFF -- AGV không ở vị trí chờ
                                    self.data_optical.data[0] = 0
                                    rospy.loginfo("Completed spin cart")
                                    _state = MainState.DOCKING_TO_HUB
                                    break
                                elif status == 3:  # Pause
                                    rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                    while self.status_code == 3 and not rospy.is_shutdown():
                                        status = self.status_code
                                        if self.status_code == 6:
                                            rospy.loginfo("✅ Task cancelled .")
                                            feedback.feedback = "Mission cancelled during pause, Success: False"
                                            self._as.publish_feedback(feedback)
                                            result.success = False
                                            self._as.set_aborted(result)
                                            return
                                        elif status != 3:  # Thoát khi không còn Pause
                                            rospy.loginfo("✅ Task resumed, continue process...")
                                            break
                                        rospy.sleep(0.1)                                    
                                    continue
                                elif status in [-1]:  # Tạm dừng hoặc lỗi
                                    feedback.feedback = f"Failed during spin cart, Success: False"
                                    self._as.publish_feedback(feedback)
                                    continue
                                elif status == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = f"Failed during spin cart: status={status}, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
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
                    rospy.loginfo_throttle(2.0, f"Thuc hien state DOCKING_TO_HUB")
                    json_obj_load = {
                        "id": f"{matehand_name}",
                        "source_id": "SELF_POSITION",
                        "task_id": f"{2341}",
                        "recognize": True,
                        "recfile": f"shelf/s0002.shelf"
                    }
                    start_time_pre_matehand = time.time()
                    while not rospy.is_shutdown():
                        if self._as.is_preempt_requested():
                                rospy.logerr("Preempt requested")
                                feedback.feedback = f"Mission preempted during docking mate {action_type}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo(f"Mission preempted during docking mate {action_type}")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                        if self.status_code == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = f"Failed during spin cart: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                        # 1️⃣ Chờ matehand accept
                        if (self.digial_input.data[1] == OFF):
                            status = self.status_code
                            rospy.logerr_throttle(2.0, f"Waiting matehand accept {action_type} in {matehand_name}")
                            if status == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = f"Failed during wait docking pre matehan: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            rospy.sleep(0.1) 
                            continue
                        # 2️⃣ Khi matehand đã sẵn sàng
                        if (self.digial_input.data[1] == ON):
                            rospy.loginfo(f"Thực hiện {action_type} matehand {matehand_name}")
                            self.send_json_obj(json_obj_load, msg_type=3051, req_id=2220)
                            while not rospy.is_shutdown():
                                if self._as.is_preempt_requested():
                                    rospy.logerr("Preempt requested")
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
                                rospy.loginfo_throttle(1.0, f"Checking status khi run for {action_type}: {status}")
                                if status == 4 and status != pre_status:  # Hoàn thành
                                    feedback.feedback = f"Completed {action_type} at matehand {matehand_name}, Success: True"
                                    self._as.publish_feedback(feedback)
                                    rospy.loginfo(f"✅ {action_type} completed")
                                    pre_status = status
                                    rospy.loginfo(f"Set output completed docking to matehand")
                                    # SET OUTPUT 3 = OFF -- AGV không yêu cầu đi vào
                                    self.data_optical.data[2] = 0
                                    # SET OUTPUT 4 = ON -- AGV đang ở vị trí làm việc
                                    self.data_optical.data[3] = 1
                                    # SET OUTPUT 5 = ON -- AGV yêu cầu lấy đặt
                                    self.data_optical.data[4] = 1
                                    self.last_moving_control_fb = rospy.get_time()
                                    _state = MainState.ROTATE_TO_GOAL_ANGLE
                                    break
                                elif status == 3:  # Pause
                                    rospy.loginfo_throttle(0.5, f"Checking status khi pause for {action_type}: {status}")
                                    rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                    if self.status_code == 6:
                                            rospy.loginfo("✅ Task cancelled .")
                                            feedback.feedback = "Mission cancelled during pause, Success: False"
                                            self._as.publish_feedback(feedback)
                                            result.success = False
                                            self._as.set_aborted(result)
                                            return
                                    while self.status_code == 3 and not rospy.is_shutdown():
                                        status = self.status_code
                                        if self.status_code == 6:
                                            rospy.loginfo("✅ Task cancelled .")
                                            feedback.feedback = "Mission cancelled during pause, Success: False"
                                            self._as.publish_feedback(feedback)
                                            result.success = False
                                            self._as.set_aborted(result)
                                            return
                                        elif status != 3:  # Thoát khi không còn Pause
                                            rospy.loginfo("✅ Task resumed, continue process...")
                                            break
                                        rospy.sleep(0.1)
                                    continue
                                elif status in [-1]:  # Tạm dừng hoặc lỗi
                                    feedback.feedback = f"Failed during {action_type}: status={status}, Success: False"
                                    self._as.publish_feedback(feedback)
                                    continue
                                elif status == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = f"Failed during docking matehand: status={status}, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                else:
                                    pre_status = status
                                rate.sleep()
                            break

                # State: ROTATE_TO_GOAL_ANGLE
                elif _state == MainState.ROTATE_TO_GOAL_ANGLE:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state ROTATE_TO_GOAL_ANGLE")
                    _state = MainState.CHECK_CART

                # State: CHECK CART
                elif _state == MainState.CHECK_CART:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state CHECK_CART")
                    if self.digial_input.data[4] == ON:
                        _state_when_error = _state
                        _state_when_emg_matehan = _state
                        _state_when_emg_agv = _state
                        _state = MainState.EMG_MATEHAN
                        continue
                    while (self.digial_input.data[2] == OFF):
                        rospy.loginfo(f"Waiting matehand accept {action_type} in {matehand_name}")
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = f"Mission preempted during check cart, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during check cart")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code  # ✅ CẬP NHẬT status trong vòng lặp
                        if status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during check cart, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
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
                    rospy.loginfo_throttle(2.0, "Thuc hien state LIFT_MAX")
                    # SET OUTPUT 5 = OFF -- AGV không yêu cầu lấy đặt
                    self.data_optical.data[4] = 0
                    if self.digial_input.data[2] == ON:
                        rospy.loginfo("Nâng bàn nâng trong matehand")
                        self.confirm_jack_task("JackLoad", task_id=str(32123))                      
                        # rospy.logerr(f"self.status_code tại max: {self.status_code}")
                        while not rospy.is_shutdown():
                            if self.digial_input.data[4] == ON:
                                _state_when_error = _state
                                _state_when_emg_matehan = _state
                                _state_when_emg_agv = _state
                                _state = MainState.EMG_MATEHAN
                                break
                            if self._as.is_preempt_requested():
                                rospy.logerr("Preempt requested")
                                feedback.feedback = "Mission preempted during JackLoad, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("Mission preempted during JackLoad")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            # rospy.logerr(f"self.status_code tại max loop: {self.status_code}")
                            # rospy.logwarn(f"status tại min loop: {status}")
                            if status == 4 and status != pre_status:
                                feedback.feedback = f"Completed JackLoad in matehand, Success: True"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("✅ JackLoad completed")
                                pre_status = status
                                rospy.loginfo("Yeu cau lay dat, ket thuc nang, request go to out of matehan")
                                # SET OUTPUT 5 = OFF -- AGV không yêu cầu lấy đặt
                                self.data_optical.data[4] = 0
                                # SET OUTPUT 6 = ON -- AGV kết thúc lấy đặt
                                self.data_optical.data[5] = 1
                                # SET OUTPUT 7 = ON -- AGV yêu cầu đi ra
                                self.data_optical.data[6] = 1
                                # SET OUTPUT 2 = ON -- AGV đang có hàng trên xe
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
                                rospy.logwarn("⚠️ Task paused, waiting to resume lift max mai mai o day...")
                                resume_task()
                                status = self.status_code
                                if self.status_code == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = "Mission cancelled during pause, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                elif status != 3:  # Thoát khi không còn Pause
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    break
                                rospy.sleep(0.1)
                                # while self.status_code == 3 and not rospy.is_shutdown():
                                #     # self.confirm_jack_task("JackLoad", task_id=unique_task_id)
                                #     break
                                # rospy.loginfo("✅ Task resumed, continue process...")
                                continue
                            elif status in [-1]:
                                feedback.feedback = f"Failed during JackLoad: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.logerr(f"Failed during JackLoad: status={status}")
                                continue
                            elif status == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = f"Failed during lift max, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            else:
                                pre_status = status
                            # rate.sleep()

                elif _state == MainState.LIFT_MIN:
                    rospy.loginfo_throttle(2.0, "Thuc hien state LIFT_MIN")
                    rospy.loginfo("Ha bàn nâng trong matehand")
                    # SET OUTPUT 5 = OFF -- AGV không yêu cầu lấy đặt
                    self.data_optical.data[4] = 0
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
                                rospy.logerr("Preempt requested")
                                feedback.feedback = "Mission preempted during JackUnload, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("Mission preempted during JackUnload")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            # rospy.logerr(f"self.status_code tại min loop: {self.status_code}")
                            # rospy.logwarn(f"status tại min loop: {status}")
                            if status == 4 and status != pre_status:
                                feedback.feedback = f"Completed JackUnload in matehand, Success: True"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("✅ JackUnload completed")
                                pre_status = status
                                # SET OUTPUT 5 = OFF -- AGV không yêu cầu lấy đặt
                                self.data_optical.data[4] = 0
                                # SET OUTPUT 6 = ON -- AGV kết thúc lấy đặt
                                self.data_optical.data[5] = 1
                                # SET OUTPUT 2 = OFF -- AGV không có hàng trên xe
                                self.data_optical.data[1] = 0
                                # SET OUTPUT 7 = ON -- AGV yêu cầu đi ra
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
                                rospy.logwarn("⚠️ Task paused, waiting to resume lift min. mai mai o day..")
                                resume_task()
                                status = self.status_code
                                if self.status_code == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = "Mission cancelled during pause, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                elif status != 3:  # Thoát khi không còn Pause
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    break
                                rospy.sleep(0.1)
                                continue
                                # while self.status_code == 3 and not rospy.is_shutdown():
                                # #     self.confirm_jack_task("JackUnload", task_id=unique_task_id)
                                #     break
                            elif status in [-1]:
                                feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.logerr(f"Failed during JackUnload: status={status}")
                                # self._as.set_aborted(MissionResult(success=False))
                                # return
                                continue
                            elif status == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = f"Failed during lift min, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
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
                    rospy.loginfo_throttle(2.0, "Thuc hien state LIFT_MIN_END")
                    rospy.loginfo("Ha cart xong ra khoi matehand")
                    rospy.loginfo("Thực hiện LIFT_MIN_END")
                    time.sleep(1)
                    self.confirm_jack_task("JackUnload", task_id=str(12342))
                    time.sleep(1)
                    rospy.loginfo("Chưa cấp vào xong, gửi lệnh hạ xuống để vào lại, cho đến khi hoàn thành")
                    # SET OUTPUT 6 = OFF -- AGV chưa kết thúc lấy đặt
                    self.data_optical.data[5] = 0
                    # SET OUTPUT 7 = OFF -- AGV không yêu cầu đi ra
                    self.data_optical.data[6] = 0
                    # pause_task()
                    while not rospy.is_shutdown():
                        rospy.loginfo(f"Checking status for Script: {self.status_code}")
                        if self.digial_input.data[4] == ON:
                            _state_when_error = _state
                            _state_when_emg_matehan = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            break
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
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
                            rospy.loginfo("Unload jack matehand completed")
                            pre_status = status
                            # SET OUTPUT 2 = OFF -- AGV không có hàng trên xe
                            self.data_optical.data[1] = 0
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            resume_task()
                            status = self.status_code
                            if self.status_code == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = "Mission cancelled during pause, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            elif status != 3:  # Thoát khi không còn Pause
                                rospy.loginfo("✅ Task resumed, continue process...")
                                break
                            rospy.sleep(0.1)
                            continue
                            # while self.status_code == 3 and not rospy.is_shutdown():
                            #     rospy.sleep(0.5)
                            # rospy.loginfo("✅ Task resumed, continue process...")
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            continue
                        elif status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during lift min end, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        else:
                            pre_status = status
                        rate.sleep()
                            
                        # if self.digial_input.data[5] == ON:
                        #     self.data_optical.data[7] = 0
                        #     if self.data_optical.data != self.read_fastech_value_fb:
                        #         rospy.logwarn(
                        #             "self.data_optical: {}".format(self.data_optical.data)
                        #         )
                        #         rospy.logwarn(
                        #             "read_fastech_value_fb: {}".format(
                        #                 self.read_fastech_value_fb
                        #             )
                        #         )
                        #         self.fastech_control_pub.publish(self.data_optical)
                        #         self.last_pub_fastech_control = rospy.get_time()
                        #     else:
                        #         _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN

                # State: LIFT_MAX_END
                elif _state == MainState.LIFT_MAX_END:
                    rospy.loginfo_throttle(2.0, "Thuc hien state LIFT_MAX_END")
                    rospy.loginfo("Thực hiện LIFT_MAX_END")
                    time.sleep(1)
                    self.confirm_jack_task("JackLoad", task_id=str(23344))
                    time.sleep(1)
                    rospy.loginfo("Chưa cấp vào xong, gửi lệnh nâng lên để vao lại, cho den khi hoan thanh")
                    # pause_task()
                    # SET OUTPUT 6 = OFF -- AGV chưa kết thúc lấy đặt
                    self.data_optical.data[5] = 0
                    # SET OUTPUT 7 = OFF -- AGV không yêu cầu đi ra
                    self.data_optical.data[6] = 0
                    while not rospy.is_shutdown():
                        rospy.loginfo(f"Checking status for Script: {self.status_code}")
                        if self.digial_input.data[4] == ON:
                            _state_when_error = _state
                            _state_when_emg_matehan = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            break
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = "Mission preempted during matehand, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted ")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed liftmax from matehand, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Load jack matehand completed")
                            pre_status = status
                            # SET OUTPUT 2 = ON -- AGV đang có hàng trên xe
                            self.data_optical.data[1] = 1
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            resume_task()
                            status = self.status_code
                            if self.status_code == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = "Mission cancelled during pause, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            elif status != 3:  # Thoát khi không còn Pause
                                rospy.loginfo("✅ Task resumed, continue process...")
                                break
                            rospy.sleep(0.1)
                            continue
                            # while self.status_code == 3 and not rospy.is_shutdown():
                            #     rospy.sleep(0.5)
                            # rospy.loginfo("✅ Task resumed, continue process...")
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during JackLoad: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            continue
                        elif status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during lift min end, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        else:
                            pre_status = status
                        rate.sleep()
                        # if self.digial_input.data[5] == ON:
                        #     self.data_optical.data[7] = 0
                        #     if self.data_optical.data != self.read_fastech_value_fb:
                        #         rospy.logwarn(
                        #             "self.data_optical: {}".format(self.data_optical.data)
                        #         )
                        #         rospy.logwarn(
                        #             "read_fastech_value_fb: {}".format(
                        #                 self.read_fastech_value_fb
                        #             )
                        #         )
                        #         self.fastech_control_pub.publish(self.data_optical)
                        #         self.last_pub_fastech_control = rospy.get_time()
                        # else:
                        #     _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN

                # State: SEND_GOTO_OUT_OF_HUB
                elif _state == MainState.SEND_GOTO_OUT_OF_HUB:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state SEND_GOTO_OUT_OF_HUB")
                    _state = MainState.GOING_TO_OUT_OF_HUB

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
                    rospy.loginfo_throttle(2.0, f"Thuc hien state GOING_TO_OUT_OF_HUB")
                    if self.current_pose and pre_matehand_x is not None and pre_matehand_y is not None:
                        current_x = self.current_pose['x']
                        current_y = self.current_pose['y']
                        
                        # Khoảng cách Euclidean
                        distance_to_waiting = math.sqrt(
                            (pre_matehand_x - current_x)**2 + (pre_matehand_y - current_y)**2
                        )
                        
                        # Đảm bảo lùi ít nhất 0.5m, tối đa 1.8m
                        backup_distance = max(0, min(distance_to_waiting, 1.8))
                        
                        rospy.logwarn(f"[DOCKING OUT] Khoảng cách cần lùi: {backup_distance:.2f}m")
                    else:
                        # Fallback: nếu không có current_pose, dùng khoảng cách mặc định
                        backup_distance = 1.5
                        rospy.logwarn(f"[DOCKING OUT] Không có current_pose, dùng khoảng cách mặc định: {backup_distance}m")
                    
                    json_obj_out_matehand = {
                                            "dist": backup_distance,
                                            "vx": -0.1,
                                            "vy": 0.0,
                                            "mode": 1
                                        }
                    
                    start_time_out_matehand = time.time()
                    while (self.digial_input.data[3] == OFF):
                        status = self.status_code
                        rospy.loginfo(f"Waiting matehand accept go out matehand")
                        if self.digial_input.data[4] == ON:
                                _state_when_error = _state
                                _state_when_emg_matehan = _state
                                _state_when_emg_agv = _state
                                _state = MainState.EMG_MATEHAN
                                break
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = f"Mission preempted during go out matehan, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during go out matehan")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        if status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during go out matehan, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        rospy.sleep(1) 
                    rospy.loginfo(f"Nhận được tin hiệu thực hiện di ra khoi matehand")
                    # SET OUTPUT 1 = OFF -- AGV không ở vị trí chờ
                    self.data_optical.data[0] = 0
                    # SET OUTPUT 4 = OFF -- AGV không ở vị trí làm việc
                    self.data_optical.data[3] = 0
                    # Tắt tín hiệu nâng hạ kết thúc
                    rospy.loginfo("Tắt tín hiệu nhả/hạ xe hoàn thành")
                    # SET OUTPUT 6 = OFF -- AGV chưa kết thúc lấy đặt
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
                                rospy.logerr("Preempt requested")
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
                                    status = self.status_code
                                    if self.status_code == 6:
                                        rospy.loginfo("✅ Task cancelled .")
                                        feedback.feedback = "Mission cancelled during pause, Success: False"
                                        self._as.publish_feedback(feedback)
                                        result.success = False
                                        self._as.set_aborted(result)
                                        return
                                    elif status != 3:  # Thoát khi không còn Pause
                                        rospy.loginfo("✅ Task resumed, continue process...")
                                        break
                                    rospy.sleep(0.1)
                                continue
                            elif status in [-1]:  # Tạm dừng hoặc lỗi
                                feedback.feedback = f"Failed during Script: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                continue
                            elif status == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = f"Failed during go out matehan, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            else:
                                pre_status = status
                            rate.sleep()
                        # nếu nhận được bit cho hoàn thành thì xuống state cart home (không muốn dùng)
                        # if (self.digial_input.data[5] == ON):
                        #             self.data_optical.data[7] = 0
                        #             if self.data_optical.data != self.read_fastech_value_fb:
                        #                 rospy.logwarn(
                        #                     "self.data_optical: {}".format(self.data_optical.data)
                        #                 )
                        #                 rospy.logwarn(
                        #                     "read_fastech_value_fb: {}".format(
                        #                         self.read_fastech_value_fb
                        #                     )
                        #                 )
                        #                 self.fastech_control_pub.publish(self.data_optical)
                        #                 self.last_pub_fastech_control = rospy.get_time()
                        #             else:
                        #                 _state = MainState.CART_HOME

                # State: Cart_HOME
                elif _state == MainState.CART_HOME:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state CART_HOME")
                    spin_cmd_home = {
                        "robot_spin_angle": 0,     # quay trong  trong robot frame
                        "spin_direction": 0            # 0 = gần nhất # 1 là ngược chiều  # -1 là cùng chiều
                    }
                    self.send_json_obj(spin_cmd_home, msg_type=3051, req_id=12647)
                    rospy.loginfo(f"Thực hiện Cart home")
                    pre_status = self.status_code
                    while not rospy.is_shutdown():
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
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
                            # SET OUTPUT 8 = ON -- AGV kết thúc chu trình
                            self.data_optical.data[7] = 1
                            # SET OUTPUT 7 = OFF -- AGV không yêu cầu đi ra
                            self.data_optical.data[6] = 0
                            # SET OUTPUT 6 = OFF -- AGV chưa kết thúc lấy đặt
                            self.data_optical.data[5] = 0
                            pre_status = status
                            _state = MainState.DONE
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                status = self.status_code
                                if self.status_code == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = "Mission cancelled during pause, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                elif status != 3:  # Thoát khi không còn Pause
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    break
                                rospy.sleep(0.1)
                            continue
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during Script: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            continue
                        elif status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during Cart home, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        else:
                            pre_status = status
                        rate.sleep()
                         # State: Cart_HOME_EMG
                elif _state == MainState.CART_HOME_EMG:
                    rospy.logwarn_throttle(2.0, f"Thuc hien state CART_HOME_EMG")
                    spin_cmd_home = {
                        "robot_spin_angle": 0,     # quay trong  trong robot frame
                        "spin_direction": 0            # 0 = gần nhất # 1 là ngược chiều  # -1 là cùng chiều
                    }
                    self.send_json_obj(spin_cmd_home, msg_type=3051, req_id=12647)
                    rospy.loginfo(f"Thực hiện Cart home emg")
                    pre_status = self.status_code
                    while not rospy.is_shutdown():
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = "Mission preempted during Cart home emg, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Complte Cart home emg, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Cart home emg completed")
                            # SET OUTPUT 8 = ON -- AGV kết thúc chu trình
                            self.data_optical.data[7] = 1
                            # SET OUTPUT 7 = OFF -- AGV không yêu cầu đi ra
                            self.data_optical.data[6] = 0
                            # SET OUTPUT 6 = OFF -- AGV chưa kết thúc lấy đặt
                            self.data_optical.data[5] = 0
                            pre_status = status
                            _state = MainState.DONE_EMG
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                status = self.status_code
                                if self.status_code == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = "Mission cancelled during pause, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                elif status != 3:  # Thoát khi không còn Pause
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    break
                                rospy.sleep(0.1)
                            continue
                        elif status in [-1]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during Script: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            continue
                        elif status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during cart home, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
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
                # State: GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN
                elif _state == MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN")
                    # === TÍNH KHOẢNG CÁCH LÙI ĐỘNG TỪ VỊ TRÍ HIỆN TẠI ĐẾN WAITING_POSITION ===
                   
                    if self.current_pose and pre_matehand_x is not None and pre_matehand_y is not None:
                        current_x = self.current_pose['x']
                        current_y = self.current_pose['y']
                        
                        # Khoảng cách Euclidean
                        distance_to_waiting = math.sqrt(
                            (pre_matehand_x - current_x)**2 + (pre_matehand_y - current_y)**2
                        )
                        
                        # Đảm bảo lùi ít nhất 0.5m, tối đa 1.5m
                        backup_distance = max(0, min(distance_to_waiting, 1.8))
                        
                        rospy.logwarn(f"[MATEHAND - EMG] Khoảng cách cần lùi: {backup_distance:.2f}m")
                    else:
                        # Fallback: nếu không có current_pose, dùng khoảng cách mặc định
                        backup_distance = 1.5
                        rospy.logwarn(f"[MATEHAND - EMG] Không có current_pose, dùng khoảng cách mặc định: {backup_distance}m")
                    
                    json_obj_out_matehand = {
                                            "dist": backup_distance,
                                            "vx": -0.1,
                                            "vy": 0.0,
                                            "mode": 1
                                        }
                    rospy.loginfo_throttle(2.0,f"AGV thực hiện đi ra out rồi, Reset hết các bit lại trừ bit báo xe có hàng/ khong hàng")
                    # SET OUTPUT 1 = OFF -- AGV không ở vị trí chờ
                    self.data_optical.data[0] = 0
                    # SET OUTPUT 3 = OFF -- AGV không yêu cầu đi vào
                    self.data_optical.data[2] = 0
                    # SET OUTPUT 4 = OFF -- AGV không ở vị trí làm việc
                    self.data_optical.data[3] = 0
                    # SET OUTPUT 5 = OFF -- AGV không yêu cầu lấy đặt
                    self.data_optical.data[4] = 0
                    # SET OUTPUT 6 = OFF -- AGV chưa kết thúc lấy đặt
                    self.data_optical.data[5] = 0
                    # SET OUTPUT 7 = OFF -- AGV không yêu cầu đi ra
                    self.data_optical.data[6] = 0
                    # SET OUTPUT 8 = OFF -- AGV chưa kết thúc chu trình
                    self.data_optical.data[7] = 0
                    # while (self.digial_input.data[3] == OFF):
                    #     status = self.status_code
                    #     rospy.loginfo_throttle(2.0,f"Waiting matehand accept EMG go out matehand")
                    #     if self.digial_input.data[4] == ON:
                    #         _state_when_error = _state
                    #         _state_when_emg_matehan = _state
                    #         _state_when_emg_agv = _state
                    #         _state = MainState.EMG_MATEHAN
                    #         break
                    #     if self._as.is_preempt_requested():
                    #         rospy.logerr("Preempt requested")
                    #         feedback.feedback = f"Mission preempted during go out EMG matehan, Success: False"
                    #         self._as.publish_feedback(feedback)
                    #         rospy.loginfo(f"Mission preempted during go out EMG matehan")
                    #         self._as.set_preempted(MissionResult(success=False))
                    #         return
                    #     if status == 6:
                    #         rospy.loginfo("✅ Task cancelled .")
                    #         feedback.feedback = f"Failed during go out EMG matehan, Success: False"
                    #         self._as.publish_feedback(feedback)
                    #         result.success = False
                    #         self._as.set_aborted(result)
                    #         return
                    #     rospy.sleep(1)
                    # if (self.digial_input.data[3] == ON):
                    self.send_json_obj(json_obj_out_matehand, msg_type=3055, req_id=25137)
                    pause_task() # Dung doi nguoi dung xac nhan
                    rospy.loginfo(f"Da dc accepted , Thực hiện lùi khan cap ra từ matehand")
                    pre_status = self.status_code
                    rospy.loginfo(f"pre_status: {pre_status}")
                    while not rospy.is_shutdown():
                        if self.digial_input.data[4] == ON:
                            _state_when_error = _state
                            _state_when_emg_matehan = _state
                            _state_when_emg_agv = _state
                            _state = MainState.EMG_MATEHAN
                            break
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = "Mission preempted during back EMG matehand, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code                        
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed to waypoint from matehand, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Back matehand completed")
                            # SET OUTPUT 6 = OFF -- AGV chưa kết thúc lấy đặt
                            self.data_optical.data[5] = 0
                            # SET OUTPUT 7 = OFF -- AGV không yêu cầu đi ra
                            self.data_optical.data[6] = 0
                            pre_status = status
                            _state = MainState.SEND_DOCKING_HUB_EMG
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume lùi do emergency từ matehan")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                status = self.status_code
                                if self.status_code == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = "Mission cancelled during pause, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                elif status != 3:  # Thoát khi không còn Pause
                                    rospy.loginfo("✅ Task resumed, continue process...")
                                    break
                                rospy.sleep(0.1)
                            continue
                        elif status in [-1]:
                            rospy.logwarn_throttle(
                                2.0,
                                "Failed during lùi out after matehan do emergency từ matehan do lỗi trạng thái status"
                            )
                            continue
                        elif status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during cart home, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        else:    
                            pre_status = status
                        rate.sleep()
                    rospy.loginfo(f"Thực hiện xong lùi ra từ matehand, chuyển sang SEND_DOCKING_HUB_EMG")
                    # else:
                    #     rospy.logwarn_throttle(2.0, f"Chưa nhận được tín hiệu matehand accept go out matehand")

                    # state GOING_TO_OUT_OF_AFTER_HUB_EMG
                elif _state == MainState.GOING_TO_OUT_OF_AFTER_HUB_EMG:
                    rospy.logwarn_throttle(2.0, f"Thuc hien state GOING_TO_OUT_OF_AFTER_HUB_EMG")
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
                        
                        # Đảm bảo lùi ít nhất 0.5m, tối đa 0m
                        backup_distance = max(0, min(distance_to_waiting, 1.8))
                        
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
                    start_time_out_matehand = time.time()
                    rospy.loginfo_throttle(2.0, f"AGV Reset hết các bit lại trừ bit báo xe có hàng/ khong hàng")
                    # SET OUTPUT 1 = OFF -- AGV không ở vị trí chờ
                    self.data_optical.data[0] = 0
                    # SET OUTPUT 3 = OFF -- AGV không yêu cầu đi vào
                    self.data_optical.data[2] = 0
                    # SET OUTPUT 4 = OFF -- AGV không ở vị trí làm việc
                    self.data_optical.data[3] = 0
                    # SET OUTPUT 5 = OFF -- AGV không yêu cầu lấy đặt
                    self.data_optical.data[4] = 0
                    # SET OUTPUT 6 = ON -- AGV kết thúc lấy đặt
                    self.data_optical.data[5] = 1
                    # SET OUTPUT 7 = ON -- AGV yêu cầu đi ra
                    self.data_optical.data[6] = 1
                    # Đợi onbit đi ra
                    while (self.digial_input.data[3] == OFF):
                        rospy.loginfo(f"Waiting matehand accept go out matehand")
                        if (time.time() - start_time_out_matehand) > 5:
                            rospy.logwarn("Time expired waiting matehand accept go out matehand: 5s")
                            start_time_out_matehand = time.time()
                        rospy.sleep(0.5) 
                    # SET OUTPUT 4 = OFF -- AGV không ở vị trí làm việc
                    self.data_optical.data[3] = 0
                    # SET OUTPUT 5 = OFF -- AGV không yêu cầu lấy đặt
                    self.data_optical.data[4] = 0
                    if (self.digial_input.data[3] == ON):
                        self.send_json_obj(json_obj_out_matehand, msg_type=3055, req_id=25037)
                        pause_task()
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
                                rospy.logerr("Preempt requested")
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
                                # SET OUTPUT 1 = ON -- AGV đang ở vị trí chờ
                                self.data_optical.data[0] = 1
                                _state = MainState.CART_HOME_EMG
                                break
                            elif status == 3:  # Pause
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    status = self.status_code
                                    if self.status_code == 6:
                                        rospy.loginfo("✅ Task cancelled .")
                                        feedback.feedback = "Mission cancelled during pause, Success: False"
                                        self._as.publish_feedback(feedback)
                                        result.success = False
                                        self._as.set_aborted(result)
                                        return
                                    elif status != 3:  # Thoát khi không còn Pause
                                        rospy.loginfo("✅ Task resumed, continue process...")
                                        break
                                    rospy.sleep(0.1)
                                continue
                            elif status in [-1]:  # Tạm dừng hoặc lỗi
                                rospy.logwarn_throttle(
                                    2.0,
                                    "Failed during lùi out after matehan do emergency từ matehan do lỗi trạng thái status"
                                )
                                continue
                            elif status == 6:
                                rospy.loginfo("✅ Task cancelled .")
                                feedback.feedback = f"Failed during cart home, Success: False"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            else:
                                pre_status = status
                            rate.sleep()

                # State: SEND_DOCKING_HUB_EMG
                elif _state == MainState.SEND_DOCKING_HUB_EMG:
                    rospy.loginfo_throttle(2.0, f"Thuc hien state SEND_DOCKING_HUB_EMG")
                    # SET OUTPUT 1 = ON -- AGV đang ở vị trí chờ
                    self.data_optical.data[0] = 1
                    # SET OUTPUT 3 = ON -- AGV yêu cầu đi vào
                    self.data_optical.data[2] = 1
                    try:
                        status = self.status_code
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = f"Mission preempted during SEND_DOCKING_HUB_EMG, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during SEND_DOCKING_HUB_EMG")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        if status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during SEND_DOCKING_HUB_EMG, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        if self.digial_input.data[0] == ON:
                            if goal_type == PLACE:
                                    # SET OUTPUT 2 = ON -- AGV đang có hàng trên xe
                                self.data_optical.data[1] = 1
                            else:
                                # SET OUTPUT 2 = OFF -- AGV không có hàng trên xe
                                self.data_optical.data[1] = 0
                            
                            if self.digial_input.data[1] == ON:
                                # SET OUTPUT 1 = OFF -- AGV không ở vị trí chờ
                                self.data_optical.data[0] = 0
                                # SET OUTPUT 3 = OFF -- AGV không yêu cầu đi vào
                                self.data_optical.data[2] = 0                                
                                _state = MainState.DOCKING_TO_HUB_EMG
                            # if self.digial_input.data[4] == ON:
                            #     rospy.sleep(0.5)
                            #     _state_when_emg_matehan = _state
                            #     _state_when_error = _state
                            #     _state_when_emg_agv = _state
                            #     _state = MainState.EMG_MATEHAN
                            #     rospy.logwarn(f"Matendhan EMG before SEND_DOCKING_HUB_EMG")
                        else:
                            rospy.loginfo_throttle(2.0, f"Waiting matehand ready for {action_type} in {matehand_name}")
                    except Exception as e:
                        rospy.logerr(f"Error processing mission in SEND_DOCKING_HUB_EMG: {e}")

                # State: DOCKING_TO_HUB_EMG
                elif _state == MainState.DOCKING_TO_HUB_EMG:
                    rospy.logwarn_throttle(2.0, f"Thuc hien state DOCKING_TO_HUB_EMG")
                    json_obj_load = {
                        "id": f"{matehand_name}",
                        "source_id": "SELF_POSITION",
                        "task_id": f"{5674}",
                        "recognize": True,
                        "recfile": f"shelf/s0002.shelf"
                    }
                    start_time_pre_matehand = time.time()
                    while not rospy.is_shutdown():
                        status = self.status_code
                        rospy.loginfo(f" Đã bắn bit xin vào lại, chờ matehand accept {action_type} in {matehand_name}")
                        # SET OUTPUT 1 = ON -- AGV đang ở vị trí chờ
                        self.data_optical.data[0] = 1
                        # SET OUTPUT 3 = ON -- AGV yêu cầu đi vào
                        self.data_optical.data[2] = 1
                        # SET OUTPUT 5 = OFF -- AGV không yêu cầu lấy đặt
                        self.data_optical.data[4] = 0
                        # SET OUTPUT 6 = OFF -- AGV chưa kết thúc lấy đặt
                        self.data_optical.data[5] = 0
                        # SET OUTPUT 7 = OFF -- AGV không yêu cầu đi ra
                        self.data_optical.data[6] = 0
                        # SET OUTPUT 8 = OFF -- AGV chưa kết thúc chu trình
                        self.data_optical.data[7] = 0
                        # 1️⃣ Chờ matehand accept
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = f"Mission preempted during docking to hub emg, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during docking to hub emg")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        if status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during docking to hub emg, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        if (self.digial_input.data[1] == OFF):
                            rospy.loginfo(f"Waiting matehand accept {action_type} in {matehand_name}")
                            continue
                        # 2️⃣ Khi matehand đã sẵn sàng
                        if (self.digial_input.data[1] == ON):
                            rospy.loginfo(f"Thực hiện {action_type} matehand {matehand_name}")
                            self.send_json_obj(json_obj_load, msg_type=3051, req_id=2220)
                            pause_task()
                            while not rospy.is_shutdown():
                                # SET OUTPUT 1 = OFF -- AGV không ở vị trí chờ
                                self.data_optical.data[0] = 0
                                if self._as.is_preempt_requested():
                                    rospy.logerr("Preempt requested")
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
                                    # SET OUTPUT 3 = OFF -- AGV không yêu cầu đi vào
                                    self.data_optical.data[2] = 0
                                    # SET OUTPUT 4 = ON -- AGV đang ở vị trí làm việc
                                    self.data_optical.data[3] = 1
                                    # SET OUTPUT 5 = ON -- AGV yêu cầu lấy đặt
                                    self.data_optical.data[4] = 1
                                    self.last_moving_control_fb = rospy.get_time()
                                    _state = MainState.ROTATE_TO_GOAL_ANGLE
                                    break
                                elif status == 3:  # Pause
                                    rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                    while self.status_code == 3 and not rospy.is_shutdown():
                                        status = self.status_code
                                        if self.status_code == 6:
                                            rospy.loginfo("✅ Task cancelled .")
                                            feedback.feedback = "Mission cancelled during pause, Success: False"
                                            self._as.publish_feedback(feedback)
                                            result.success = False
                                            self._as.set_aborted(result)
                                            return
                                        elif status != 3:  # Thoát khi không còn Pause
                                            rospy.loginfo("✅ Task resumed, continue process...")
                                            break
                                        rospy.sleep(0.1)
                                    continue
                                elif status in [-1]:  # Tạm dừng hoặc lỗi
                                    feedback.feedback = f"Failed during {action_type}: status={status}, Success: False"
                                    self._as.publish_feedback(feedback)
                                    continue
                                elif status == 6:
                                    rospy.loginfo("✅ Task cancelled .")
                                    feedback.feedback = f"Failed during docking to hub emg, Success: False"
                                    self._as.publish_feedback(feedback)
                                    result.success = False
                                    self._as.set_aborted(result)
                                    return
                                else:
                                    pre_status = status
                                rate.sleep()
                            break

                elif _state == MainState.ALIGNMENT_SENSOR:
                    rospy.logwarn_throttle(2.0, "Thuc hien state ALIGNMENT_SENSOR")
                    pass

                elif _state == MainState.UNABLE_PLACE_CART:
                    rospy.logwarn_throttle(2.0, "Thuc hien state UNABLE_PLACE_CART")
                    pass

                elif _state == MainState.MOVING_ERROR:
                    rospy.logwarn_throttle(2.0, "Thuc hien state MOVING_ERROR")
                    pass

                elif _state == MainState.COLLISION_POSSIBLE:
                    rospy.logwarn_throttle(2.0, "Thuc hien state COLLISION_POSSIBLE")
                    pass

                elif _state == MainState.MOVING_DISCONNECTED:
                    rospy.logwarn_throttle(2.0, "Thuc hien state MOVING_DISCONNECTED")
                    pass
                elif _state == MainState.LIFT_POSITION_WRONG:
                    rospy.logwarn_throttle(2.0, "Thuc hien state LIFT_POSITION_WRONG")
                    pass
                elif _state == MainState.NO_CART:
                    rospy.logwarn_throttle(2.0, "Thuc hien state NO_CART")
                    pass
                elif _state == MainState.WRONG_CART:
                    rospy.logwarn_throttle(2.0, "Thuc hien state WRONG_CART")
                    pass
                elif _state == MainState.READ_CART_ERROR:
                    rospy.logwarn_throttle(2.0, "Thuc hien state READ_CART_ERROR")
                    pass
                elif _state == MainState.PAUSED:
                    rospy.logwarn_throttle(2.0, "Thuc hien state PAUSED")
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
                    rospy.logwarn_throttle(2,"state EMG_MATEHAN")
                    status = self.status_code
                    if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = f"Mission preempted during emg matehan, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during emg matehan")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                    if status == 6:
                        rospy.loginfo("✅ Task cancelled .")
                        feedback.feedback = f"Failed during emg matehan, Success: False"
                        self._as.publish_feedback(feedback)
                        result.success = False
                        self._as.set_aborted(result)
                        return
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
                    rospy.logwarn_throttle(2.0, "Thuc hien state LIFT_MIN_EMG")
                    if self.jack_status == "False":
                        _state = MainState.SEND_GOTO_WAITING
                    else:
                        pass
                elif _state == MainState.LIFT_MAX_EMG:
                    rospy.logwarn_throttle(2.0, "Thuc hien state LIFT_MAX_EMG")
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
                    rospy.logwarn_throttle(2.0, "Thuc hien state RESET_AGV_WHEN_EMG_MATEHAN")
                    if not self.emg_matehan_paused and self.digial_input.data[4] == OFF: # thêm kiểm tra I/O
                        rospy.logwarn("✅ Matehand error cleared (bit 5 OFF) — Resuming task...")
                        delete_emg()
                        if  _state_when_error == MainState.DOCKING_TO_HUB:
                            rospy.loginfo("🔁 Resume: AGV was entering LD → now exiting and continuing")
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN

                        elif  _state_when_error == MainState.GOING_TO_OUT_OF_HUB:
                            rospy.loginfo("🔁 Resume: AGV go out hub catch EMG matehan, continue go out without accpeted out from matehan")
                            _state = MainState.GOING_TO_OUT_OF_AFTER_HUB_EMG

                        elif  _state_when_error == MainState.GOING_TO_OUT_OF_AFTER_HUB_EMG:
                            rospy.loginfo("🔁 Resume: AGV GOING_TO_OUT_OF_AFTER_HUB_EMG erorr continuing")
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

                        elif _state_when_error == MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN:
                            rospy.loginfo("🔁 GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN pause and error")
                            _state = MainState.GOING_TO_OUT_OF_HUB_AND_DOCKING_AGAIN

                        elif _state_when_error == MainState.CART_HOME:
                            rospy.loginfo("🔁 CART HOME pause and error")
                            _state = MainState.CART_HOME

                        elif _state_when_error == MainState.CART_HOME_EMG:
                            rospy.loginfo("🔁 CART HOME EMG pause and error")
                            _state = MainState.CART_HOME_EMG
                        else:
                            rospy.loginfo(f"🔁 Resume default: continue previous state: {_state_when_error}")
                            rospy.loginfo(f"Dang chua co tinh huong xu ly trang thai loi: {_state_when_error}")
                            _state = _state_when_error
                        self.emg_matehan_paused = False
                        continue
                    """
                     ######  ####### #     # #######
                     #     # #     # ##    # #
                     #     # #     # # #   # #
                     #     # #     # #  #  # #####
                     #     # #     # #   # # #
                     #     # #     # #    ## #
                     ######  ####### #     # #######

                    """
                # State: DONE
                elif _state == MainState.DONE:
                    rospy.loginfo_throttle(2.0, "Thuc hien state DONE")
                    while (self.digial_input.data[5] == OFF):
                        status = self.status_code
                        if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = f"Mission preempted during state accept done, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during state accept done")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        if status == 6:
                            rospy.loginfo("✅ Task cancelled .")
                            feedback.feedback = f"Failed during state accept done, Success: False"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        rospy.loginfo(f"Waiting matehand accepted complete")
                        rospy.sleep(0.2) 
                    if (self.digial_input.data[5] == ON):
                        if self.data_optical.data != self.read_fastech_value_fb:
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
                    # State: DONE EMG (fake state to end mission when EMG)
                elif _state == MainState.DONE_EMG:
                    rospy.loginfo_throttle(2.0, "Thuc hien state DONE_EMG")
                    status = self.status_code
                    if self._as.is_preempt_requested():
                            rospy.logerr("Preempt requested")
                            feedback.feedback = f"Mission preempted during state accept done, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during state accept done")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                    if status == 6:
                        rospy.loginfo("✅ Task cancelled .")
                        feedback.feedback = f"Failed during state accept done, Success: False"
                        self._as.publish_feedback(feedback)
                        result.success = False
                        self._as.set_aborted(result)
                        return
                    rospy.loginfo("state DONE_EMG")
                    if self.data_optical.data != self.read_fastech_value_fb:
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
            if self._as.is_active():
                feedback.feedback = "Mission ended without reaching break state, set aborted by server."
                self._as.publish_feedback(feedback)
                result.success = False
                self._as.set_aborted(result)
        except json.JSONDecodeError as e:
            if self._as.is_active():
                feedback.feedback = "Mission ended without reaching terminal state, set aborted by server."
                self._as.publish_feedback(feedback)
                result.success = False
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


