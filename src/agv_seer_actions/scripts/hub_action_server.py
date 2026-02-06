#!/usr/bin/env python3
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
    DOCKING_TO_HUB = 1
    DONE = 8
    GOING_TO_OUT_OF_HUB = 24
    EMG_AGV = 33
    GOING_TO_OUT_OF_HUB_EMG = 34
    LIFT_MAX = 35
    LIFT_MIN = 36
    LIFT_MAX_EMG = 37
    LIFT_MIN_EMG = 38
    GOING_TO_OUT_OF_AFTER_HUB_EMG = 39
    CART_HOME = 55

"""
..######..##..........###.....######...######.
.##....##.##.........##.##...##....##.##....##
.##.......##........##...##..##.......##......
.##.......##.......##.....##..######...######.
.##.......##.......#########.......##.......##
.##....##.##.......##.....##.##....##.##....##
..######..########.##.....##..######...######.
"""
class HubActionServer:
    def __init__(self):
        """Khởi tạo Hub Action Server."""
        rospy.init_node('hub_action_server', anonymous=True)
        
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

        self.jack_status = None
        self.status_code = -1
        self.current_pose = None  # Lưu vị trí hiện tại của robot
        """
         ######  #     # ######         #####  #     # ######
         #     # #     # #     #       #     # #     # #     #
         #     # #     # #     #       #       #     # #     #
         ######  #     # ######  #####  #####  #     # ######
         #       #     # #     #             # #     # #     #
         #       #     # #     #       #     # #     # #     #
         #        #####  ######         #####   #####  ######

        """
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
        
        self.request_update_cart_pub = rospy.Publisher(f'/{self.agv_name}/request_update_cart', StringStamped, queue_size=2)

        # Khởi tạo action server
        self._action_name = f"/{self.agv_name}/hub"
        self._as = actionlib.SimpleActionServer(
            self._action_name,
            MissionAction,
            execute_cb=self.execute_cb,
            auto_start=False
        )
        self._as.start()
        rospy.loginfo(f"Khởi động HubActionServer tại {self._action_name}")
        
        rospy.on_shutdown(self._shutdown)
    """
     ####### #     # #     #  #####
     #       #     # ##    # #     #
     #       #     # # #   # #
     #####   #     # #  #  # #
     #       #     # #   # # #
     #       #     # #    ## #     #
     #        #####  #     #  #####

    """
    def _initialize_variables(self):
        """Khởi tạo các biến từ file cấu hình."""
        cfg = self.server_config
        self.ROBOT_IP = cfg.get("ROBOT_IP")
        self.ROBOT_PORT_POST = cfg.get("ROBOT_PORT_POST")
        self.ROBOT_PORT_STATUS = cfg.get("ROBOT_PORT_STATUS")
        self.ROBOT_PORT_NAVIGATION = cfg.get("ROBOT_PORT_NAVIGATION")
        self.SOCKET_TIMEOUT = cfg.get("CONNECT_TIMEOUT", 5)
        self.SEND_RECEIVE_TIMEOUT = cfg.get("SEND_RECEIVE_TIMEOUT", 5)
        self.PACK_FMT_STR = cfg.get("PACK_FMT_STR", "!BBHII6s")
        self.TASK_STATUS_MAP = cfg.get("TASK_STATUS_MAP", {"completed": 4, "paused": 3, "error": -1})
        self.JSON_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "agv_status.json")
        rospy.loginfo("Action hub started")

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
    def confirm_jack_task(self, operation_name, task_id="12345678abcdefgh"):
        """Gửi lệnh operation (JackLoad/JackUnload)."""
        json_obj = {
            "id": "SELF_POSITION",
            "source_id": "SELF_POSITION",
            "task_id": task_id,
            "operation": operation_name
        }
        self.send_json_obj(json_obj, msg_type=3051, req_id=215)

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

    def update_data_cart(self, name_hub, pick_or_place, cell, cart, lot):
        
        """Gọi service update_cart thay vì publish topic."""
        try:
            # Tạo dữ liệu JSON
            data_cart = {
                "pick_or_place": pick_or_place,
                "name_hub": name_hub,
                "cell": cell,
                "cart": cart,
                "lot": lot
            }
            json_data = json.dumps(data_cart)
            
            # Chờ service sẵn sàng
            rospy.wait_for_service(f"/{self.agv_name}/update_cart", timeout=5.0)
            
            # Gọi service
            update_cart = rospy.ServiceProxy(f"/{self.agv_name}/update_cart", UpdateCart)
            response = update_cart(json_data)
            
            if response.success:
                rospy.loginfo(f"Service update_cart thành công: name_hub={name_hub}, pick_or_place={pick_or_place}, cell={cell}, cart={cart}, lot={lot}")
            else:
                rospy.logerr(f"Service update_cart thất bại: name_hub={name_hub}, pick_or_place={pick_or_place}, cell={cell}, cart={cart}, lot={lot}")
            return response.success
        
        except rospy.ServiceException as e:
            rospy.logerr(f"Lỗi khi gọi service update_cart: {e}")
            return False
        except json.JSONDecodeError as e:
            rospy.logerr(f"Lỗi khi tạo JSON cho service update_cart: {e}")
            return False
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
        try:
            mission_data = json.loads(goal.mission_json)
            pick_or_place = mission_data.get("pick_or_place")
            position = mission_data.get("position", {})
            waypoint = mission_data.get("waiting_position", {})
            name_hub = mission_data.get("name")
            cell = mission_data.get("cell")
            cart = mission_data.get("cart")
            lot = mission_data.get("lot")
            pre_hub_x = waypoint.get("x")
            pre_hub_y = waypoint.get("y")
            x = position.get("x")
            y = position.get("y")
            _state_when_error = MainState.NONE
            _state_when_emg_agv = MainState.NONE
            """

              ####  #    # ######  ####  #    #         #   ##    ####  #    #
             #    # #    # #      #    # #   #          #  #  #  #    # #   #
             #      ###### #####  #      ####           # #    # #      ####
             #      #    # #      #      #  #           # ###### #      #  #
             #    # #    # #      #    # #   #     #    # #    # #    # #   #
              ####  #    # ######  ####  #    #     ####  #    #  ####  #    #

            """
            # Kiểm tra param
            if pick_or_place is None:
                feedback.feedback = "No valid action Load or Unload"
                self._as.publish_feedback(feedback)
                rospy.logerr("No valid position found in mission JSON")
                self._as.set_aborted(MissionResult(success=False))
                return

            # Map action load/unload
            action_type = "JackLoad" if pick_or_place else "JackUnload"

            # Nhiệm vụ 1: Kiểm tra và điều chỉnh trạng thái bàn nâng
            if self.jack_status is None:
                feedback.feedback = "Jack status not available"
                self._as.publish_feedback(feedback)
                rospy.logerr("Jack status not available")
                self._as.set_aborted(MissionResult(success=False))
                return
            pre_status = self.status_code

            _state = MainState.INIT

            while not rospy.is_shutdown():
                if _state == MainState.INIT:
                    # State: DOCKING_TO_HUB
                    if action_type == "JackLoad" and self.jack_status == "True":
                        # Bàn nâng đang nâng, cần hạ trước khi vào hub để nâng
                        rospy.loginfo("Hạ bàn nâng trước khi nâng hàng")
                        self.confirm_jack_task("JackUnload", task_id=str(int(time.time()) + 154))
                        while not rospy.is_shutdown():
                            # Check cancel mission by status_code == 6
                            if self.status_code == 6:
                                rospy.logwarn("[CANCEL_MISSION] Status code 6 detected during initial JackUnload, aborting action")
                                feedback.feedback = "Mission cancelled by status code 6"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            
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
                                _state = MainState.CART_HOME
                                break
                            elif status == 3:  # Pause
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    rospy.sleep(0.5)
                                rospy.loginfo("✅ Task resumed, continue process...")
                                continue
                            elif status in [-3]:  # Tạm dừng hoặc lỗi
                                feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.logerr(f"Failed during JackUnload: status={status}")
                                self._as.set_aborted(MissionResult(success=False))
                                return
                            else:
                                pre_status = status
                            rate.sleep()

                    elif action_type == "JackUnload" and self.jack_status == "False":
                        # Bàn nâng đang hạ, cần nâng trước khi vào hub để hạ
                        rospy.loginfo("Nâng bàn nâng trước khi hạ hàng")
                        self.confirm_jack_task("JackLoad", task_id=str(int(time.time()) + 1536))
                        while not rospy.is_shutdown():
                            # Check cancel mission by status_code == 6
                            if self.status_code == 6:
                                rospy.logwarn("[CANCEL_MISSION] Status code 6 detected during initial JackLoad, aborting action")
                                feedback.feedback = "Mission cancelled by status code 6"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            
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
                                _state = MainState.CART_HOME
                                break
                            elif status == 3:  # Pause
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    rospy.sleep(0.5)
                                rospy.loginfo("✅ Task resumed, continue process...")
                                continue
                            elif status in [-3]:  # Tạm dừng hoặc lỗi
                                feedback.feedback = f"Failed during JackLoad: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.logerr(f"Failed during JackLoad: status={status}")
                                self._as.set_aborted(MissionResult(success=False))
                                return
                            else:
                                pre_status = status
                            rate.sleep()
                    _state = MainState.CART_HOME

                    """
                    ######  #######  #####  #    # ### #     #  #####          #     # #     # ######
                    #     # #     # #     # #   #   #  ##    # #     #         #     # #     # #     #
                    #     # #     # #       #  #    #  # #   # #               #     # #     # #     #
                    #     # #     # #       ###     #  #  #  # #  ####         ####### #     # ######
                    #     # #     # #       #  #    #  #   # # #     #         #     # #     # #     #
                    #     # #     # #     # #   #   #  #    ## #     #         #     # #     # #     #
                    ######  #######  #####  #    # ### #     #  #####          #     #  #####  ######
                                                                        #######
                    """
                    # Nhiệm vụ 2: Docking vào hub
                elif _state == MainState.CART_HOME:
                    spin_cmd_home = {
                        "robot_spin_angle": 0,     # quay trong  trong robot frame
                        "spin_direction": 0            # 0 = gần nhất # 1 là ngược chiều  # -1 là cùng chiều
                    }
                    self.send_json_obj(spin_cmd_home, msg_type=3051, req_id=13647)
                    rospy.loginfo(f"Thực hiện Cart home")
                    pre_status = self.status_code
                    # Thêm logic timeout 2s để kiểm tra status_code == 2
                    start_spin_time = time.time()
                    entered_spin = False
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in CART_HOME, aborting action")
                            feedback.feedback = "Mission cancelled by status code 6"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during Cart home, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # Nếu status_code == 2 (đang thực hiện quay)
                        if status == 2:
                            entered_spin = True
                        # Nếu đã vào trạng thái quay, giữ logic cũ đợi hoàn thành
                        if entered_spin:
                            if status == 4 and status != pre_status:  # Hoàn thành
                                feedback.feedback = f"Complte Cart home, Success: True"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("✅ Cart home completed")
                                pre_status = status
                                _state = MainState.DOCKING_TO_HUB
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
                        else:
                            # Nếu chưa vào trạng thái quay, kiểm tra timeout 2s
                            if (time.time() - start_spin_time) > 2.0:
                                rospy.logwarn("Không phát hiện status_code=2 sau khi gửi lệnh quay cart home, bỏ qua và chuyển state tiếp theo!")
                                _state = MainState.DOCKING_TO_HUB
                                break
                            rate.sleep()

                elif _state == MainState.DOCKING_TO_HUB:
                    rospy.loginfo(f"Đang docking vào hub")
                    json_obj_load = {
                        "id": f"{name_hub}",
                        "source_id": "SELF_POSITION",
                        "task_id": f"{int(time.time())}",
                        "recognize": True,
                        "recfile": f"shelf/s3.shelf"
                    }
                    self.send_json_obj(json_obj_load, msg_type=3051, req_id=220)
                    rospy.loginfo(f"Thực hiện {action_type} hub {name_hub}")
                    pre_status = self.status_code
                    emg_sent = False  
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in DOCKING_TO_HUB, aborting action")
                            feedback.feedback = "Mission cancelled by status code 6"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        # if self.emg_status:
                        #     _state_when_error = _state
                        #     _state = MainState.EMG_AGV
                        #     break
                        if self.emg_status:
                            if not emg_sent:
                                pause_task()
                                rospy.logwarn("EMG detected — task paused")
                                emg_sent = True
                            rospy.sleep(0.5)
                            continue
                        else:
                            if emg_sent:
                                rospy.loginfo("✅ EMG cleared — continue process...")
                                emg_sent = False
                        if self._as.is_preempt_requested():
                            feedback.feedback = f"Mission preempted during {action_type}, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"Mission preempted during {action_type}")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for {action_type}: {status}")
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed {action_type} at hub {name_hub}, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo(f"✅ {action_type} completed")
                            pre_status = status
                            if pick_or_place:
                                _state = MainState.LIFT_MAX
                            else:
                                _state = MainState.LIFT_MIN
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-3]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during {action_type}: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.logerr(f"Failed during {action_type}: status={status}")
                            self._as.set_aborted(MissionResult(success=False))
                            return
                        else:
                            pre_status = status
                        rate.sleep()

                        """
                        #       ### ####### #######
                        #        #  #          #
                        #        #  #          #
                        #        #  #####      #
                        #        #  #          #
                        #        #  #          #
                        ####### ### #          #

                        """
               # State: LIFT_MAX
                elif _state == MainState.LIFT_MAX:
                    rospy.loginfo("Nâng bàn nâng lấy hàng ")
                    self.confirm_jack_task("JackLoad", task_id = str(int(time.time()) + 1242))                        
                    while not rospy.is_shutdown():
                            # Check cancel mission by status_code == 6
                            if self.status_code == 6:
                                rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in LIFT_MAX, aborting action")
                                feedback.feedback = "Mission cancelled by status code 6"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            
                            if self.emg_status:
                                _state_when_error = _state
                                _state = MainState.EMG_AGV
                                break
                            if self._as.is_preempt_requested():
                                feedback.feedback = "Mission preempted during JackLoad, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("Mission preempted during JackLoad")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            if status == 4 and status != pre_status:  # Hoàn thành
                                feedback.feedback = f"Completed JackLoad in matehand, Success: True"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("✅ JackLoad completed")
                                pre_status = status
                                _state = MainState.GOING_TO_OUT_OF_HUB
                                break
                            elif status == 3:  # Pause
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    rospy.sleep(0.5)
                                rospy.loginfo("✅ Task resumed, continue process...")
                                continue
                            elif status in [-3]:  # Tạm dừng hoặc lỗi
                                feedback.feedback = f"Failed during JackLoad: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.logerr(f"Failed during JackLoad: status={status}")
                                self._as.set_aborted(MissionResult(success=False))
                                return
                            else:
                                pre_status = status
                            rate.sleep()

                # State: LIFT_MIN
                elif _state == MainState.LIFT_MIN:
                    rospy.loginfo("Hạ bàn nâng đặt hàng")
                    self.confirm_jack_task("JackUnload", task_id=str(int(time.time()) + 168))
                    while not rospy.is_shutdown():
                            # Check cancel mission by status_code == 6
                            if self.status_code == 6:
                                rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in LIFT_MIN, aborting action")
                                feedback.feedback = "Mission cancelled by status code 6"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                return
                            
                            if self.emg_status:
                                _state_when_error = _state
                                _state = MainState.EMG_AGV
                                break
                            if self._as.is_preempt_requested():
                                feedback.feedback = "Mission preempted during JackUnload, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("Mission preempted during JackUnload")
                                self._as.set_preempted(MissionResult(success=False))
                                return
                            status = self.status_code
                            # rospy.loginfo(f"Checking status for JackUnload: {status}")
                            if status == 4 and status != pre_status:  # Hoàn thành
                                feedback.feedback = f"Completed JackUnload in matehand, Success: True"
                                self._as.publish_feedback(feedback)
                                rospy.loginfo("✅ JackUnload completed")
                                pre_status = status
                                _state = MainState.GOING_TO_OUT_OF_HUB
                                break
                            elif status == 3:  # Pause
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    rospy.sleep(0.5)
                                rospy.loginfo("✅ Task resumed, continue process...")
                                continue
                            elif status in [-3]:  # Tạm dừng hoặc lỗi
                                feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                                self._as.publish_feedback(feedback)
                                rospy.logerr(f"Failed during JackUnload: status={status}")
                                self._as.set_aborted(MissionResult(success=False))
                                return
                            else:
                                pre_status = status
                            rate.sleep()
                    
                            """
                            #       ### ####### #######         ####### #     #  #####
                            #        #  #          #            #       ##   ## #     #
                            #        #  #          #            #       # # # # #
                            #        #  #####      #            #####   #  #  # #  ####
                            #        #  #          #            #       #     # #     #
                            #        #  #          #            #       #     # #     #
                            ####### ### #          #            ####### #     #  #####
                                                        #######
                            """
                # State: LIFT_MIN_EMG
                elif _state == MainState.LIFT_MIN_EMG:
                    rospy.loginfo("Hạ bàn nâng đặt hàng do EMG")
                    self.confirm_jack_task("JackLoad", task_id=str(int(time.time()) + 154))
                    pause_task()
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in LIFT_MIN_EMG, aborting action")
                            feedback.feedback = "Mission cancelled by status code 6"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        # if self.emg_status:
                        #     _state_when_error = _state
                        #     _state = MainState.EMG_AGV
                        #     break
                        if self.emg_status:
                            if not emg_sent:
                                pause_task()
                                rospy.logwarn("EMG detected — task paused")
                                emg_sent = True
                            rospy.sleep(0.5)
                            continue
                        else:
                            if emg_sent:
                                rospy.loginfo("✅ EMG cleared — continue process...")
                                emg_sent = False

                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during matehand, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted ")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for Script: {status}")
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed bàn nâng, Success: True"
                            self._as.publish_feedback(feedback)
                            pre_status = status
                            _state = MainState.GOING_TO_OUT_OF_HUB_EMG
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-3]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.logerr(f"Failed during JackUnload: status={status}")
                            self._as.set_aborted(MissionResult(success=False))
                            return
                        else:
                            pre_status = status
                        rate.sleep()

                # State: LIFT_MAX_EMG
                elif _state == MainState.LIFT_MAX_EMG:
                    rospy.loginfo("Nang cart xong ra khoi matehand")
                    self.confirm_jack_task("JackUnload", task_id=str(int(time.time()) + 155))
                    pause_task()
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in LIFT_MAX_EMG, aborting action")
                            feedback.feedback = "Mission cancelled by status code 6"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        # if self.emg_status:
                        #     _state_when_error = _state
                        #     _state = MainState.EMG_AGV
                        #     break
                        if self.emg_status:
                            if not emg_sent:
                                pause_task()
                                rospy.logwarn("EMG detected — task paused")
                                emg_sent = True
                            rospy.sleep(0.5)
                            continue
                        else:
                            if emg_sent:
                                rospy.loginfo("✅ EMG cleared — continue process...")
                                emg_sent = False

                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted ")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        # rospy.loginfo(f"Checking status for Script: {status}")
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed liftmax, Success: True"
                            self._as.publish_feedback(feedback)
                            pre_status = status
                            _state = MainState.GOING_TO_OUT_OF_HUB_EMG
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-3]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during JackUnload: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.logerr(f"Failed during JackUnload: status={status}")
                            self._as.set_aborted(MissionResult(success=False))
                            return
                        else:
                            pre_status = status
                        rate.sleep()

                    """
                        #####  #######    ####### #     # #######    #     # #     # ######
                        #     # #     #    #     # #     #    #       #     # #     # #     #
                        #       #     #    #     # #     #    #       #     # #     # #     #
                        #  #### #     #    #     # #     #    #       ####### #     # ######
                        #     # #     #    #     # #     #    #       #     # #     # #     #
                        #     # #     #    #     # #     #    #       #     # #     # #     #
                        #####  #######    #######  #####     #       #     #  #####  ######

                    """
                # State: GOING_TO_OUT_OF_HUB
                elif _state == MainState.GOING_TO_OUT_OF_HUB:
                    # Nhiệm vụ 3: Lùi ra đến waypoint
                    rospy.logwarn(f"state GOING_TO_OUT_OF_HUB")
                    
                    # === TÍNH KHOẢNG CÁCH LÙI ĐỘNG TỪ VỊ TRÍ HIỆN TẠI ĐẾN WAITING_POSITION ===
                    if self.current_pose and pre_hub_x is not None and pre_hub_y is not None:
                        current_x = self.current_pose['x']
                        current_y = self.current_pose['y']
                        distance_to_waiting = ((pre_hub_x - current_x)**2 + (pre_hub_y - current_y)**2)**0.5
                        backup_distance = max(0.5, min(distance_to_waiting + 0.2, 2.0))  # Giới hạn 0.5m - 2.0m
                        rospy.loginfo(f"Current pose: ({current_x:.2f}, {current_y:.2f}), Waiting: ({pre_hub_x:.2f}, {pre_hub_y:.2f})")
                        rospy.loginfo(f"Calculated backup_distance: {backup_distance:.2f}m (distance_to_waiting: {distance_to_waiting:.2f}m)")
                    else:
                        backup_distance = 1.5  # Fallback nếu không có pose
                        rospy.logwarn("Cannot calculate dynamic backup_distance, using default 1.5m")
                    
                    json_obj_out_hub = {
                        "dist": backup_distance,
                        "vx": -0.1,
                        "vy": 0.0,
                        "mode": 1
                    }
                    self.send_json_obj(json_obj_out_hub, msg_type=3055, req_id=2537)
                    rospy.loginfo(f"Thực hiện lùi ra từ hub {name_hub} với khoảng cách {backup_distance:.2f}m")
                    pre_status = self.status_code
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in GOING_TO_OUT_OF_HUB, aborting action")
                            feedback.feedback = "Mission cancelled by status code 6"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        if self.emg_status:
                            _state_when_error = _state
                            _state = MainState.EMG_AGV
                            break
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during Script, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed Script to waypoint from hub {name_hub}, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Script completed")
                            pre_status = status
                            _state = MainState.DONE
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-3]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during Script: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.logerr(f"Failed during Script: status={status}")
                            self._as.set_aborted(MissionResult(success=False))
                            return
                        else:
                            pre_status = status
                        rate.sleep()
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
                    rospy.loginfo("DONE HUB")
                    # # Request update cart to control system
                    rospy.loginfo(f"Calling update_data_cart with: name_hub={name_hub}, pick_or_place={pick_or_place}, cell={cell}, cart={cart}, lot={lot}")
                    success = self.update_data_cart(name_hub=name_hub, pick_or_place=pick_or_place, cell=cell, cart=cart, lot=lot)
                    if not success:
                        feedback.feedback = f"Failed to update cart data for hub {name_hub}, Success: False"
                        self._as.publish_feedback(feedback)
                        result.success = False
                        rospy.logerr(f"Failed to update cart data for hub {name_hub}")
                        self._as.set_aborted(MissionResult(success=False))
                        return
                    # Feedback và result cuối cùng
                    if self._as.is_active():  
                        feedback.feedback = f"Mission completed: hub {name_hub} and action {action_type}, Success: True"
                        self._as.publish_feedback(feedback)
                        rospy.loginfo(f"Mission completed: hub {name_hub} and action {action_type}")
                        result.success = True
                        self._as.set_succeeded(result)
                        return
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
                    if self.emg_status:
                        rospy.logwarn("⛔ EMG_AGV active — AGV is in emergency stop!")
                        continue
                    # Khi tín hiệu EMG đã được gỡ bỏ (OFF)
                    else:
                        rospy.logwarn("✅ EMG_AGV cleared — Resuming task...")
                        delete_emg()
                        self.emg_status = False
                        if _state_when_error == MainState.DOCKING_TO_HUB:
                            _state = MainState.GOING_TO_OUT_OF_HUB_EMG
                        elif _state_when_error == MainState.LIFT_MIN:
                            _state = MainState.LIFT_MIN_EMG
                        elif _state_when_error == MainState.LIFT_MAX:
                            _state = MainState.LIFT_MAX_EMG
                        elif _state_when_error == MainState.GOING_TO_OUT_OF_HUB:
                            _state = MainState.GOING_TO_OUT_OF_AFTER_HUB_EMG 
                            # _state = MainState.GOING_TO_OUT_OF_HUB 

                        else:
                            rospy.logerr("Unknown state before EMG, cannot resume properly.")
                            _state = MainState.GOING_TO_OUT_OF_AFTER_HUB_EMG 

                        continue
                        
                        """
                         #     # #     # ######          ####### #     #  #####
                         #     # #     # #     #         #       ##   ## #     #
                         #     # #     # #     #         #       # # # # #
                         ####### #     # ######          #####   #  #  # #  ####
                         #     # #     # #     #         #       #     # #     #
                         #     # #     # #     #         #       #     # #     #
                         #     #  #####  ######          ####### #     #  #####
                                                 #######
                        """
                elif _state == MainState.GOING_TO_OUT_OF_HUB_EMG:
                    # === TÍNH KHOẢNG CÁCH LÙI ĐỘNG TỪ VỊ TRÍ HIỆN TẠI ĐẾN WAITING_POSITION ===
                    rospy.logwarn(f"[EMG] Tính khoảng cách lùi từ vị trí hiện tại đến waiting_position")
                    
                    # Tính khoảng cách từ vị trí hiện tại đến waiting_position
                    if self.current_pose and pre_hub_x is not None and pre_hub_y is not None:
                        current_x = self.current_pose['x']
                        current_y = self.current_pose['y']
                        
                        # Khoảng cách Euclidean
                        distance_to_waiting = math.sqrt(
                            (pre_hub_x - current_x)**2 + (pre_hub_y - current_y)**2
                        )
                        
                        # Đảm bảo lùi ít nhất 0.5m, tối đa 2.0m
                        backup_distance = max(0.5, min(distance_to_waiting + 0.2, 1.5))
                        
                        rospy.logwarn(f"[EMG] Vị trí hiện tại: ({current_x:.2f}, {current_y:.2f})")
                        rospy.logwarn(f"[EMG] Waiting position: ({pre_hub_x:.2f}, {pre_hub_y:.2f})")
                        rospy.logwarn(f"[EMG] Khoảng cách cần lùi: {backup_distance:.2f}m")
                    else:
                        # Fallback: nếu không có current_pose, dùng khoảng cách mặc định
                        backup_distance = 1.3
                        rospy.logwarn(f"[EMG] Không có current_pose, dùng khoảng cách mặc định: {backup_distance}m")
                    
                    json_obj_out_hub = {
                        "dist": backup_distance,
                        "vx": -0.1,
                        "vy": 0.0,
                        "mode": 1
                    }
                    self.send_json_obj(json_obj_out_hub, msg_type=3055, req_id=3855)
                    pause_task()
                    rospy.loginfo(f"Đang lùi {backup_distance:.2f}m từ hub {name_hub}")
                    pre_status = self.status_code
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in GOING_TO_OUT_OF_HUB_EMG, aborting action")
                            feedback.feedback = "Mission cancelled by status code 6"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during Script, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed Script to waypoint from hub {name_hub}, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Script completed")
                            pre_status = status
                            _state = MainState.DOCKING_TO_HUB
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-3]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during Script: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.logerr(f"Failed during Script: status={status}")
                            self._as.set_aborted(MissionResult(success=False))
                            return
                        else:
                            pre_status = status
                        rate.sleep()

                elif _state == MainState.GOING_TO_OUT_OF_AFTER_HUB_EMG:
                    # === TÍNH KHOẢNG CÁCH LÙI ĐỘNG SAU KHI ĐÃ HOÀN THÀNH LIFT ===
                    rospy.logwarn(f"[EMG AFTER HUB] Tính khoảng cách lùi từ vị trí hiện tại đến waiting_position")
                    
                    # Tính khoảng cách từ vị trí hiện tại đến waiting_position
                    if self.current_pose and pre_hub_x is not None and pre_hub_y is not None:
                        current_x = self.current_pose['x']
                        current_y = self.current_pose['y']
                        
                        # Khoảng cách Euclidean
                        distance_to_waiting = math.sqrt(
                            (pre_hub_x - current_x)**2 + (pre_hub_y - current_y)**2
                        )
                        
                        # Đảm bảo lùi ít nhất 0.5m, tối đa 1.5m
                        backup_distance = max(0.5, min(distance_to_waiting + 0.2, 1.5))
                        
                        rospy.logwarn(f"[EMG AFTER] Vị trí hiện tại: ({current_x:.2f}, {current_y:.2f})")
                        rospy.logwarn(f"[EMG AFTER] Waiting position: ({pre_hub_x:.2f}, {pre_hub_y:.2f})")
                        rospy.logwarn(f"[EMG AFTER] Khoảng cách cần lùi: {backup_distance:.2f}m")
                    else:
                        # Fallback: nếu không có current_pose, dùng khoảng cách mặc định
                        backup_distance = 1.2
                        rospy.logwarn(f"[EMG AFTER] Không có current_pose, dùng khoảng cách mặc định: {backup_distance}m")
                    
                    json_obj_out_hub = {
                        "dist": backup_distance,
                        "vx": -0.1,
                        "vy": 0.0,
                        "mode": 1
                    }
                    self.send_json_obj(json_obj_out_hub, msg_type=3055, req_id=3455)
                    pause_task()
                    rospy.loginfo(f"Đang lùi {backup_distance:.2f}m từ hub {name_hub}")
                    pre_status = self.status_code
                    while not rospy.is_shutdown():
                        # Check cancel mission by status_code == 6
                        if self.status_code == 6:
                            rospy.logwarn("[CANCEL_MISSION] Status code 6 detected in GOING_TO_OUT_OF_AFTER_HUB_EMG, aborting action")
                            feedback.feedback = "Mission cancelled by status code 6"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        
                        if self._as.is_preempt_requested():
                            feedback.feedback = "Mission preempted during Script, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("Mission preempted during Script")
                            self._as.set_preempted(MissionResult(success=False))
                            return
                        status = self.status_code
                        if status == 4 and status != pre_status:  # Hoàn thành
                            feedback.feedback = f"Completed Script to waypoint from hub {name_hub}, Success: True"
                            self._as.publish_feedback(feedback)
                            rospy.loginfo("✅ Script completed")
                            pre_status = status
                            _state = MainState.DONE
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                            continue
                        elif status in [-3]:  # Tạm dừng hoặc lỗi
                            feedback.feedback = f"Failed during Script: status={status}, Success: False"
                            self._as.publish_feedback(feedback)
                            rospy.logerr(f"Failed during Script: status={status}")
                            self._as.set_aborted(MissionResult(success=False))
                            return
                        else:
                            pre_status = status
                        rate.sleep()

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
        rospy.loginfo("Đang tắt HubActionServer.")

    def run(self):
        """Chạy vòng lặp chính."""
        rospy.spin()

if __name__ == '__main__':
    try:
        server = HubActionServer()
        server.run()
    except rospy.ROSInterruptException:
        pass
