#!/usr/bin/env python3
import json
import os
import yaml
import rospy
import rospkg
import actionlib
from std_stamped_msgs.msg import MissionAction, MissionGoal, MissionResult, MissionFeedback,StringStamped
from geometry_msgs.msg import PoseStamped
import socket
import struct
import uuid
import copy
import time
import tf.transformations as tf_trans 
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
    INIT = 1
    MOVE_OUT_CHARGE = 2
    MOVING = 3
    DONE = 4

class MoveActionServer:
    def send_cancel_to_seer(self):
        """Gửi lệnh cancel task tới SEER (msg_type=3003)."""
        try:
            PACK_FMT_STR = self.PACK_FMT_STR if hasattr(self, 'PACK_FMT_STR') else '!BBHII6s'
            header = struct.pack(
                PACK_FMT_STR,
                0x5A,      # fixed
                0x01,      # fixed
                1,         # req_id
                0,         # data length
                3003,      # msgType
                b'\x00' * 6
            )
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.settimeout(self.SOCKET_TIMEOUT)
                sock.connect((self.ROBOT_IP, self.ROBOT_PORT_NAVIGATION))
                sock.settimeout(self.SEND_RECEIVE_TIMEOUT)
                sock.sendall(header)
                rospy.logwarn("📤 Đã gửi lệnh CANCEL TASK tới SEER (msg_type=3003)")
        except Exception as e:
            rospy.logerr(f"❌ Lỗi khi gửi lệnh CANCEL TASK: {e}")
    def __init__(self):
        """Khởi tạo Move Action Server."""
        rospy.init_node('move_action_server', anonymous=True)
        self.robot_config_file_path = rospy.get_param('~robot_config_file', '')
        # Khởi tạo subscriber cho robot_status\
    
        if not self._load_config(self.robot_config_file_path):
            rospy.logerr("Failed to load configuration, shutting down.")
            rospy.signal_shutdown("Configuration load failed")
            return
        rospy.loginfo(f"robot_config_file: {self.robot_config_file_path}")
        
        # Get agv_name from server_config
        self.agv_name = self.server_config.get("agv_name", "")
        rospy.loginfo(f"agv_name: {self.agv_name}")
        self.is_charging = None
        if not self.agv_name:
            rospy.logerr("agv_name is not defined in robot_config.yaml, shutting down.")
            rospy.signal_shutdown("agv_name not defined")
            return
        
        self._initialize_variables()
        self.task_status = -1  # Giá trị mặc định
        self.status_code = -2
        self.emg_status = None
        self.current_pose = None  # Lưu vị trí hiện tại của robot
        
        self.robot_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/status_code', StringStamped, self.status_callback
        )

        self.emg_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/robot_status', StringStamped, self.emg_callback
        )
        self.robot_status_charger = rospy.Subscriber(
            f'/{self.agv_name}/robot_status', StringStamped, self.charger_callback
        )
        
        # Subscribe robot_pose để lấy vị trí hiện tại
        self.robot_pose_sub = rospy.Subscriber(
            f'/{self.agv_name}/robot_pose', PoseStamped, self.robot_pose_callback
        )
        # Khởi tạo action server
        self._action_name = f"/{self.agv_name}/move"
        self._as = actionlib.SimpleActionServer(
            self._action_name,
            MissionAction,
            execute_cb=self.execute_cb,
            auto_start=False
        )

        self._as.start()
        rospy.loginfo(f"Khởi động MoveActionServer tại {self._action_name}")
    """
    ....########.##.....##.##....##..######..########.####..#######..##....##
    ....##.......##.....##.###...##.##....##....##.....##..##.....##.###...##
    ....##.......##.....##.####..##.##..........##.....##..##.....##.####..##
    ....######...##.....##.##.##.##.##..........##.....##..##.....##.##.##.##
    ....##.......##.....##.##..####.##..........##.....##..##.....##.##..####
    ....##.......##.....##.##...###.##....##....##.....##..##.....##.##...###
    ....##........#######..##....##..######.....##....####..#######..##....##
    """
    def _initialize_variables(self):
        """Khởi tạo các biến từ file cấu hình."""
        cfg = self.server_config
        self.ROBOT_IP = cfg.get("ROBOT_IP")
        self.ROBOT_PORT_POST = cfg.get("ROBOT_PORT_POST")
        self.ROBOT_PORT_STATUS = cfg.get("ROBOT_PORT_STATUS")
        self.ROBOT_PORT_NAVIGATION = cfg.get("ROBOT_PORT_NAVIGATION")
        self.ROBOT_PORT_ROBUST = cfg.get("ROBOT_PORT_ROBUST")
        self.SOCKET_TIMEOUT = cfg.get("CONNECT_TIMEOUT", 5)
        self.SEND_RECEIVE_TIMEOUT = cfg.get("SEND_RECEIVE_TIMEOUT", 5)
        self.PACK_FMT_STR = cfg.get("PACK_FMT_STR", "!BBHII6s")
        self.TASK_STATUS_MAP = cfg.get("TASK_STATUS_MAP", {"completed": 4, "paused": 3, "error": -1})
        self.JSON_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "agv_status.json")
        rospy.loginfo("Action move started")

        # Load template JSON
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
        
    def charger_callback(self, msg):
            try:
                status_dict = json.loads(msg.data)
                # Lấy phần detail_status
                detail = status_dict.get("detail_status", {})
                # Lấy biến charging
                charging = detail.get("charging", False)
                # rospy.loginfo(f"[{self.agv_name}] Charging state: {charging}")
                self.is_charging = charging
                # rospy.loginfo(f"[{self.agv_name}] Charging state: {self.is_charging}")
            except Exception as e:
                rospy.logerr(f"Failed to parse robot_status: {e}")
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
    def send_json_obj(self, json_obj, msg_type=3051, req_id=99):
        """Gửi JSON tới robot SEER."""
        try:
            json_bytes = json.dumps(json_obj).encode('utf-8')
            json_len = len(json_bytes)

            header = struct.pack(self.PACK_FMT_STR, 0x5A, 0x01, req_id, json_len, msg_type, b'\x00' * 6)

            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.settimeout(self.SOCKET_TIMEOUT)
                # rospy.loginfo(f"Connecting to {self.ROBOT_IP}:{self.ROBOT_PORT_NAVIGATION}")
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
        
    def status_callback(self, msg):
        """Callback xử lý dữ liệu từ topic status_code."""
        try:
            self.status_code = int(msg.data)  # Chuyển đổi chuỗi thành số nguyên
            # rospy.loginfo(f"Received status_code: {self.status_code}")
        except ValueError as e:
            rospy.logerr(f"Error parsing status_code: {e}")
            self.status_code = -1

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
        
    def enable_motors(self):
        # motors = ["left", "right", "lift", "spin"] # con 1000 so 1
        motors = ["left", "right"] 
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

    def abort_on_shutdown(self, result, feedback_msg="Node shutdown"):
        if not self._as.is_active():
            return
        result.success = False
        feedback = MissionFeedback()
        feedback.feedback = feedback_msg
        self._as.publish_feedback(feedback)
        self._as.set_aborted(result)
        rospy.logwarn("Action aborted due to node shutdown")

    """
    .########.##.....##..######..##.....##.########.########
    .##........##...##..##....##.##.....##....##....##......
    .##.........##.##...##.......##.....##....##....##......
    .######......###....##.......##.....##....##....######..
    .##.........##.##...##.......##.....##....##....##......
    .##........##...##..##....##.##.....##....##....##......
    .########.##.....##..######...#######.....##....########
    """
    def execute_cb(self, goal):
        feedback = MissionFeedback()
        result = MissionResult()
        rate = rospy.Rate(10)
        _state = MainState.INIT
        self.status_code = -2
        pre_status = -2

        try:
            mission_data = json.loads(goal.mission_json)
            # rospy.logerr(mission_data)
            waypoints = mission_data
            # rospy.logerr(waypoints)
            _state = MainState.INIT
            self.enable_motors()
            # Thay thế sleep bằng sleep nhỏ kiểm tra preempt
            for _ in range(10):
                if self._as.is_preempt_requested():
                    result.success = False
                    feedback.feedback = "Mission cancelled before start (during init sleep)"
                    self._as.publish_feedback(feedback)
                    self._as.set_aborted(result)
                    rospy.logwarn("MoveActionServer: Mission cancelled before start (during init sleep).")
                    return
                time.sleep(0.1)
            # === STATE MACHINE ===
            while not rospy.is_shutdown():
                # ================= INIT =================
                if _state == MainState.INIT:                    
                    # Kiểm tra nếu bị hủy trước khi bắt đầu
                    if self._as.is_preempt_requested():
                        result.success = False
                        feedback.feedback = "Mission cancelled before start"
                        self._as.publish_feedback(feedback)
                        self._as.set_aborted(result)
                        rospy.logwarn("MoveActionServer: Mission cancelled before start.")
                        return
                    # Kiểm tra nếu đang sạc
                    if self.is_charging:
                        rospy.logwarn(f"AGV đang sạc, bỏ qua waypoint đầu tiên và ra khỏi sạc")
                        if len(waypoints) <= 1:
                            result.success = False
                            feedback.feedback = "Chỉ có 1 waypoint khi đang sạc"
                            self._as.publish_feedback(feedback)
                            self._as.set_aborted(result)
                            return
                        waypoints = waypoints[1:]
                        rospy.logwarn(f"Waypoint sau khi bỏ: {waypoints}")
                        # Gửi lệnh ra khỏi sạc
                        json_obj_out_charge = {"dist": 0.6, "vx": 0.2, "vy": 0.0, "mode": 0}
                        _state = MainState.MOVE_OUT_CHARGE
                    else:
                        if self.current_pose is not None and len(waypoints) > 0:
                            first_waypoint = waypoints[0]
                            first_pos = first_waypoint.get("position")
                            if first_pos:
                                target_x = first_pos["position"]["x"]
                                target_y = first_pos["position"]["y"]
                                current_x = self.current_pose['x']
                                current_y = self.current_pose['y']
                                # Tính khoảng cách Euclidean
                                import math
                                distance = math.sqrt((target_x - current_x)**2 + (target_y - current_y)**2)
                                # Nếu khoảng cách < 0.1m (10cm), bỏ qua điểm đầu tiên
                                if distance < 0.1:
                                    if len(waypoints) <= 1:
                                        rospy.logwarn("Chỉ có 1 waypoint và đã ở điểm đó rồi → Hoàn thành luôn")
                                        result.success = True
                                        feedback.feedback = "Already at destination"
                                        self._as.publish_feedback(feedback)
                                        self._as.set_succeeded(result)
                                        return
                                    # Bỏ điểm đầu và chuyển sang MOVING
                                    waypoints = waypoints[1:]
                                    rospy.logwarn(f"Còn {len(waypoints)} waypoints")
                        # QUAN TRỌNG: Luôn chuyển sang MOVING (dù có bỏ điểm hay không)
                        _state = MainState.MOVING

                # ============ MOVE_OUT_CHARGE ============
                # MOVE_OUT_CHARGE
                elif _state == MainState.MOVE_OUT_CHARGE:
                    self.send_json_obj(json_obj_out_charge, msg_type=3055, req_id=16254)
                    while not rospy.is_shutdown():
                        if self._as.is_preempt_requested():
                            self._as.set_preempted()
                            return
                        status = self.status_code
                        if status == 4 and status != pre_status:
                            rospy.loginfo("Ra khỏi trạm sạc thành công")
                            self.is_charging = False
                            pre_status = status
                            # Thay thế sleep bằng sleep nhỏ kiểm tra preempt
                            for _ in range(20):
                                if self._as.is_preempt_requested():
                                    self._as.set_preempted()
                                    return
                                time.sleep(0.1)
                            _state = MainState.MOVING
                            break
                        elif status == 3:  # Pause
                            rospy.logwarn("⚠️ Task paused, waiting to resume...")
                            while self.status_code == 3 and not rospy.is_shutdown():
                                rospy.sleep(0.5)
                            rospy.loginfo("✅ Task resumed, continue process...")
                        elif status == 6:  # Lỗi
                            feedback.feedback = "Failed during MOVE_OUT_CHARGE"
                            self._as.publish_feedback(feedback)
                            result.success = False
                            self._as.set_aborted(result)
                            return
                        else:
                            pre_status = status
                        rate.sleep()

                # MOVING
                elif _state == MainState.MOVING:
                    rospy.loginfo(f"Di chuyển tới {len(waypoints)} waypoint")
                    total_points = len(waypoints)
                    mission_id = str(uuid.uuid4())
                    # rospy.logwarn(f"waypoints ID: {waypoints}")
                    all_waypoints_done = True
                    for current_index, waypoint in enumerate(waypoints):
                        if self._as.is_preempt_requested():
                            # Chỉ thực sự cancel nếu status_code == 6
                            if self.status_code == 6:
                                result.success = False
                                feedback.feedback = f"Mission cancelled at waypoint {current_index+1} (status==6)"
                                self.send_cancel_to_seer()
                                self._as.publish_feedback(feedback)
                                self._as.set_aborted(result)
                                rospy.logwarn(f"MoveActionServer: Mission cancelled at waypoint {current_index+1} (status==6).")
                                all_waypoints_done = False
                                return
                        waypoint_name = waypoint.get("name", f"WP_{current_index}")
                        pos = waypoint.get("position")
                        if not pos:
                            result.success = False
                            feedback.feedback = f"Waypoint {current_index+1} thiếu position"
                            self._as.publish_feedback(feedback)
                            self._as.set_aborted(result)
                            all_waypoints_done = False
                            return

                        x = pos["position"]["x"]
                        y = pos["position"]["y"]
                        q = (pos["orientation"]["x"], pos["orientation"]["y"],
                            pos["orientation"]["z"], pos["orientation"]["w"])
                        theta = tf_trans.euler_from_quaternion(q)[2]
                        rospy.logwarn(f"Đi đến waypoint {waypoint_name}: x={x}, y={y}, theta={theta}")
                        json_obj_waypoint = {
                                "script_name": "syspy/goPath.py",
                                "script_args": {
                                    "x": x,
                                    "y": y,
                                    # "reachAngle": 0.005,
                                    "reachDist": 0.02,
                                    "backMode": 0,
                                    "coordinate": "world"
                                },
                                "operation": "Script",
                                "id": "SELF_POSITION",
                                "source_id": "SELF_POSITION",
                                "task_id": mission_id
                            }
                        # ---- CHỈ WAYPOINT CUỐI THÊM THETA ----
                        if current_index == total_points - 1:
                            # rospy.logwarn(f"Waypoint cuối → gửi theta = {theta}")
                            json_obj_waypoint["script_args"]["theta"] = theta
                            json_obj_waypoint["script_args"]["reachAngle"] = 0.005


                        req_id = 100 + current_index
                        if rospy.is_shutdown():
                            rospy.logwarn("Node is shutting down, do not send new waypoint command.")
                            self.abort_on_shutdown(result, "Node shutdown while sending waypoint")
                            all_waypoints_done = False
                            return
                        self.send_json_obj(json_obj_waypoint, msg_type=3051, req_id=req_id)
                        rospy.loginfo(f"Đi đến {waypoint_name} ({current_index+1}/{total_points})")

                        emg_paused_sent = False
                        self.status_code = -2 
                        pre_status = -2
                        # === CHỜ HOÀN THÀNH WAYPOINT NÀY ===
                        while not rospy.is_shutdown():
                            if self.emg_status:
                                if not emg_paused_sent:
                                    rospy.logwarn("EMG! Tạm dừng...")
                                    pause_task()
                                    emg_paused_sent = True
                                rate.sleep()
                                continue
                            else:
                                emg_paused_sent = False

                            if self._as.is_preempt_requested():
                                # Chỉ thực sự cancel nếu status_code == 6
                                if self.status_code == 6:
                                    result.success = False
                                    feedback.feedback = f"Mission cancelled during moving {waypoint_name} (status==6)"
                                    self.send_cancel_to_seer()
                                    self._as.publish_feedback(feedback)
                                    self._as.set_aborted(result)
                                    rospy.logwarn(f"MoveActionServer: Mission cancelled during moving {waypoint_name} (status==6).")
                                    all_waypoints_done = False
                                    return

                            status = self.status_code
                            if status == 4 and status != pre_status:
                                rospy.loginfo(f"Hoàn thành {waypoint_name}")
                                feedback.feedback = f"Reached {waypoint_name}"
                                self._as.publish_feedback(feedback)
                                break
                            elif status == 3:
                                rospy.logwarn("⚠️ Task paused, waiting to resume...")
                                while self.status_code == 3 and not rospy.is_shutdown():
                                    rospy.sleep(0.5)
                                rospy.loginfo("✅ Task resumed, continue process...")
                                continue
                            elif status == 6:
                                feedback.feedback = f"Failed during moving {waypoint_name}"
                                self._as.publish_feedback(feedback)
                                result.success = False
                                self._as.set_aborted(result)
                                all_waypoints_done = False
                                return
                            else:
                                pre_status = status
                            rate.sleep()

                    # Sau khi hoàn tất tất cả waypoint
                    if rospy.is_shutdown():
                        rospy.logwarn("Node is shutting down, do not set_succeeded.")
                        self.abort_on_shutdown(result, "Node shutdown before completion")
                        return
                    if all_waypoints_done:
                        result.success = True
                        feedback.feedback = "Mission completed!"
                        self._as.publish_feedback(feedback)
                        self._as.set_succeeded(result)
                        rospy.loginfo("MISSION COMPLETED! Đã đi hết tất cả waypoint.")
                    else:
                        rospy.logwarn("Not all waypoints completed, do not set_succeeded.")
                    return
                
        except Exception as e:
            rospy.logerr(f"Exception: {e}")
            result.success = False
            feedback.feedback = f"Error: {str(e)}"
            self._as.publish_feedback(feedback)
            self._as.set_aborted(result)
            return
    def run(self):
        """Giữ node chạy."""
        rospy.spin()

if __name__ == '__main__':
    try:
        server = MoveActionServer()
        server.run()
    except rospy.ROSInterruptException:
        pass
