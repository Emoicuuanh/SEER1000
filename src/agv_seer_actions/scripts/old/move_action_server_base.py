#!/usr/bin/env python3
import json
import os
import yaml
import rospy
import rospkg
import actionlib
from std_stamped_msgs.msg import MissionAction, MissionGoal, MissionResult, MissionFeedback,StringStamped
import socket
import struct
import uuid
import copy
import time
import tf.transformations as tf_trans 
# // 0: forward, 1: backward
class MoveActionServer:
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

        if not self.agv_name:
            rospy.logerr("agv_name is not defined in robot_config.yaml, shutting down.")
            rospy.signal_shutdown("agv_name not defined")
            return
        
        self._initialize_variables()
        self.task_status = -1  # Giá trị mặc định
        self.robot_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/status_code', StringStamped, self.status_callback
        )

        self.robot_status_charger = rospy.Subscriber(
            f'/{self.agv_name}/robot_status', StringStamped, self.charger_callback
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
        """Xử lý goal từ action client."""
        feedback = MissionFeedback()
        result = MissionResult()
        rate = rospy.Rate(10)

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

        self.send_json_obj(json_set_DO, msg_type=3051, req_id=222)
        rate.sleep()

        # Di chuyen
        try:
            # Phân tích goal.mission_json
            mission_data = json.loads(goal.mission_json)
            # print(mission_data)
            waypoints = mission_data
            rospy.loginfo(f"Waypoint {waypoints}")

            # if self.is_charging:
            #     abc = waypoints[1:]
            #     rospy.loginfo(f"Waypoint after {abc}")
            #     rospy.loginfo(f"is_charging  {self.is_charging}")

            if not waypoints:
                result.success = False
                feedback.feedback = "No waypoints found in mission JSON, Success: False"
                self._as.publish_feedback(feedback)
                # rospy.logerr("No waypoints found in mission JSON")
                self._as.set_aborted(result)
                return
                            
            total_points = len(waypoints)
            current_index = 0
            mission_id = str(uuid.uuid4())
            pre_status = -1
            # Duyệt từng waypoint
            for waypoint in waypoints:

                # if current_index == 0 and self.is_charging:
                #     rospy.loginfo(f"⚡ Robot đang sạc → bỏ qua waypoint đầu tiên: {waypoint.get('name', 'unknown')}")
                #     current_index += 1
                #     continue

                # Lấy thông tin vị trí và tên waypoint
                position_data = waypoint.get("position")
                waypoint_name = waypoint.get("name")
                if not position_data or not waypoint_name:
                    result.success = False
                    feedback.feedback = f"No position data or name found for waypoint {current_index + 1}, Success: False"
                    self._as.publish_feedback(feedback)
                    # rospy.logerr(f"No position data or name found for waypoint {current_index + 1}")
                    self._as.set_aborted(result)
                    return

                # Lấy x, y và quaternion
                x = position_data["position"]["x"]
                y = position_data["position"]["y"]
                quaternion = (
                    position_data["orientation"]["x"],
                    position_data["orientation"]["y"],
                    position_data["orientation"]["z"],
                    position_data["orientation"]["w"]
                )

                # Chuyển đổi quaternion sang góc Euler (theta - góc yaw)
                euler = tf_trans.euler_from_quaternion(quaternion)
                theta = euler[2]

                # Các tham số khác (mặc định)
                reachAngle = 0.05
                reachDist = 0.01
                backMode = 1  #lùi\ \

                # Tạo JSON từ template
                json_obj = copy.deepcopy(self.template)
                json_obj["script_args"]["x"] = x
                json_obj["script_args"]["y"] = y
                json_obj["script_args"]["theta"] = theta
                json_obj["script_args"]["reachAngle"] = reachAngle
                json_obj["script_args"]["reachDist"] = reachDist
                json_obj["script_args"]["backMode"] = backMode
                json_obj["task_id"] = str(12344321)

                # Gửi lệnh tới robot
                try:
                    self.send_json_obj(json_obj, msg_type=3051, req_id=100 + current_index)
                    # rospy.loginfo(f"📦 JSON gửi sang SEER: {json.dumps(json_obj, indent=2)}")
                except Exception as e:
                    result.success = False
                    feedback.feedback = f"Failed to send command for waypoint {waypoint_name}: {str(e)}, Success: False"
                    self._as.publish_feedback(feedback)
                    # rospy.logerr(f"Failed to send command for waypoint {waypoint_name}: {str(e)}")
                    self._as.set_aborted(result)
                    return

                # Cập nhật feedback
                feedback.feedback = f"Mission {mission_id}: Moving to waypoint {waypoint_name} ({current_index + 1}/{total_points})"
                self._as.publish_feedback(feedback)
                # rospy.loginfo(f"✅ Sent waypoint {waypoint_name} ({current_index + 1}/{total_points}): (x={x}, y={y}, theta={theta})")

                # Chờ robot hoàn thành điểm
                while not rospy.is_shutdown():
                    if self._as.is_preempt_requested():
                        result.success = False
                        feedback.feedback = f"Mission {mission_id}: Preempted at waypoint {waypoint_name}, Success: False"
                        self._as.publish_feedback(feedback)
                        rospy.loginfo(f"Mission {mission_id}: Preempted at waypoint {waypoint_name}")
                        self._as.set_preempted(result)
                        return

                    status = self.status_code
                    # print("========================")
                    # print(status)
                    if status == 4 and status != pre_status:  # Completed
                        feedback.feedback = f"Mission {mission_id}: Reached waypoint {waypoint_name} ({current_index + 1}/{total_points}), Success: True"
                        self._as.publish_feedback(feedback)
                        rospy.loginfo(f"✅ Waypoint {waypoint_name} completed")
                        pre_status = status
                        break
                    elif status in [3, -1]:  # Paused or error
                        result.success = False
                        feedback.feedback = f"Failed at waypoint {waypoint_name}: status={status}, Success: False"
                        self._as.publish_feedback(feedback)
                        rospy.logerr(f"Failed at waypoint {waypoint_name}: status={status}")
                        self._as.set_aborted(result)
                        pre_status = status
                        return
                    else:
                        pre_status=status
                    rate.sleep()

                current_index += 1

            # Tất cả waypoints đã hoàn tất
            result.success = True
            feedback.feedback = f"Mission {mission_id} completed: All {total_points} waypoints reached, Success: True"
            self._as.publish_feedback(feedback)
            rospy.loginfo(f"Mission {mission_id} completed: All {total_points} waypoints reached")
            self._as.set_succeeded(result)

        except Exception as e:
            result.success = False
            feedback.feedback = f"Error processing mission: {str(e)}, Success: False"
            self._as.publish_feedback(feedback)
            rospy.logerr(f"Error processing mission: {str(e)}")
            self._as.set_aborted(result)

    def run(self):
        """Giữ node chạy."""
        rospy.spin()

if __name__ == '__main__':
    try:
        server = MoveActionServer()
        server.run()
    except rospy.ROSInterruptException:
        pass