#!/usr/bin/env python3
import json
import os
import yaml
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

class ChargeActionServer:
    """
    .####.##....##.####.########
    ..##..###...##..##.....##...
    ..##..####..##..##.....##...
    ..##..##.##.##..##.....##...
    ..##..##..####..##.....##...
    ..##..##...###..##.....##...
    .####.##....##.####....##...
    """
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

        self.robot_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/status_code', StringStamped, self.status_callback
        )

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
        self.CHARGE_IP = cfg.get("CHARGE_IP")
        self.PORT_CHARGE = int(cfg.get("PORT_CHARGE"))
        self.CHARGE_PRE_ADDRESS = cfg.get("CHARGE_PRE_ADDRESS")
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

    def send_charger_commands(self):
        packets = [
            {
                "hex": "00 01 00 00 00 15 01 10 00 10 00 07 0E 01 F4 02 58 03 84 00 00 00 00 02 24 01 2C",
                "success_msg": "Cài đặt thông số sạc thành công",
                "fail_msg": "Lỗi khi cài đặt thông số sạc"
            },
            {
                "hex": "00 01 00 00 00 06 01 05 00 13 FF 00",
                "success_msg": "Bật trạm sạc ON",
                "fail_msg": "Lỗi khi bật trạm sạc"
            }
        ]

        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(2)  # timeout 2s 
                s.connect((self.CHARGE_IP, self.PORT_CHARGE))

                for i, pkt in enumerate(packets):
                    data = bytes.fromhex(pkt["hex"])
                    success = False

                    for attempt in range(3):  # thử gửi lại tối đa 3 lần
                        try:
                            s.sendall(data)
                            resp = s.recv(1024)
                            if resp:  # có phản hồi
                                print(pkt["success_msg"])
                                success = True
                                break
                        except Exception as e:
                            print(f"Thử lần {attempt+1} thất bại: {e}")

                    if not success:
                        print(pkt["fail_msg"])
                        return False

                    if i == 0:
                        time.sleep(0.5)  # sau gói 1 thì chờ 0.5s trước khi gửi gói 2

            return True

        except Exception as e:
            print("Lỗi kết nối tới trạm sạc:", e)
            return False


    def check_status_task(self, rate, action_name):
        """Chờ trạng thái hoàn thành của hành động."""
        while not rospy.is_shutdown():
            if self._as.is_preempt_requested():
                feedback = MissionFeedback()
                feedback.feedback = f"Mission preempted during {action_name}, Success: False"
                self._as.publish_feedback(feedback)
                rospy.loginfo(f"Mission preempted during {action_name}")
                self._as.set_preempted(MissionResult(success=False))
                return False

            status = self.status_code
            # rospy.loginfo(f"Checking status for {action_name}: {status}")
            if status == 4:  # Completed
                rospy.loginfo(f"✅ {action_name} completed")
                return True
            elif status in [3, -1]:  # Paused or error
                feedback = MissionFeedback()
                feedback.feedback = f"Failed during {action_name}: status={status}, Success: False"
                self._as.publish_feedback(feedback)
                rospy.logerr(f"Failed during {action_name}: status={status}")
                return False
            rate.sleep()
        return False

    def execute_cb(self, goal):
        """Xử lý goal từ action client."""
        feedback = MissionFeedback()
        result = MissionResult()
        rate = rospy.Rate(10)

        try:
            # Kiểm tra param
            if self.CHARGE_ADDRESS is None:
                feedback.feedback = "No charge_address"
                self._as.publish_feedback(feedback)
                rospy.logerr("No charge_address found in yaml")
                self._as.set_aborted(MissionResult(success=False))
                return
            """
            .##.....##..#######..##.....##.########.........########..########..########
            .###...###.##.....##.##.....##.##...............##.....##.##.....##.##......
            .####.####.##.....##.##.....##.##...............##.....##.##.....##.##......
            .##.###.##.##.....##.##.....##.######...........########..########..######..
            .##.....##.##.....##..##...##..##...............##........##...##...##......
            .##.....##.##.....##...##.##...##...............##........##....##..##......
            .##.....##..#######.....###....########.#######.##........##.....##.########
            """
            # Nhiệm vụ 1: Di chuyển tới sạc
            # Tạo JSON từ template
            json_move_pre_charge = {
                "id": f"{self.CHARGE_PRE_ADDRESS}",
                "source_id": "SELF_POSITION"
            }            
            self.send_json_obj(json_move_pre_charge, msg_type=3051, req_id=221)

            rospy.loginfo(f"Thực hiện di chuyển tới điểm trước sạc")
            pre_status = int(self.status_code)
            while not rospy.is_shutdown():
                if self._as.is_preempt_requested():
                    feedback.feedback = f"Mission preempted during moving to pre charge, Success: False"
                    self._as.publish_feedback(feedback)
                    rospy.loginfo(f"Mission preempted during moving to pre charge")
                    self._as.set_preempted(MissionResult(success=False))
                    return
                status = int(self.status_code)
                # rospy.loginfo(f"Checking status for moving to pre charge: {status}")
                if status == 4 and status != pre_status:  # Hoàn thành
                    feedback.feedback = f"Completed moving to pre charge at charge {self.CHARGE_ADDRESS }, Success: True"
                    self._as.publish_feedback(feedback)
                    rospy.loginfo(f"✅ moving to pre charge completed")
                    pre_status = status
                    break
                elif status in [3, -1]:  # Tạm dừng hoặc lỗi
                    feedback.feedback = f"Failed during moving to pre charge : status={status}, Success: False"
                    self._as.publish_feedback(feedback)
                    rospy.logerr(f"Failed during moving to pre charge : status={status}")
                    self._as.set_aborted(MissionResult(success=False))
                    return
                else:
                    pre_status = status
                rate.sleep()

            """
            ..######..########.##....##.########......######..##.....##....###....########...######...########
            .##....##.##.......###...##.##.....##....##....##.##.....##...##.##...##.....##.##....##..##......
            .##.......##.......####..##.##.....##....##.......##.....##..##...##..##.....##.##........##......
            ..######..######...##.##.##.##.....##....##.......#########.##.....##.########..##...####.######..
            .......##.##.......##..####.##.....##....##.......##.....##.#########.##...##...##....##..##......
            .##....##.##.......##...###.##.....##....##....##.##.....##.##.....##.##....##..##....##..##......
            ..######..########.##....##.########......######..##.....##.##.....##.##.....##..######...########
            """
            time.sleep(0.25)
            # Nhiệm vụ 2: SET DO
            json_set_DO = {
                "script_name": "syspy/setDO.py",
                "script_args": {
                    "DO": [
                    {
                        "id": 7,
                        "status": True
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

            #  Gửi tín hiệu khởi động trạm sạc - sẵn sàng sạc
            self.send_charger_commands()
            time.sleep(0.25)

            """
            .##.....##..#######..##.....##.########..........######..##.....##....###....########...######...########
            .###...###.##.....##.##.....##.##...............##....##.##.....##...##.##...##.....##.##....##..##......
            .####.####.##.....##.##.....##.##...............##.......##.....##..##...##..##.....##.##........##......
            .##.###.##.##.....##.##.....##.######...........##.......#########.##.....##.########..##...####.######..
            .##.....##.##.....##..##...##..##...............##.......##.....##.#########.##...##...##....##..##......
            .##.....##.##.....##...##.##...##...............##....##.##.....##.##.....##.##....##..##....##..##......
            .##.....##..#######.....###....########.#######..######..##.....##.##.....##.##.....##..######...########
            """

            # Nhiệm vụ 3: Docking vào sạc
            json_moving_charge = {
                "id": f"{self.CHARGE_ADDRESS }",
                "source_id": "SELF_POSITION",
                "task_id": f"{int(time.time())}",
                "recognize": True,
                "recfile": f"charger/MKHC.charger"
            }
            self.send_json_obj(json_moving_charge, msg_type=3051, req_id=223)
            rospy.loginfo(f"Thực hiện moving to charge {self.CHARGE_ADDRESS}")
            pre_status = self.status_code
            while not rospy.is_shutdown():
                if self._as.is_preempt_requested():
                    feedback.feedback = f"Mission preempted during moving to charge, Success: False"
                    self._as.publish_feedback(feedback)
                    rospy.loginfo(f"Mission preempted during moving to charge")
                    self._as.set_preempted(MissionResult(success=False))
                    return
                status = self.status_code
                # rospy.loginfo(f"Checking status for moving to charge: {status}")
                if status == 4 and status != pre_status:  # Hoàn thành
                    feedback.feedback = f"Completed moving to charge at charge {self.CHARGE_ADDRESS}, Success: True"
                    self._as.publish_feedback(feedback)
                    rospy.loginfo(f"✅ moving to charge completed")
                    pre_status = status
                    break
                elif status in [3, -1]:  # Tạm dừng hoặc lỗi
                    feedback.feedback = f"Failed during moving to charge: status={status}, Success: False"
                    self._as.publish_feedback(feedback)
                    rospy.logerr(f"Failed during moving to charge: status={status}")
                    self._as.set_aborted(MissionResult(success=False))
                    return
                else:
                    pre_status = status
                rate.sleep()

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