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
from std_stamped_msgs.srv import UpdateCart
from geometry_msgs.msg import PoseStamped, Point, Quaternion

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
        self.jack_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/jack_status', StringStamped, self.jack_callback
        )

        self.robot_status_sub = rospy.Subscriber(
            f'/{self.agv_name}/status_code', StringStamped, self.status_callback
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

    def _save_error_state(self, mission_data, action_stage, action_name, status):
        """Lưu trạng thái lỗi/EMG vào file để có thể resume sau khi cleared."""
        state = {
            "timestamp": time.time(),
            "status": status,
            "action_stage": action_stage,
            "action_name": action_name,
            "mission": mission_data
        }
        try:
            with open(self.JSON_FILE, 'w') as f:
                json.dump(state, f)
            rospy.loginfo(f"Saved error state to {self.JSON_FILE}: {state}")
        except Exception as e:
            rospy.logerr(f"Failed to save error state: {e}")

    def _load_error_state(self):
        """Tải trạng thái lỗi nếu tồn tại."""
        try:
            if os.path.exists(self.JSON_FILE):
                with open(self.JSON_FILE, 'r') as f:
                    return json.load(f)
        except Exception as e:
            rospy.logerr(f"Failed to load error state: {e}")
        return None

    def _clear_error_state(self):
        """Xoá file trạng thái lỗi."""
        try:
            if os.path.exists(self.JSON_FILE):
                os.remove(self.JSON_FILE)
                rospy.loginfo(f"Cleared error state file {self.JSON_FILE}")
        except Exception as e:
            rospy.logerr(f"Failed to clear error state: {e}")

    def _wait_until_cleared(self, rate, action_name):
        """Chờ tới khi status không còn ở trạng thái paused/error nữa."""
        feedback = MissionFeedback()
        while not rospy.is_shutdown():
            if self._as.is_preempt_requested():
                feedback.feedback = f"Mission preempted while waiting for error to clear during {action_name}, Success: False"
                self._as.publish_feedback(feedback)
                rospy.loginfo(feedback.feedback)
                self._as.set_preempted(MissionResult(success=False))
                return False

            if self.status_code not in [3, -1]:
                rospy.loginfo(f"Status cleared (status={self.status_code}) for {action_name}, resuming mission")
                self._clear_error_state()
                return True

            feedback.feedback = f"Waiting for error/EMG to clear during {action_name}: status={self.status_code}"
            self._as.publish_feedback(feedback)
            rospy.loginfo(feedback.feedback)
            rate.sleep()
        return False

    def _handle_pause_or_error(self, mission_data, action_stage, action_name, status, rate):
        """Gọi khi gặp trạng thái paused/error: lưu lại và chờ cho tới khi cleared, sau đó resume.

        Trả về True nếu resumed thành công, False nếu bị preempt hoặc shutdown.
        """
        # Lưu trạng thái để có thể dùng ngoài process hoặc sau khởi động lại nếu cần
        try:
            self._save_error_state(mission_data, action_stage, action_name, status)
        except Exception:
            rospy.logerr("Error while saving error state")

        # Thông báo và chờ
        return self._wait_until_cleared(rate, action_name)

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

    def docking_to_hub(self, rate, action_name):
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

    # def update_data_cart(self, name_hub, pick_or_place, cell, cart, lot):

    #     data_cart = {
    #         "pick_or_place": pick_or_place,
    #         "name_hub": name_hub,
    #         "cell": cell,
    #         "cart": cart,
    #         "lot": lot
    #     }

    #     # Publish dưới dạng JSON StringStamped
    #     data_cart_msg = StringStamped()
    #     data_cart_msg.stamp = rospy.Time.now()
    #     data_cart_msg.data = json.dumps(data_cart)
    #     self.request_update_cart_pub.publish(data_cart_msg)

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
            hub_name = position.get("name")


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
            if action_type == "JackLoad" and self.jack_status == "True":
                # Bàn nâng đang nâng, cần hạ trước khi vào hub để nâng
                rospy.loginfo("Hạ bàn nâng trước khi nâng hàng")
                self.confirm_jack_task("JackUnload", task_id=str(int(time.time()) + 154))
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
                        break
                    elif status in [3, -1]:  # Tạm dừng hoặc lỗi -> lưu trạng thái và chờ tới khi cleared
                        rospy.logwarn(f"Encountered pause/error during JackUnload: status={status}, saving state and waiting to resume")
                        ok = self._handle_pause_or_error(mission_data, 'jack_unload_before_dock', 'JackUnload', status, rate)
                        if not ok:
                            # preempted or shutdown while waiting
                            return
                        # resumed, continue loop and wait for completion
                    else:
                        pre_status = status
                    rate.sleep()

            elif action_type == "JackUnload" and self.jack_status == "False":
                # Bàn nâng đang hạ, cần nâng trước khi vào hub để hạ
                rospy.loginfo("Nâng bàn nâng trước khi hạ hàng")
                self.confirm_jack_task("JackLoad", task_id=str(int(time.time()) + 1536))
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
                        break
                    elif status in [3, -1]:  # Tạm dừng hoặc lỗi -> lưu trạng thái và chờ
                        rospy.logwarn(f"Encountered pause/error during JackLoad: status={status}, saving state and waiting to resume")
                        ok = self._handle_pause_or_error(mission_data, 'jack_load_before_dock', 'JackLoad', status, rate)
                        if not ok:
                            return
                    else:
                        pre_status = status
                    rate.sleep()

            # Nhiệm vụ 2: Docking vào hub
            json_obj_load = {
                "id": f"{hub_name}",
                "source_id": "SELF_POSITION",
                "task_id": f"{int(time.time())}",
                "operation": f"{action_type}",
                "recognize": True,
                "recfile": f"shelf/s0002.shelf"
            }
            self.send_json_obj(json_obj_load, msg_type=3051, req_id=220)
            rospy.loginfo(f"Thực hiện {action_type} hub {hub_name}")
            pre_status = self.status_code
            while not rospy.is_shutdown():
                if self._as.is_preempt_requested():
                    feedback.feedback = f"Mission preempted during {action_type}, Success: False"
                    self._as.publish_feedback(feedback)
                    rospy.loginfo(f"Mission preempted during {action_type}")
                    self._as.set_preempted(MissionResult(success=False))
                    return
                status = self.status_code
                # rospy.loginfo(f"Checking status for {action_type}: {status}")
                if status == 4 and status != pre_status:  # Hoàn thành
                    feedback.feedback = f"Completed {action_type} at hub {hub_name}, Success: True"
                    self._as.publish_feedback(feedback)
                    rospy.loginfo(f"✅ {action_type} completed")
                    pre_status = status
                    break
                elif status in [3, -1]:  # Tạm dừng hoặc lỗi -> lưu trạng thái và chờ
                    rospy.logwarn(f"Encountered pause/error during {action_type} at hub: status={status}, saving state and waiting to resume")
                    ok = self._handle_pause_or_error(mission_data, 'dock_action', action_type, status, rate)
                    if not ok:
                        return
                    # resumed, continue loop
                else:
                    pre_status = status
                rate.sleep()

            # Nhiệm vụ 3: Lùi ra đến waypoint
            json_obj_backward = {
                "script_name": "syspy/goPath.py",
                "script_args": {
                    "x": pre_hub_x,
                    "y": pre_hub_y,
                    "reachAngle": 0.003,
                    "reachDist": 0.001,
                    "backMode": 1,
                    "coordinate": "world"
                },
                "operation": "Script",
                "id": "SELF_POSITION",
                "source_id": "SELF_POSITION",
                "task_id": str(int(time.time()) + 1025)
            }
            self.send_json_obj(json_obj_backward, msg_type=3051, req_id=201)
            rospy.loginfo(f"Thực hiện lùi ra từ hub {hub_name}")
            pre_status = self.status_code
            while not rospy.is_shutdown():
                if self._as.is_preempt_requested():
                    feedback.feedback = "Mission preempted during Script, Success: False"
                    self._as.publish_feedback(feedback)
                    rospy.loginfo("Mission preempted during Script")
                    self._as.set_preempted(MissionResult(success=False))
                    return
                status = self.status_code
                # rospy.loginfo(f"Checking status for Script: {status}")
                if status == 4 and status != pre_status:  # Hoàn thành
                    feedback.feedback = f"Completed Script to waypoint from hub {hub_name}, Success: True"
                    self._as.publish_feedback(feedback)
                    rospy.loginfo("✅ Script completed")
                    pre_status = status
                    break
                elif status in [3, -1]:  # Tạm dừng hoặc lỗi -> lưu trạng thái và chờ
                    rospy.logwarn(f"Encountered pause/error during Script to waypoint: status={status}, saving state and waiting to resume")
                    ok = self._handle_pause_or_error(mission_data, 'back_to_waypoint', 'Script', status, rate)
                    if not ok:
                        return
                    # resumed, continue loop
                else:
                    pre_status = status
                rate.sleep()
            # # Request update cart to control system
            # rospy.loginfo(f"Calling update_data_cart with: name_hub={name_hub}, pick_or_place={pick_or_place}, cell={cell}, cart={cart}, lot={lot}")
            # self.update_data_cart(name_hub=name_hub, pick_or_place=pick_or_place ,cell=cell, cart=cart, lot=lot)

            # Gọi service update_cart thay vì publish topic
            rospy.loginfo(f"Calling update_data_cart with: name_hub={name_hub}, pick_or_place={pick_or_place}, cell={cell}, cart={cart}, lot={lot}")
            success = self.update_data_cart(name_hub=name_hub, pick_or_place=pick_or_place, cell=cell, cart=cart, lot=lot)
            if not success:
                feedback.feedback = f"Failed to update cart data for hub {name_hub}, Success: False"
                self._as.publish_feedback(feedback)
                rospy.logerr(f"Failed to update cart data for hub {name_hub}")
                self._as.set_aborted(MissionResult(success=False))
                return

            # Feedback và result cuối cùng
            feedback.feedback = f"Mission completed: Hub {hub_name} and action {action_type}, Success: True"
            self._as.publish_feedback(feedback)
            rospy.loginfo(f"Mission completed: Hub {hub_name} and action {action_type}")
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
