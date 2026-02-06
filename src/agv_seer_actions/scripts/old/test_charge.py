#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Test gửi nguyên file JSON (ví dụ 3051_task.json) tới move_action_server của SEER
"""

import rospy
import actionlib
import json
from actionlib_msgs.msg import GoalStatus
from std_stamped_msgs.msg import MissionAction, MissionGoal


class MoveActionClient:
    def __init__(self, agv_name="SEER1000_01"):
        """Khởi tạo action client."""
        self.agv_name = agv_name
        rospy.init_node('move_action_test', anonymous=True)

        # Kết nối tới action server SEER
        self.client = actionlib.SimpleActionClient(
            f'/{self.agv_name}/docking_charger',
            MissionAction
        )
        rospy.loginfo("⏳ Đang đợi kết nối tới move_action_server...")
        self.client.wait_for_server()
        rospy.loginfo("✅ Đã kết nối tới move_action_server!")

    def send_json_goal(self, json_path):
        """Đọc và gửi nguyên nội dung JSON tới server."""
        try:
            with open(json_path, "r", encoding="utf-8") as f:
                json_data = json.load(f)
        except Exception as e:
            rospy.logerr(f"❌ Lỗi đọc file JSON: {e}")
            return

        goal = MissionGoal()
        goal.mission_json = json.dumps(json_data, indent=4)

        rospy.loginfo(f"🚀 Gửi mission từ file: {json_path}")
        self.client.send_goal(
            goal,
            done_cb=self.done_callback,
            feedback_cb=self.feedback_callback
        )

        # Theo dõi tiến trình cho đến khi server thực sự hoàn tất
        rate = rospy.Rate(2)
        while not rospy.is_shutdown():
            state = self.client.get_state()
            if state == GoalStatus.SUCCEEDED:
                rospy.loginfo("✅ Mission hoàn tất thành công (SUCCEEDED)")
                break
            elif state in [GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.PREEMPTED]:
                rospy.logwarn(f"⚠️ Mission kết thúc bất thường: state={state}")
                break
            rate.sleep()

    def feedback_callback(self, feedback):
        """Nhận và in thông tin feedback."""
        rospy.loginfo(f"📡 Feedback: {feedback.feedback}")

    def done_callback(self, status, result):
        """Khi server báo hoàn tất."""
        rospy.loginfo(f"🏁 Kết quả cuối cùng → status: {status}, success={result.success}")


if __name__ == "__main__":
    try:
        client = MoveActionClient()

        # ⚙️ Đường dẫn file JSON test
        json_path = "/home/sangmeiko/SEER_ws_camel_1000/src/run_multiple_seer/mission_test/mission_go_to_charger.json"

        client.send_json_goal(json_path)

    except rospy.ROSInterruptException:
        rospy.logerr("❌ Chương trình bị ngắt!")
