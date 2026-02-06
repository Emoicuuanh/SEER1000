#!/usr/bin/env python3
import rospy
import actionlib
import json
from std_stamped_msgs.msg import MissionAction, MissionGoal  # import đúng action message

def feedback_cb(feedback):
    """Hàm callback nhận feedback từ server."""
    rospy.loginfo(f"[Feedback] {feedback.feedback}")

def send_json_goal():
    rospy.init_node("test_hub_client", anonymous=True)

    # Lấy agv_name từ tham số ROS (hoặc mặc định)
    agv_name = rospy.get_param("~agv_name", "SEER1000_01")
    json_path = "/home/sangmeiko/SEER_ws_camel_1000/src/run_multiple_seer/mission_test/mission_hub_to_hub.json"

    # Tên action server
    action_name = f"/{agv_name}/hub"
    rospy.loginfo(f"🔗 Kết nối tới action server: {action_name}")

    # Tạo client
    client = actionlib.SimpleActionClient(action_name, MissionAction)
    client.wait_for_server()
    rospy.loginfo("✅ Đã kết nối tới HubActionServer!")

    # Đọc file JSON
    try:
        with open(json_path, "r") as f:
            mission_data = json.load(f)
    except Exception as e:
        rospy.logerr(f"Lỗi khi đọc file JSON {json_path}: {e}")
        return

    # Tạo goal
    goal = MissionGoal()
    goal.mission_json = json.dumps(mission_data)

    rospy.loginfo(f"📤 Gửi goal đến server {action_name} ...")
    client.send_goal(goal, feedback_cb=feedback_cb)

    # Chờ kết quả
    rospy.loginfo("⏳ Đang chờ kết quả ...")
    client.wait_for_result()
    result = client.get_result()

    if result:
        rospy.loginfo(f"✅ Kết quả từ server: success = {result.success}")
    else:
        rospy.logwarn("⚠️ Không nhận được kết quả từ server!")

if __name__ == "__main__":
    try:
        send_json_goal()
    except rospy.ROSInterruptException:
        pass
