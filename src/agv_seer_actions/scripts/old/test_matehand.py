#!/usr/bin/env python3

import rospy
import actionlib
import json
from std_stamped_msgs.msg import MissionAction, MissionGoal 
import yaml

class TestMatehandClient(object):
    def __init__(self, agv_name):
        self.agv_name = agv_name
        self._action_name = f"/{self.agv_name}/matehand"
        
        # Tạo action client
        self._client = actionlib.SimpleActionClient(self._action_name, MissionAction)
        rospy.loginfo(f"Đang chờ action server tại {self._action_name}...")
        self._client.wait_for_server()
        rospy.loginfo("Kết nối thành công với action server!")

    def send_goal(self, mission_json_str):
        # Tạo goal
        goal = MissionGoal()
        goal.mission_json = mission_json_str  # Gán JSON string vào trường mission_json
        
        # Callback xử lý kết quả
        def done_cb(status, result):
            if status == actionlib.GoalStatus.SUCCEEDED:
                rospy.loginfo("Goal hoàn thành thành công!")
                rospy.loginfo(f"Result: {result}")
            elif status == actionlib.GoalStatus.ABORTED:
                rospy.logwarn("Goal bị hủy bỏ!")
            else:
                rospy.logerr(f"Goal thất bại với status: {status}")
        
        # Callback xử lý feedback (tùy chọn)
        def feedback_cb(feedback):
            rospy.loginfo(f"Feedback: {feedback}")
        
        # Gửi goal
        rospy.loginfo("Đang gửi goal...")
        self._client.send_goal(goal, done_cb=done_cb, feedback_cb=feedback_cb)
        rospy.loginfo("Qua buoc send goal.")

        # Chờ hoàn thành (timeout 60 giây, bạn có thể điều chỉnh)
        self._client.wait_for_result(timeout=rospy.Duration(500))
        rospy.loginfo("Qua buoc wait for result.")

        if self._client.get_state() == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo("Test hoàn thành!")
        else:
            rospy.logerr("Test thất bại!")

if __name__ == '__main__':
    rospy.init_node('test_matehand_client')
    
    agv_name = "SEER1000_01" 

    # JSON goal từ bạn
    mission_dict = {
        "pick_or_place": False,
        "spin_cart": True,
        "angle_spin":1.57,
        "position": {
            "x": -2.054,
            "y": 0.117,
            "name": "pose_17564337739",
            "ceil": 0
        },
        "name": "AP7",
        "cell": 0,
        "cart": "1",
        "lot": "L1",
        "waiting_position": {
            "x": 1.933,
            "y": 0.194
        }
    }
    mission_json_str = json.dumps(mission_dict)
    
    client = TestMatehandClient(agv_name)
    client.send_goal(mission_json_str)




    