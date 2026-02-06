#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Test chương trình di chuyển robot qua move_action_server
"""

import rospy
import actionlib
import json
from std_stamped_msgs.msg import MissionAction, MissionGoal
from geometry_msgs.msg import Point, Quaternion
import tf.transformations as tf_trans
import math

class MoveActionClient:
    def __init__(self, agv_name="SEER1000_01"):
        """Khởi tạo action client."""
        self.agv_name = agv_name
        rospy.init_node('move_action_test', anonymous=True)
        
        # Tạo action client
        self.client = actionlib.SimpleActionClient(
            f'/{self.agv_name}/move',
            MissionAction
        )
        rospy.loginfo("Đợi kết nối tới move_action_server...")
        self.client.wait_for_server()
        rospy.loginfo("Đã kết nối tới move_action_server!")

    def create_waypoint(self, x, y, theta_deg):
        """Tạo waypoint với góc theo độ."""
        # Chuyển góc từ độ sang quaternion
        quaternion = tf_trans.quaternion_from_euler(0, 0, math.radians(theta_deg))
        
        waypoint = {
            "name": f"point_{x}_{y}_{theta_deg}",
            "position": {
                "position": {
                    "x": float(x),
                    "y": float(y),
                    "z": 0.0
                },
                "orientation": {
                    "x": quaternion[0],
                    "y": quaternion[1],
                    "z": quaternion[2],
                    "w": quaternion[3]
                }
            }
        }
        return waypoint

    def send_goal(self, waypoints):
        """Gửi goal tới action server."""
        goal = MissionGoal()
        goal.mission_json = json.dumps(waypoints)
        
        rospy.loginfo("Gửi goal...")
        self.client.send_goal(
            goal,
            done_cb=self.done_callback,
            feedback_cb=self.feedback_callback
        )
        return self.client.wait_for_result()

    def feedback_callback(self, feedback):
        """In thông tin feedback."""
        rospy.loginfo(f"Feedback: {feedback.feedback}")

    def done_callback(self, status, result):
        """Xử lý kết quả."""
        if status == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo(f"Goal hoàn thành: {result.success}")
        else:
            rospy.logwarn(f"Goal không hoàn thành, status: {status}")

if __name__ == "__main__":
    try:
        client = MoveActionClient()
        
        # Danh sách điểm cần test
        points = [
            (-0.209, 0.815, 0),      # Điểm 1
            (1.175, 0.815, 0)        # Điểm 2
        ]

        # Tạo danh sách waypoints
        waypoints = []
        for x, y, theta in points:
            waypoint = client.create_waypoint(x, y, theta)
            waypoints.append(waypoint)

        # Gửi waypoints tới action server
        rospy.loginfo(f"Gửi {len(waypoints)} điểm...")
        success = client.send_goal(waypoints)
        
        if success:
            rospy.loginfo("Hoàn thành tất cả các điểm!")
        else:
            rospy.logerr("Có lỗi xảy ra khi thực hiện các điểm!")

    except rospy.ROSInterruptException:
        rospy.logerr("Chương trình bị ngắt!")