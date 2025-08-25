#!/usr/bin/env python3

#this code is use to add labeling and marker in rviz

import rospy, yaml
from geometry_msgs.msg import PointStamped

data = {"chairs": []}
yaml_path = "/home/tey/catkin_ws/src/realsense/robocup.yaml"
temp_points = []
current_name = None

def save_yaml():
    with open(yaml_path, 'w') as f:
        yaml.safe_dump(data, f)
    rospy.loginfo(f"Saved to {yaml_path}")

def callback(msg):
    global temp_points, current_name
    rospy.loginfo(f"Clicked point: {msg.point.x}, {msg.point.y}")
    temp_points.append({"x": msg.point.x, "y": msg.point.y, "z": 0.0})
    # Once two points clicked, ask for chair name
    if len(temp_points) == 2:
        name = input("Enter label name (e.g., Chair 1): ")
        data["chairs"].append({"name": name, "points": temp_points.copy()})
        temp_points.clear()
        save_yaml()

if __name__ == "__main__":
    rospy.init_node("click_to_yaml")
    rospy.Subscriber("/clicked_point", PointStamped, callback)
    rospy.loginfo("Click 2 points for each chair, then type name in terminal.")
    rospy.spin()
