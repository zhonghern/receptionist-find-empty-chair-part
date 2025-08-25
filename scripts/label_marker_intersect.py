#!/usr/bin/env python3

# Draw chairs + arrow in rviz, check intersections, and publish seats when person detected
#if turn 1 publish the seated chair to /seated_single (only one seat will be publish)
#if turn 2 publish the seated chair to /seated_pair (multiple seat can be publish)



import rospy
import yaml
import math
import random
import time
from collections import deque

import tf2_ros
from tf.transformations import euler_from_quaternion

from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, Pose, TransformStamped, PointStamped
from std_msgs.msg import Bool, String

# -------------------- Geometry helpers --------------------

def yaw_from_quat(q):
    roll, pitch, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
    return yaw

def ray_end(pose_xy_yaw, length):
    x, y, yaw = pose_xy_yaw
    return (x + length * math.cos(yaw),
            y + length * math.sin(yaw))

def seg_intersection(p, r, q, s):
    """Return (t, u) where p + t r = q + u s if intersect; else (None, None).
       t in [0, +inf) for ray; u in [0,1] for segment. 2D vectors."""
    (px, py), (rx, ry) = p, r
    (qx, qy), (sx, sy) = q, s

    rxs = rx * sy - ry * sx
    if abs(rxs) < 1e-9:
        return (None, None)  # Parallel or collinear; ignore
    qmpx, qmpy = (qx - px), (qy - py)
    t = (qmpx * sy - qmpy * sx) / rxs
    u = (qmpx * ry - qmpy * rx) / rxs
    if t >= 0.0 and 0.0 <= u <= 1.0:
        return (t, u)
    return (None, None)

# -------------------- Marker builders --------------------

def create_line_marker(chair, idx, color):
    m = Marker()
    m.header.frame_id = "map"
    m.header.stamp = rospy.Time.now()
    m.ns = "chair_lines"
    m.id = idx
    m.type = Marker.LINE_STRIP
    m.action = Marker.ADD
    m.scale.x = 0.05
    m.color.r, m.color.g, m.color.b = color
    m.color.a = 1.0
    for p in chair["points"]:
        m.points.append(Point(x=p["x"], y=p["y"], z=p.get("z", 0.0)))
    # close strip visually if polygon-like
    if len(chair["points"]) >= 2 and chair.get("closed", False):
        p0 = chair["points"][0]
        m.points.append(Point(x=p0["x"], y=p0["y"], z=p0.get("z", 0.0)))
    return m

def _centroid(pts):
    if not pts:
        return (0.0, 0.0)
    sx, sy = 0.0, 0.0
    for p in pts:
        sx += p["x"]; sy += p["y"]
    n = float(len(pts))
    return (sx / n, sy / n)

def create_text_marker(chair, idx, color):
    cx, cy = _centroid(chair["points"])
    m = Marker()
    m.header.frame_id = "map"
    m.header.stamp = rospy.Time.now()
    m.ns = "chair_text"
    m.id = 10000 + idx
    m.type = Marker.TEXT_VIEW_FACING
    m.action = Marker.ADD
    m.scale.z = 0.35
    m.color.r, m.color.g, m.color.b = color
    m.color.a = 1.0
    m.pose.position.x = cx
    m.pose.position.y = cy
    m.pose.position.z = 0.2
    m.text = chair.get("name", f"seat{idx+1}")
    return m

def create_arrow_marker(start_xy, end_xy, good=False):
    (sx, sy), (ex, ey) = start_xy, end_xy
    m = Marker()
    m.header.frame_id = "map"
    m.header.stamp = rospy.Time.now()
    m.ns = "robot_arrow"
    m.id = 99999
    m.type = Marker.ARROW
    m.action = Marker.ADD
    m.scale.x = 0.05  # shaft diameter
    m.scale.y = 0.10  # head diameter
    m.scale.z = 0.10  # head length
    # Yellow when intersecting, reddish otherwise
    if good:
        m.color.r, m.color.g, m.color.b = (1.0, 1.0, 0.0)
    else:
        m.color.r, m.color.g, m.color.b = (1.0, 0.2, 0.2)
    m.color.a = 1.0
    m.points = [Point(x=sx, y=sy, z=0.1), Point(x=ex, y=ey, z=0.1)]
    return m

# -------------------- Intersection core --------------------

def find_first_intersection(pose_xy_yaw, chairs, ray_length):
    """Return (hit:bool, seat_name:str|None, hit_point:(x,y)|None)."""
    ox, oy, yaw = pose_xy_yaw
    endx, endy = ray_end(pose_xy_yaw, ray_length)
    r = (endx - ox, endy - oy)

    best_t = None
    best_name = None
    best_pt = None

    for chair in chairs:
        pts = chair["points"]
        name = chair.get("name", None)
        # iterate consecutive pairs
        for i in range(len(pts) - 1):
            p0 = (pts[i]["x"], pts[i]["y"])
            p1 = (pts[i+1]["x"], pts[i+1]["y"])
            s = (p1[0] - p0[0], p1[1] - p0[1])

            t, u = seg_intersection((ox, oy), r, p0, s)
            if t is None:
                continue
            if best_t is None or t < best_t:
                best_t = t
                best_name = name
                best_pt = (ox + r[0] * t, oy + r[1] * t)

        # optional closing edge if polygon marked closed
        if chair.get("closed", False) and len(pts) >= 3:
            p0 = (pts[-1]["x"], pts[-1]["y"])
            p1 = (pts[0]["x"],  pts[0]["y"])
            s = (p1[0] - p0[0], p1[1] - p0[1])
            t, u = seg_intersection((ox, oy), r, p0, s)
            if t is not None and (best_t is None or t < best_t):
                best_t = t
                best_name = chair.get("name", None)
                best_pt = (ox + r[0] * t, oy + r[1] * t)

    return (best_t is not None, best_name, best_pt, (ox, oy), (endx, endy))

# -------------------- Node --------------------

class LabelAndIntersect:
    def __init__(self):
        rospy.init_node("label_and_intersect", anonymous=True)

        # Params
        self.yaml_path   = rospy.get_param("~yaml_file", "/home/tey/catkin_ws/src/realsense/robocup.yaml")
        self.world_frame = rospy.get_param("~world_frame", "map")
        self.robot_frame = rospy.get_param("~robot_frame", "base_link")
        self.ray_length  = float(rospy.get_param("~ray_length", 1.5))

        # Load chairs
        with open(self.yaml_path, "r") as f:
            self.chairs = yaml.safe_load(f)["chairs"]

        # TF
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # Pubs
        self.pub_marker = rospy.Publisher("visualization_marker", Marker, queue_size=50)
        self.pub_hit    = rospy.Publisher("/intersection/hit",   Bool,   queue_size=1, latch=True)
        self.pub_name   = rospy.Publisher("/intersection/name",  String, queue_size=1, latch=True)
        self.pub_point  = rospy.Publisher("/intersection/point", PointStamped, queue_size=1, latch=True)

        self.pub_seated_single = rospy.Publisher("/seated_single", String, queue_size=10)
        self.pub_seated_pair   = rospy.Publisher("/seated_pair",   String, queue_size=10)

        # Subs (listen to your other two nodes)
        rospy.Subscriber("/rotator/status",  String, self._on_status)
        rospy.Subscriber("/rotator/control", String, self._on_control)

        # Session state (driven by rotator_turn_cli usage)
        self.session_active = False
        self.seen_continue = False
        self.seats_this_session = []
        self.last_status = None
        self.last_status_ts = 0.0

        rospy.loginfo("label_and_intersect ready. Waiting for /rotator/control + /rotator/status…")

    # -------- callbacks from other nodes --------

    def _on_control(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == "start":
            self.session_active = True
            self.seen_continue = False
            self.seats_this_session = []
            rospy.loginfo("[SESSION] start")
        elif cmd == "continue":
            self.seen_continue = True
            rospy.loginfo("[SESSION] continue -> expecting second person")
        elif cmd == "stop":
            rospy.loginfo("[SESSION] stop")
            self.session_active = False
            self.seen_continue = False
            self.seats_this_session = []

    def _on_status(self, msg: String):
        s = msg.data.strip().lower()
        now = time.time()
        # Debounce: react only on transitions to 'person_detected'
        if s == "person_detected" and self.last_status != "person_detected":
            if self.session_active:
                seat = self._seat_now()
                if seat is not None:
                    # Publish single-seat event
                    self.pub_seated_single.publish(String(data=f"{seat} seated"))
                    rospy.loginfo(f"[SEATED_SINGLE] {seat} seated")
                    # Track for pair assembly
                    self.seats_this_session.append(seat)
                    # If this is the second detection after continue, publish pair
                    if self.seen_continue and len(self.seats_this_session) >= 2:
                        first, second = self.seats_this_session[0], self.seats_this_session[1]
                        self.pub_seated_pair.publish(String(data=f"{first},{second} seated"))
                        rospy.loginfo(f"[SEATED_PAIR] {first},{second} seated")
                else:
                    rospy.logwarn("[EVENT] person_detected but no intersection => seat unknown")
        self.last_status = s
        self.last_status_ts = now

    # -------- pose + intersection at event time --------

    def _lookup_pose_xy_yaw(self):
        tf_msg = self.tf_buffer.lookup_transform(
            self.world_frame, self.robot_frame, rospy.Time(0), rospy.Duration(0.25)
        )
        x = tf_msg.transform.translation.x
        y = tf_msg.transform.translation.y
        yaw = yaw_from_quat(tf_msg.transform.rotation)
        return (x, y, yaw)

    def _seat_now(self):
        try:
            pose_xy_yaw = self._lookup_pose_xy_yaw()
            hit, seat_name, pt, start_xy, end_xy = find_first_intersection(pose_xy_yaw, self.chairs, self.ray_length)
            # Always refresh markers on event
            self._publish_once(pose_xy_yaw, hit, seat_name, pt, start_xy, end_xy)
            return seat_name if hit and seat_name else None
        except Exception as e:
            rospy.logwarn(f"[seat_now] TF/compute failed: {e}")
            return None

    # -------- continuous publishing loop --------

    def spin(self):
        rate = rospy.Rate(15)
        while not rospy.is_shutdown():
            # publish chair markers
            for idx, chair in enumerate(self.chairs):
                random.seed(idx)
                color = (random.random(), random.random(), random.random())
                self.pub_marker.publish(create_line_marker(chair, idx, color))
                self.pub_marker.publish(create_text_marker(chair, idx, color))

            # current pose + intersection for live viz
            try:
                pose_xy_yaw = self._lookup_pose_xy_yaw()
                hit, seat_name, pt, start_xy, end_xy = find_first_intersection(pose_xy_yaw, self.chairs, self.ray_length)
                self._publish_once(pose_xy_yaw, hit, seat_name, pt, start_xy, end_xy)
            except Exception as e:
                rospy.logwarn_throttle(2.0, f"TF {self.world_frame}->{self.robot_frame} failed: {e}")

            rate.sleep()

    def _publish_once(self, pose_xy_yaw, hit, seat_name, pt, start_xy, end_xy):
        # Arrow (yellow if intersecting, red if not)
        self.pub_marker.publish(create_arrow_marker(start_xy, end_xy, good=hit))

        # Intersection state topics
        self.pub_hit.publish(Bool(hit))
        self.pub_name.publish(String(seat_name or ""))
        if hit and pt is not None:
            ps = PointStamped()
            ps.header.stamp = rospy.Time.now()
            ps.header.frame_id = self.world_frame
            ps.point.x, ps.point.y, ps.point.z = pt[0], pt[1], 0.0
            self.pub_point.publish(ps)

# -------------------- main --------------------

if __name__ == "__main__":
    node = LabelAndIntersect()
    node.spin()
