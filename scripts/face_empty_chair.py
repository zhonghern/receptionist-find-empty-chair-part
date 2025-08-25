#!/usr/bin/env python3

#find empty chair base on message pubish by /seated_single and /seated_pair
#after facing the chair publish "finish" at /finish

import math
import yaml
import rospy
import tf2_ros
from tf.transformations import euler_from_quaternion
from geometry_msgs.msg import Twist
from std_msgs.msg import String

# ----------------- seat utils (same behavior as your previous selector) -----------------
def norm(s: str) -> str:
    s = s.strip().lower().replace(" ", "").replace("-", "").replace("_", "")
    if s.isdigit():
        return f"seat{s}"
    if s.startswith("seat") and len(s) > 4 and s[4] == 's':  # handle "seats1"
        s = "seat" + s[5:]
    return s

def load_seat_order():
    yaml_path = rospy.get_param("~yaml_file", "/home/tey/catkin_ws/src/intersect_stop_label/chairs.yaml")
    try:
        with open(yaml_path, "r") as f:
            chairs = yaml.safe_load(f)["chairs"]
        names = [c["name"] for c in chairs if "name" in c]
        if names:
            return names
    except Exception as e:
        rospy.logwarn(f"Could not read chairs from {yaml_path}: {e}")
    names_param = rospy.get_param("~seats", [])
    if names_param:
        return names_param
    return ["seat1", "seat2", "seat3"]

def choose_available(seat_order, occupied_set, last_choice=None, policy="ordered"):
    ordered_norm = [norm(s) for s in seat_order]
    if policy == "round_robin" and last_choice is not None:
        try:
            start_idx = ordered_norm.index(norm(last_choice)) + 1
        except ValueError:
            start_idx = 0
        ordered_norm = ordered_norm[start_idx:] + ordered_norm[:start_idx]
    for s in ordered_norm:
        if s not in occupied_set:
            for orig in seat_order:
                if norm(orig) == s:
                    return orig
    return None

# ----------------- chair geometry helpers -----------------
def chair_focus_point(chair):
    """Representative point to face: midpoint of first segment if present, else centroid."""
    pts = chair.get("points", [])
    if len(pts) >= 2:
        x = 0.5 * (pts[0]["x"] + pts[1]["x"])
        y = 0.5 * (pts[0]["y"] + pts[1]["y"])
        return (x, y)
    if len(pts) == 1:
        return (pts[0]["x"], pts[0]["y"])
    # centroid fallback
    if pts:
        sx = sum(p["x"] for p in pts); sy = sum(p["y"] for p in pts)
        return (sx/len(pts), sy/len(pts))
    return (0.0, 0.0)

def yaw_from_quat(q):
    roll, pitch, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
    return yaw

def ang_wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi

# ----------------- main node -----------------
class FaceEmptyChair:
    def __init__(self):
        rospy.init_node("face_empty_chair")

        # ---- params ----
        self.yaml_path     = rospy.get_param("~yaml_file", "/home/tey/catkin_ws/src/realsense/robocup.yaml")
        self.world_frame   = rospy.get_param("~world_frame", "map")
        self.robot_frame   = rospy.get_param("~robot_frame", "base_link")
        self.cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/mobile_base/commands/velocity")
        self.policy        = rospy.get_param("~policy", "ordered")        # ordered | round_robin
        self.deadband_deg  = float(rospy.get_param("~deadband_deg", 4.0))
        self.align_kp      = float(rospy.get_param("~align_kp", 1.2))
        self.align_w_max   = float(rospy.get_param("~align_w_max", 0.6))
        self.stable_frames = int(rospy.get_param("~stable_frames", 8))
        self.send_stop_before_face = rospy.get_param("~send_stop_before_face", True)

        # ---- load chairs & build lookup ----
        with open(self.yaml_path, "r") as f:
            data = yaml.safe_load(f)
        self.chairs = data["chairs"]
        self.seat_order = load_seat_order()
        self.seat_to_point = {}
        for c in self.chairs:
            nm = c.get("name", "").strip()
            if nm:
                self.seat_to_point[norm(nm)] = chair_focus_point(c)

        # ---- pubs/subs ----
        self.vel_pub = rospy.Publisher(self.cmd_vel_topic, Twist, queue_size=1)
        self.target_pub = rospy.Publisher("/target_seat", String, queue_size=1, latch=True)
        self.rotator_ctrl_pub = rospy.Publisher("/rotator/control", String, queue_size=1)
        self.finish_pub = rospy.Publisher("/finish", String, queue_size=1, latch=True)   #publish finish to /finish

        rospy.Subscriber("/seated_single", String, self._on_seated_single)
        rospy.Subscriber("/seated_pair",   String, self._on_seated_pair)

        # ---- TF ----
        self.tf_buf = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf)

        # ---- state ----
        self.occupied = set()           # normalized names
        self.last_choice = None
        self.target_seat = None         # pretty/original name
        self.align_stable = 0
        # NEW: gate to avoid spamming "finish"
        self.finish_sent = False

        rospy.loginfo("face_empty_chair ready. Waiting for /seated_* messages…")

    # ----------------- seat updates -----------------
    def _on_seated_single(self, msg: String):
        # expects "<seat> seated"
        raw = msg.data.strip().lower()
        seat = raw.replace("seated", "").strip().strip(",")
        if not seat:
            return
        n = norm(seat)
        self._mark_occupied([n])

    def _on_seated_pair(self, msg: String):
        # expects "seat1,seat2 seated"
        raw = msg.data.strip().lower()
        raw = raw.replace("seated", "").strip()
        parts = [norm(x) for x in raw.split(",") if x.strip()]
        if parts:
            self._mark_occupied(parts)

    def _mark_occupied(self, seats_norm_list):
        changed = False
        for s in seats_norm_list:
            if s not in self.occupied:
                self.occupied.add(s)
                changed = True
        if changed:
            rospy.loginfo(f"Occupied -> {sorted(self.occupied)}")
            self._select_target_and_face()

    # ----------------- selection + face control -----------------
    def _select_target_and_face(self):
        # pick first empty seat per policy
        choice = choose_available(self.seat_order, self.occupied, self.last_choice, policy=self.policy)
        if choice is None:
            rospy.logwarn("All seats are occupied (or none listed). No target to face.")
            self.target_seat = None
            return

        if choice != self.target_seat:
            self.target_seat = choice
            self.last_choice = choice
            self.target_pub.publish(String(data=choice))
            rospy.loginfo(f"Selected empty chair: {choice}")
            if self.send_stop_before_face:
                # avoid fighting the rotator node
                self.rotator_ctrl_pub.publish(String(data="stop"))
            self.align_stable = 0  # reset alignment streak
            self.finish_sent = False

    def _lookup_pose_xy_yaw(self):
        tf_msg = self.tf_buf.lookup_transform(self.world_frame, self.robot_frame, rospy.Time(0), rospy.Duration(0.25))
        x = tf_msg.transform.translation.x
        y = tf_msg.transform.translation.y
        yaw = yaw_from_quat(tf_msg.transform.rotation)
        return x, y, yaw

    def _face_step(self):
        """One control step to face current target."""
        if not self.target_seat:
            # No target ⇒ stop turning
            self._send_w(0.0)
            return

        tnorm = norm(self.target_seat)
        if tnorm not in self.seat_to_point:
            rospy.logwarn_throttle(2.0, f"Unknown seat geometry for {self.target_seat}")
            self._send_w(0.0)
            return

        tx, ty = self.seat_to_point[tnorm]
        try:
            rx, ry, ryaw = self._lookup_pose_xy_yaw()
        except Exception as e:
            rospy.logwarn_throttle(2.0, f"TF {self.world_frame}->{self.robot_frame} failed: {e}")
            self._send_w(0.0)
            return

        # desired yaw = angle from robot to target point
        des = math.atan2(ty - ry, tx - rx)
        err = ang_wrap(des - ryaw)

        # P-control on angular speed
        w = max(-self.align_w_max, min(self.align_w_max, self.align_kp * err))
        self._send_w(w)

        # stabilization check
        if abs(err) <= math.radians(self.deadband_deg):
            self.align_stable += 1
        else:
            self.align_stable = 0

        if self.align_stable >= self.stable_frames:
            # Aligned — hold still
            self._send_w(0.0)
            rospy.loginfo_throttle(2.0, f"Facing {self.target_seat} ✓")
            # NEW: publish "finish" once for GTTS trigger
            if not self.finish_sent:
                self.finish_pub.publish(String(data="finish"))
                self.finish_sent = True

    def _send_w(self, w):
        tw = Twist()
        tw.angular.z = float(w)
        self.vel_pub.publish(tw)

    # ----------------- main loop -----------------
    def spin(self):
        rate = rospy.Rate(15)
        while not rospy.is_shutdown():
            self._face_step()
            rate.sleep()

# ----------------- entry -----------------
if __name__ == "__main__":
    try:
        FaceEmptyChair().spin()
    except rospy.ROSInterruptException:
        pass

