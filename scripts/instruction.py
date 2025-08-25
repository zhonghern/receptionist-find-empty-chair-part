#!/usr/bin/env python3

#manually input turn1 or turn2
#turn1 base on intel_spin send /start
#turn2 base on intel_spin send /start first detect person send /continue

import time
import rospy
from std_msgs.msg import String

class RotatorTurnCLI:
    def __init__(self):
        rospy.init_node("rotator_turn_cli")

        # Params
        self.control_topic          = rospy.get_param("~control_topic", "/rotator/control")
        self.status_topic           = rospy.get_param("~status_topic",  "/rotator/status")
        self.wait_timeout           = float(rospy.get_param("~wait_timeout_sec", 120.0))
        self.hold_after_lock        = float(rospy.get_param("~hold_after_lock_sec", 0.2))
        self.detect_status          = rospy.get_param("~detect_status", "person_detected").strip().lower()
        self.send_stop_on_success   = rospy.get_param("~send_stop_on_success", True)

        # Pubs/subs
        self.ctrl_pub = rospy.Publisher(self.control_topic, String, queue_size=1)
        rospy.Subscriber(self.status_topic, String, self._on_status)

        # State
        self.last_status = None
        self.last_status_ts = 0.0

        rospy.loginfo(
            "rotator_turn_cli ready. Use 'turn1' (1 person) or 'turn2' (2 persons). "
            "Waiting for status='%s'.", self.detect_status
        )

    # ----------------- ROS helpers -----------------
    def _on_status(self, msg: String):
        # Always update timestamp, even if status string repeats
        self.last_status = msg.data.strip().lower()
        self.last_status_ts = time.time()
        rospy.loginfo("Status update: %s", self.last_status)

    def _pub(self, s: str):
        self.ctrl_pub.publish(String(data=s))
        rospy.loginfo("Published to %s: %s", self.control_topic, s)

    def _wait_for_status_once(self, desired: str, since_ts: float, timeout: float) -> bool:
        """Wait for a single occurrence of 'desired' strictly after since_ts."""
        end = time.time() + timeout
        r = rospy.Rate(20)
        while not rospy.is_shutdown() and time.time() < end:
            if (self.last_status == desired) and (self.last_status_ts > since_ts):
                return True
            r.sleep()
        return False

    # ----------------- Modes -----------------
    def _do_turn1(self):
        """Exactly one detection: start -> wait for person -> (optional) stop."""
        t0 = time.time()
        self._pub("start")
        rospy.loginfo("TURN1: waiting for '%s' (timeout=%.1fs)...", self.detect_status, self.wait_timeout)

        if not self._wait_for_status_once(self.detect_status, t0, self.wait_timeout):
            rospy.logwarn("TURN1: timeout waiting for '%s'.", self.detect_status)
            return

        rospy.loginfo("TURN1: first person detected. Holding %.2fs.", self.hold_after_lock)
        rospy.sleep(self.hold_after_lock)

        if self.send_stop_on_success:
            self._pub("stop")
            rospy.loginfo("TURN1: stop sent. Done.")

    def _do_turn2(self):
        """
        Exactly two detections:
        1) start -> wait first 'person_detected'
        2) hold -> send 'continue'
        3) wait second 'person_detected' (must occur after 'continue')
        4) (optional) stop
        """
        # 1) First detection
        t0 = time.time()
        self._pub("start")
        rospy.loginfo("TURN2: waiting for FIRST '%s' (timeout=%.1fs)...", self.detect_status, self.wait_timeout)

        if not self._wait_for_status_once(self.detect_status, t0, self.wait_timeout):
            rospy.logwarn("TURN2: timeout waiting for FIRST '%s'.", self.detect_status)
            return

        rospy.loginfo("TURN2: first person detected. Holding %.2fs before continue...", self.hold_after_lock)
        rospy.sleep(self.hold_after_lock)

        # 2) Continue
        t_cont = time.time()
        self._pub("continue")

        # 3) Second detection
        rospy.loginfo("TURN2: waiting for SECOND '%s' after 'continue' (timeout=%.1fs)...",
                      self.detect_status, self.wait_timeout)
        if not self._wait_for_status_once(self.detect_status, t_cont, self.wait_timeout):
            rospy.logwarn("TURN2: timeout waiting for SECOND '%s'.", self.detect_status)
            return

        rospy.loginfo("TURN2: second person detected.")
        if self.send_stop_on_success:
            self._pub("stop")
            rospy.loginfo("TURN2: stop sent. Done.")

    # ----------------- Entry points -----------------
    def run_once(self, mode: str):
        mode = mode.strip().lower()
        if mode in ("1", "turn1", "t1"):
            self._do_turn1()
            return
        if mode in ("2", "turn2", "t2"):
            self._do_turn2()
            return
        rospy.logwarn("Unknown input '%s'. Use: turn1 | turn2 | q.", mode)

    def loop(self):
        # Support single-argument mode: rosrun pkg rotator_turn_cli.py turn2
        argv = rospy.myargv()[1:]
        if argv:
            self.run_once(argv[0])
            return

        while not rospy.is_shutdown():
            try:
                s = input("Enter command (turn1 | turn2 | q): ").strip()
            except EOFError:
                break
            if s.lower() in ("q", "quit", "exit"):
                break
            self.run_once(s)

if __name__ == "__main__":
    RotatorTurnCLI().loop()
