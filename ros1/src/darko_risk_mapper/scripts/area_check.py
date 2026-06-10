#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from std_msgs.msg import Bool, String
from gazebo_msgs.msg import ModelStates

import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped


class AreaInfo:
    def __init__(self, label, cx, cy, w, h):
        self.label = label
        self.cx = float(cx)
        self.cy = float(cy)
        self.w  = float(w)
        self.h  = float(h)
        

        


def parse_area_info(msg_str):
    """
    Atteso formato tipo:
      "Risk Area: Center=(3.50, 4.50), Width=3.00, Height=3.00"
    """
    parts = msg_str.split(':', 1)
    if len(parts) != 2:
        return None
    label = parts[0].strip()
    rest = parts[1].strip()

    try:
        c_start = rest.index('Center=(') + len('Center=(')
        c_end = rest.index(')', c_start)
        center_str = rest[c_start:c_end]
        cx_str, cy_str = [s.strip() for s in center_str.split(',')]

        w_key = 'Width='
        h_key = 'Height='
        w_start = rest.index(w_key, c_end) + len(w_key)
        comma_after_w = rest.find(',', w_start)
        if comma_after_w == -1:
            comma_after_w = rest.find(' ', w_start)
        w_str = rest[w_start:comma_after_w].strip()

        h_start = rest.index(h_key, w_start) + len(h_key)
        h_str = rest[h_start:].replace(',', '').strip()

        return AreaInfo(label, cx_str, cy_str, w_str, h_str)
    except Exception:
        return None


def point_in_convex_polygon(px, py, poly):
    def cross(ax, ay, bx, by):
        return ax * by - ay * bx

    n = len(poly)
    if n < 3:
        return False

    sign = 0
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        ex, ey = (x2 - x1), (y2 - y1)
        vx, vy = (px - x1), (py - y1)
        c = cross(ex, ey, vx, vy)

        if abs(c) < 1e-12:
            continue
        s = 1 if c > 0 else -1
        if sign == 0:
            sign = s
        elif s != sign:
            return False
    return True


def transform_xy(tf_buffer, x, y, src_frame, dst_frame, timeout=0.2):
    p = PointStamped()
    p.header.stamp = rospy.Time(0)
    p.header.frame_id = src_frame
    p.point.x = x
    p.point.y = y
    p.point.z = 0.0

    tfm = tf_buffer.lookup_transform(dst_frame, src_frame, rospy.Time(0), rospy.Duration(timeout))
    p_out = tf2_geometry_msgs.do_transform_point(p, tfm)
    return p_out.point.x, p_out.point.y


class AreaViolationNode:
    def __init__(self):
        # Params (identici ai tuoi)
        self.robot_name = rospy.get_param("~robot_name", "darko")
        self.map_frame  = rospy.get_param("~map_frame", "darko/map")
        self.world_frame = rospy.get_param("~world_frame", "world")

        self.model_states_topic = rospy.get_param("~model_states_topic", "/gazebo/model_states")
        self.area_info_topic    = rospy.get_param("~area_info_topic", "/darko/area_info")
        self.flag_topic         = rospy.get_param("~flag_topic", "/darko/area_flag")

        self.expected_areas = rospy.get_param("~expected_areas", 2)
        self.area_listen_timeout = rospy.get_param("~area_listen_timeout", 2.0)
        self.latch_on_violation = rospy.get_param("~latch_on_violation", False)

        # TF (solo world → map)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.time_info_topic = rospy.get_param("~time_info_topic", "/darko/area_time_info")
        self.pub_time_info = rospy.Publisher(self.time_info_topic, String, queue_size=1)
        # Data
        self.areas = []
        self.area_polys = []
        self.areas_frozen = False
        self.polys_ready = False
        self.last_area_msg_time = None

        # Pub/Sub (identici)
        self.pub_flag = rospy.Publisher(self.flag_topic, Bool, queue_size=1)
        self.sub_area = rospy.Subscriber(self.area_info_topic, String, self.cb_area_info, queue_size=50)
        self.sub_models = rospy.Subscriber(self.model_states_topic, ModelStates, self.cb_model_states, queue_size=1)

        self.last_flag = None
        self.latched_true = False

        # NEW: stato tempo
        self.inside = False
        self.enter_time = None  # rospy.Time
        self.total_inside = 0.0  # seconds

        self.timer = rospy.Timer(rospy.Duration(0.1), self.cb_timer)

        rospy.loginfo("area_violation_node: GT checker (map==world). robot='%s'", self.robot_name)

    def cb_area_info(self, msg):
        area = parse_area_info(msg.data)
        if area is None:
            rospy.logwarn_throttle(2.0, "area_violation_node: parse failed: '%s'", msg.data)
            return

        self.areas.append(area)
        self.last_area_msg_time = rospy.Time.now()

        if self.expected_areas > 0 and len(self.areas) >= self.expected_areas:
            self.freeze_areas()

    def freeze_areas(self):
        if self.areas_frozen:
            return
        self.areas_frozen = True
        try:
            self.sub_area.unregister()
        except Exception:
            pass

    def build_polys_once(self):
        polys = []
        for area in self.areas:
            hx = area.w / 2.0
            hy = area.h / 2.0
            poly = [
                (area.cx - hx, area.cy - hy),
                (area.cx + hx, area.cy - hy),
                (area.cx + hx, area.cy + hy),
                (area.cx - hx, area.cy + hy),
            ]
            polys.append({"label": area.label, "poly": poly})

        self.area_polys = polys
        self.polys_ready = True

    def cb_timer(self, _evt):
        if not self.areas_frozen and self.last_area_msg_time is not None:
            if (rospy.Time.now() - self.last_area_msg_time).to_sec() > self.area_listen_timeout:
                self.freeze_areas()

        if self.areas_frozen and not self.polys_ready and self.areas:
            self.build_polys_once()

    def cb_model_states(self, msg):
        if self.latch_on_violation and self.latched_true:
            self.publish_flag(True)
            return

        if not self.polys_ready:
            now = rospy.Time.now()
            self.publish_flag(False)
            self.update_time_state(False, now)
            return

        try:
            idx = msg.name.index(self.robot_name)
        except ValueError:
            now = rospy.Time.now()
            self.publish_flag(False)
            self.update_time_state(False, now)
            return

        # GT in world
        rx_w = msg.pose[idx].position.x
        ry_w = msg.pose[idx].position.y

        # world → map (identità nel tuo setup)
        try:
            rx, ry = transform_xy(self.tf_buffer, rx_w, ry_w,
                                  self.world_frame, self.map_frame)
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            now = rospy.Time.now()
            self.publish_flag(False)
            self.update_time_state(False, now)
            return
            

        violated = any(point_in_convex_polygon(rx, ry, item["poly"])
                       for item in self.area_polys)

        if self.latch_on_violation and violated:
            self.latched_true = True
        
        self.update_time_state(violated, rospy.Time.now())

        self.publish_flag(violated)

    def publish_flag(self, value):
        if self.last_flag is None or self.last_flag != value:
            self.pub_flag.publish(Bool(data=value))
            self.last_flag = value

    def update_time_state(self, inside_now, now):
        """
        Aggiorna stato ingresso/uscita e accumula total_inside.
        Pubblica SOLO quando esce (inside -> outside).
        """
        # fuori -> dentro
        if (not self.inside) and inside_now:
            self.inside = True
            self.enter_time = now
            return

        # dentro -> fuori  ==> QUI PUBBLICHIAMO
        if self.inside and (not inside_now):
            self.inside = False
            if self.enter_time is not None:
                streak = (now - self.enter_time).to_sec()
                self.total_inside += streak
            else:
                streak = 0.0

            self.enter_time = None
            self.publish_exit_message(streak)

    def publish_exit_message(self, last_streak):
        """
        Messaggio emesso solo quando il robot esce da una risk area.
        """
        msg = String()
        msg.data = f"exit_risk_area last_streak={last_streak:.3f}s total_inside={self.total_inside:.3f}s"
        self.pub_time_info.publish(msg)


def main():
    rospy.init_node("area_violation_node")
    AreaViolationNode()
    rospy.spin()


if __name__ == "__main__":
    main()
