#!/usr/bin/env python
# -*- coding: utf-8 -*-
# ROS1 node
#
# - Sub: /darko/bumper_states (gazebo_msgs/ContactsState)
# - Sub: /gazebo/model_states (gazebo_msgs/ModelStates)
# - Pub: /darko/collision_flag (std_msgs/Bool)
# - Pub: /darko/relative_impact_speed_total (std_msgs/Float32)
#
# Robot (model "darko"): v, omega presi dal twist di /gazebo/model_states
# Ostacoli moving_*: v, omega stimati da differenza finita delle pose (perche' spesso twist ~= 0)
# Statici: v=0, omega=0
# Velocita' al contatto: v(p)=v + omega x (p_contact - p_ref)
# Velocita' relativa totale: || v_robot(p) - v_obs(p) ||

import rospy
import math

from gazebo_msgs.msg import ContactsState, ModelStates
from std_msgs.msg import Bool, Float32

import tf.transformations as tft


# ----------------- piccole utility vettoriali -----------------
def v3_add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]

def v3_sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]

def v3_mul(a, s):
    return [a[0] * s, a[1] * s, a[2] * s]

def v3_cross(a, b):
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]

def v3_norm(a):
    return math.sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2])

def quat_from_msg(qmsg):
    # tf usa [x,y,z,w]
    return [qmsg.x, qmsg.y, qmsg.z, qmsg.w]

def v3_dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


def quat_normalize(q):
    n = math.sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3])
    if n <= 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [q[0]/n, q[1]/n, q[2]/n, q[3]/n]

def omega_from_quat_diff(q_prev, q_now, dt):
    """
    Stima omega (world frame) dal delta quaternion tra due pose:
      q_delta = q_now * inv(q_prev)
      axis-angle(q_delta) -> omega = axis * angle/dt
    """
    if dt <= 1e-9:
        return [0.0, 0.0, 0.0]

    q_prev = quat_normalize(q_prev)
    q_now  = quat_normalize(q_now)

    q_delta = tft.quaternion_multiply(q_now, tft.quaternion_inverse(q_prev))
    q_delta = quat_normalize(q_delta)

    # continuita': scegli rappresentazione con w >= 0
    if q_delta[3] < 0.0:
        q_delta = [-q_delta[0], -q_delta[1], -q_delta[2], -q_delta[3]]

    w = max(-1.0, min(1.0, q_delta[3]))
    angle = 2.0 * math.acos(w)

    s = math.sqrt(max(0.0, 1.0 - w*w))
    if s < 1e-9 or angle < 1e-9:
        return [0.0, 0.0, 0.0]

    axis = [q_delta[0]/s, q_delta[1]/s, q_delta[2]/s]
    return v3_mul(axis, angle / dt)


# ----------------- nodo -----------------
class CollisionRelativeSpeedNode(object):
    def __init__(self):
        rospy.init_node('collision_relative_speed_node')

        self.robot_model = rospy.get_param("~robot_model_name", "darko")
        self.contact_topic = rospy.get_param("~contact_topic", "/darko/bumper_states")

        # Whitelist: solo questi li trattiamo come "moving"
        self.moving_models = set(rospy.get_param("~moving_models", [
            "moving_cyl_1", "moving_cyl_2", "moving_cyl_3", "moving_cyl_5", "moving_cyl_6"
        ]))

        # Pub
        self.pub_flag = rospy.Publisher("/darko/collision_flag", Bool, queue_size=10)
        self.pub_speed = rospy.Publisher("/darko/relative_impact_speed_total", Float32, queue_size=10)

        # Cache
        self._model_index = {}     # name -> idx
        self._pose_hist = {}       # model -> {"t","pos","quat","prev":{...}}

        self._robot_pose = None    # (pos[3], quat[4])
        self._robot_twist = None   # (v[3], w[3])
        self._have_robot = False

        self._in_collision = False
        self._published_this_collision = False

        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_states_cb, queue_size=20)
        rospy.Subscriber(self.contact_topic, ContactsState, self.contact_cb, queue_size=50)

        rospy.loginfo("Nodo avviato. Robot='%s' moving=%s", self.robot_model, sorted(list(self.moving_models)))

    def model_states_cb(self, msg):
        # Nota: ModelStates non ha header; se use_sim_time=true, rospy.Time.now() segue /clock
        t = rospy.Time.now().to_sec()

        # Indice nomi
        if (not self._model_index) or (len(self._model_index) != len(msg.name)):
            self._model_index = {n: i for i, n in enumerate(msg.name)}

        # Robot: pose + twist (ground truth)
        if self.robot_model in self._model_index:
            i = self._model_index[self.robot_model]
            p = msg.pose[i].position
            q = msg.pose[i].orientation
            self._robot_pose = ([p.x, p.y, p.z], quat_from_msg(q))

            tv = msg.twist[i].linear
            tw = msg.twist[i].angular
            self._robot_twist = ([tv.x, tv.y, tv.z], [tw.x, tw.y, tw.z])
            self._have_robot = True

        # History pose: SOLO moving (serve per finite diff)
        for name in self.moving_models:
            if name not in self._model_index:
                continue
            i = self._model_index[name]
            p = msg.pose[i].position
            q = msg.pose[i].orientation
            pos = [p.x, p.y, p.z]
            quat = quat_from_msg(q)

            prev = self._pose_hist.get(name, None)
            self._pose_hist[name] = {"t": t, "pos": pos, "quat": quat, "prev": prev}

    def _estimate_moving_v_w(self, model_name):
        """
        Stima (v, w, pos_now) per un modello moving dalla history pose.
        """
        h = self._pose_hist.get(model_name, None)
        if h is None or h.get("prev", None) is None:
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], (h["pos"] if h else [0.0, 0.0, 0.0])

        prev = h["prev"]
        dt = h["t"] - prev["t"]
        if dt <= 1e-9:
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], h["pos"]

        v = v3_mul(v3_sub(h["pos"], prev["pos"]), 1.0 / dt)
        w = omega_from_quat_diff(prev["quat"], h["quat"], dt)
        return v, w, h["pos"]

    def _model_name_from_collision(self, collision_name):
        # Nel tuo formato va bene prendere il primo token
        # Esempio: "darko::darko/base_footprint::...."
        if not collision_name:
            return ""
        return collision_name.split("::", 1)[0]

    def contact_cb(self, msg):
        is_collision = (len(msg.states) > 0)

        # pubblichi SEMPRE il flag (ok)
        self.pub_flag.publish(Bool(data=is_collision))

        # Falling edge: fine contatto -> reset latch
        if (not is_collision):
            self._in_collision = False
            self._published_this_collision = False
            return

        # Se siamo qui, is_collision=True

        # Se eravamo già in collisione, non ripubblicare
        if self._in_collision:
            return

        # Rising edge: prima volta che vediamo collisione
        self._in_collision = True

        # Se non hai stato robot pronto, non puoi calcolare; ma considera già consumata la collisione
        if (not self._have_robot) or (self._robot_pose is None) or (self._robot_twist is None):
            return

        # In casi strani potresti avere states vuota anche con is_collision True, ma qui è già >0
        st = msg.states[0]

        m1 = self._model_name_from_collision(st.collision1_name)
        m2 = self._model_name_from_collision(st.collision2_name)

        if m1 == self.robot_model and m2:
            obstacle = m2
        elif m2 == self.robot_model and m1:
            obstacle = m1
        else:
            return

        if len(st.contact_positions) == 0:
            return

        # contact point con depth massima
        if len(st.depths) == len(st.contact_positions) and len(st.depths) > 0:
            k = max(range(len(st.depths)), key=lambda i: st.depths[i])
        else:
            k = 0

        cp = st.contact_positions[k]
        p_contact = [cp.x, cp.y, cp.z]

        # Robot state
        (p_r, _q_r) = self._robot_pose
        (v_r, w_r) = self._robot_twist

        # Ostacolo state
        if obstacle in self.moving_models:
            v_o, w_o, p_o = self._estimate_moving_v_w(obstacle)
        else:
            v_o = [0.0, 0.0, 0.0]
            w_o = [0.0, 0.0, 0.0]
            p_o = p_contact

        # v(p)=v + omega x (p - p_ref)
        r_r = v3_sub(p_contact, p_r)
        r_o = v3_sub(p_contact, p_o)

        v_r_at = v3_add(v_r, v3_cross(w_r, r_r))
        v_o_at = v3_add(v_o, v3_cross(w_o, r_o))

        v_rel = v3_sub(v_r_at, v_o_at)
        # Normale del contatto (stessa k usata per la depth massima)
        if len(st.contact_normals) == len(st.contact_positions) and len(st.contact_normals) > 0:
            cn = st.contact_normals[k]
            n = [cn.x, cn.y, cn.z]
        else:
            # fallback: se non c'è normale, torna al modulo totale o 0
            n = [0.0, 0.0, 0.0]

        # Normalizza n (a volte è già unitaria, ma meglio non fidarsi)
        n_norm = math.sqrt(n[0]*n[0] + n[1]*n[1] + n[2]*n[2])
        if n_norm > 1e-9:
            n = [n[0]/n_norm, n[1]/n_norm, n[2]/n_norm]
        else:
            # se non valida, fallback al modulo totale
            speed_total = v3_norm(v_rel)
            self.pub_speed.publish(Float32(data=speed_total))
            return

        vn = v3_dot(v_rel, n)

        # "closing speed": positivo solo se i corpi si stanno avvicinando lungo n
        speed_closing = abs(vn)


        rospy.logwarn(f"Collisione con '{obstacle}': v_closing={speed_closing:.3f} m/s (vn={vn:.3f})")

        self.pub_speed.publish(Float32(data=speed_closing))


if __name__ == "__main__":
    CollisionRelativeSpeedNode()
    rospy.spin()
