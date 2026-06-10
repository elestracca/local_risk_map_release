#!/usr/bin/env python
# coding=utf-8
import rospy
import numpy as np
import time
import math
# from collections import deque
# import sys
from nav_msgs.msg import Path, OccupancyGrid, Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Pose, PoseStamped, Point, Quaternion
# from darko_risk_planner.srv import risk_replanning, risk_replanningResponse
# from active_sensing_planner.msg import RiskPlannerFlag
from visualization_msgs.msg import Marker, MarkerArray


#from darko_risk_planner.srv import active_sensing, active_sensingResponse
from tf.transformations import quaternion_from_euler
import tf2_ros
import tf2_geometry_msgs.tf2_geometry_msgs as tf2_geom
from scipy.interpolate import RegularGridInterpolator
from std_msgs.msg import Float32, Bool
import heapq
import itertools

counter = itertools.count()


# res = rospy.get_param('~local_map_res', 0.1)
# ext_map=rospy.get_param('~local_map_dim',4)
# odom_topic=rospy.get_param('~vel_topic','/robot/robotnik_base_control/odom')
# header_frame=rospy.get_param('~header_frame',"robot_map")
# coll_map_topic=rospy.get_param('coll_map_topic','/robot/collision_risk_map')
# loc_map_topic=rospy.get_param('~loc_map_topic','/robot/localization_risk_map')
# pos_topic=rospy.get_param('~pos_topic','/robot/mcl_pose_estimate')

res = rospy.get_param('~local_map_res', 0.05)
ext_map = rospy.get_param('~local_map_dim', 3.5)
odom_topic = rospy.get_param('~vel_topic', '/darko/robotnik_base_control/odom')
header_frame = rospy.get_param('~header_frame', "darko/map")
coll_map_topic = rospy.get_param('coll_map_topic', 'darko/local_weighted_map')
# coll_map_topic = rospy.get_param('coll_map_topic', 'local_costmap/costmap')
speed_map_topic = rospy.get_param('speed_map_topic', 'darko/collision_risk_map')

loc_map_topic = rospy.get_param(
    '~loc_map_topic', '/darko/localization_risk_map')
# loc_map_topic = rospy.get_param(
#      '~loc_map_topic', '/energy_map')
pose_topic = rospy.get_param('~pose_topic', '/darko/amcl_pose')


dim_map = int(ext_map/res*2-1)
# print("DIM MAP",dim_map)
max_search_time = 0.7
loc_grid_flag = False
occ_grid_flag = False
vel_flag = False
position_flag = False
speed_grid_flag = False




def occ_map_callback(msg):
    # if self.occupancy_grid is None:
    global occupancy_grid, map_or_x, map_or_y, occ_grid_flag
    map_data = np.array(msg.data, dtype=np.int8).reshape(
        (msg.info.height, msg.info.width))
    # print(map_data)
    occupancy_grid = np.flipud(map_data) #CHANGE
    # print('dopo_flip')
    # print(occupancy_grid)
    map_or_x = msg.info.origin.position.x
    map_or_y = msg.info.origin.position.y
    occ_grid_flag = True

def speed_map_callback(msg):
    global speed_grid, speed_grid_flag
    map_data = np.array(msg.data, dtype=np.int8).reshape(
        (msg.info.height, msg.info.width))
    speed_grid = np.flipud(map_data)
    speed_grid_flag = True


def loc_map_callback(msg):
    # if self.loc_grid is None:
    global loc_grid, loc_grid_flag
    # Convert the map to a 2D NumPy array
    map_data = np.array(msg.data, dtype=np.int8).reshape(
        (msg.info.height, msg.info.width))
    # Store the map in the member variable
    loc_grid = np.flipud(map_data) #200 25/1
    loc_grid_flag = True


def yaw_from_quaternion(x, y, z, w):
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = math.atan2(t3, t4)

    return yaw_z  # in radians


def robotPosition_cb(msg):

    global start, th_robot_q, th_robot_yaw, position_flag

    # x_robot = msg.pose.pose.position.x
    # y_robot = msg.pose.pose.position.y
    th_robot_q = msg.pose.pose.orientation
    # start=(x_robot,y_robot)
    start = msg.pose.pose.position
    th_robot_yaw = (yaw_from_quaternion(msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z,
                                    msg.pose.pose.orientation.w))
    position_flag = True
    # print(position_flag)
####


def velocity_cb(msg):
    global vel_flag, vel, th_robot_yaw

    v_x = msg.twist.twist.linear.x
    # v_y = msg.twist.twist.linear.y
    # w = msg.twist.twist.angular.z
    # if position_flag:
    #     # print(position_flag)
    #     velocity = round(np.sqrt((v_x+w*0.35*math.cos(th_robot_yaw))**2 +
    #                      (v_y+w*0.35*math.sin(th_robot_yaw))**2), 3)  # 0.35 is width robot/2
    #     v_vera = velocity
    #     vel = v_vera #### CAMBIA SU ROBOT
        #print("vel",vel)
    vel = v_x
    vel_flag = True


####


def compute_distance(x1, x2):
    return round(np.sqrt(((x1.x - x2.x)) ** 2 + ((x1.y - x2.y)) ** 2), 3)

# def sev_coll_risk(velocity):
#     if velocity < 0 or velocity > 2:
#         raise ValueError("Velocity value must be between 0 and 2.")
#     #print("velocity",velocity)
#     if 0 < velocity < 0.1:
#         return 3
#     # Linear interpolation between 0.1 and 2
#     return int(3 + ((velocity - 0.1) / 1.9) * 30)

def risk_compute_log(prob):
    prob = np.where(prob > 99, 99, prob)
    risk=np.log(1/(1-prob/100))
    return np.round(risk*4, decimals=2)

def risk_map_compute(*matrices):
    # shape=matrices[0].shape
    # max_risk_map=np.zeros(shape)
    # for position in np.ndindex(shape):
    #     # Get the maximum element from each matrix at the current position
    #     elements = [matrix[position] for matrix in matrices]
    #     max_element = max(elements)

    #     # Set the maximum element in the result matrix at the current position
    #     max_risk_map[position] = max_element
    #max_risk_map=np.maximum(np.maximum(matrices[0],matrices[1]),matrices[2]) 
    max_risk_map=np.round(np.maximum(matrices[0],matrices[1]) , decimals=2) 
    return max_risk_map


def choose_next_goal(w_p, robot_pos):
    """
    Sceglie un goal locale STABILE a una distanza fissa (Carrot Planner).
    Risolve il problema del goal che salta negli angoli della window quadrata.
    """
    if not w_p:
        # rospy.logwarn("choose_next_goal: lista waypoints vuota.")
        return None, None

    # DISTANZA TARGET FISSA (Raggio del cerchio)
    # Deve essere minore della mezza dimensione della mappa (3.5m).
    # 2.5m o 3.0m sono ideali per avere stabilità.
    LOOKAHEAD_DIST = 3.4
    
    best_idx = 0
    min_diff = float('inf')
    
    # Cerchiamo il punto del path che si avvicina di più alla circonferenza di raggio 3.0m
    for i, wp in enumerate(w_p):
        # Distanza Euclidea (Pitagora)
        dist = math.hypot(wp.x - robot_pos.x, wp.y - robot_pos.y)
        
        # Quanto siamo vicini al raggio ideale?
        diff = abs(dist - LOOKAHEAD_DIST)
        
        if diff < min_diff:
            min_diff = diff
            best_idx = i
        
        # OTTIMIZZAZIONE IMPORTANTE:
        # Se abbiamo superato i 3.0m e la differenza inizia a crescere,
        # significa che ci stiamo allontanando. Possiamo fermarci qui.
        # (Evita di scansionare tutto il path globale inutilmente)
        if dist > LOOKAHEAD_DIST and diff > min_diff:
            break

    # Caso limite: se il path finisce prima di 3.0m (es. siamo arrivati), prendi l'ultimo.
    if len(w_p) > 0 and best_idx == 0 and min_diff > 2.0:
         best_idx = len(w_p) - 1

    target_wp = w_p[best_idx]
    
    # Ritorna il punto e il suo indice
    return (target_wp.x, target_wp.y), best_idx

def point_to_board(point, res):
    if point is None:
        # rospy.logwarn("point_to_board: ricevuto point=None, ritorno None.")
        return None

    if isinstance(point, Point):
        board_coord = [int((point.x - map_or_x) / res),
                       int((point.y - map_or_y) / res)]
    else:
        board_coord = [int((point[0] - map_or_x) / res),
                       int((point[1] - map_or_y) / res)]
    return board_coord


def check_risk(waypoints, risk_costs):
    is_safe = True
    h, w = risk_costs.shape

    for _, wp in enumerate(waypoints):
        coord = point_to_board([wp.x, wp.y], res)
        x, y = int(coord[0]), int(coord[1])

        if x < 0 or y < 0 or x >= w or y >= h:
            # rospy.logwarn("check_risk: waypoint (%d,%d) fuori dalla risk map (%d,%d).", x, y, w, h)
            break

        check = risk_costs[y, x]  # [row,col] = [y,x]

        if check > 1.0:
            is_safe = False
            break

    return is_safe

def make_straight_segment(start_pt, end_pt, step=0.05):
    """
    Crea una lista di geometry_msgs/Point lungo la linea retta
    da start_pt a end_pt, con passo ~step metri.
    """
    dx = end_pt.x - start_pt.x
    dy = end_pt.y - start_pt.y
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return [Point(start_pt.x, start_pt.y, 0.0)]
    n_pts = max(int(dist / step), 2)
    pts = []
    for i in range(n_pts + 1):
        t = float(i) / n_pts
        pts.append(Point(start_pt.x + t * dx, start_pt.y + t * dy, 0.0))
    return pts


def compute_risk_along_path(waypoints, risk_costs):
    total_risk = 0.0
    h, w = risk_costs.shape

    for _, wp in enumerate(waypoints):
        coord = point_to_board([wp.x, wp.y], res)
        x, y = int(coord[0]), int(coord[1])

        if x < 10 or y < 10 or x >= w-10 or y >= h-10:
            # rospy.logwarn("compute_risk_along_path: waypoint (%d,%d) fuori dalla risk map (%d,%d).", x, y, w, h)
            break

        risk_value = float(risk_costs[y, x])  # [row,col] = [y,x]
        total_risk = max(total_risk, risk_value)

    risk_final = 1 - np.exp(-total_risk/4)
    # print("Risk lungo il path:", risk_final)

    return risk_final

def speed_from_first_risky_point(waypoints, risk_costs,
                                 thr=0.1, horizon_m=3.3, t_react=3.5,
                                 v_min=0.5, v_max=1.0, robot_pos=None):
    """
    Cerca il primo waypoint lungo il path con rischio > thr.
    Calcola la distanza lungo-path dal robot fino a quel waypoint.
    - Se non esiste, o se la distanza è > horizon_m -> v_max
    - Altrimenti v = dist / t_react, clampata [v_min, v_max]

    Ritorna: (v_des, risky_point_or_None, dist_along_to_risky)
      risky_point: geometry_msgs/Point del primo punto rischioso (None se non trovato)
      dist_along_to_risky: distanza dal robot al punto rischioso
    """
    if waypoints is None or len(waypoints) < 2:
        return v_max, None, 0.0

    h, w = risk_costs.shape

    # Distanza iniziale: robot -> primo waypoint
    if robot_pos is not None:
        dist_along = math.hypot(waypoints[0].x - robot_pos.x, waypoints[0].y - robot_pos.y)
    else:
        dist_along = 0.0
    prev = waypoints[0]

    for i, wp in enumerate(waypoints):
        # distanza cumulata lungo il path
        if i > 0:
            dist_along += math.hypot(wp.x - prev.x, wp.y - prev.y)
            prev = wp

        # se troppo lontano, non ci interessa (vai a v_max)
        if dist_along > horizon_m:
            return v_max, None, 0.0

        coord = point_to_board([wp.x, wp.y], res)
        if coord is None:
            continue
        x, y = int(coord[0]), int(coord[1])

        # se fuori mappa, ignora / esci
        if x < 0 or y < 0 or x >= w or y >= h:
            break

        risk_value = float(risk_costs[y, x])
        if risk_value > thr:
            v = dist_along / float(t_react)
            return float(np.clip(v, v_min, v_max)), wp, dist_along

    # nessun punto rischioso entro horizon_m
    return v_max, None, 0.0


def risk_to_speed(risk, v_min=0.1, v_max=1.0):
    """
    Mappa risk in [0,1] a v_des in [v_min, v_max].
    Più rischio => meno velocità (lineare).
    """
    if risk is None or np.isnan(risk):
        return v_min
    r = float(np.clip(risk, 0.0, 0.5))
    v = v_max - r * (v_max - v_min)
    return float(np.clip(v, v_min, v_max))


def find_closest_index_in_path(req_path, point_map):
    """
    Trova l'indice del waypoint in req_path.poses più vicino a point_map (geometry_msgs/Point).
    Lavora in frame map.
    """
    min_dist = float('inf')
    min_idx = 0
    for i, pose_st in enumerate(req_path.poses):
        p = pose_st.pose.position
        dx = p.x - point_map.x
        dy = p.y - point_map.y
        d2 = dx*dx + dy*dy
        if d2 < min_dist:
            min_dist = d2
            min_idx = i
    return min_idx


def build_risk_path_from_robot(start_point_map, start_q, req_path, new_waypoints_map=None,
                               max_dyaw=0.25, alpha=0.6, current_risk=None):
    global th_robot_yaw
    path_msg = Path()
    path_msg.header.frame_id = header_frame
    path_msg.header.stamp = rospy.Time.now()

    if not req_path.poses:
        # rospy.logwarn("build_risk_path_from_robot: req_path vuoto, ritorno path vuoto.")
        return path_msg

    # 1) Trova il punto del global path più vicino al robot
    # idx_robot = find_closest_index_in_path(req_path, start_point_map)

    # # 2) Primo pose: il robot
    # robot_pose = PoseStamped()
    # robot_pose.header.frame_id = header_frame
    # robot_pose.header.stamp = rospy.Time.now()
    # robot_pose.pose.position = start_point_map
    # # Orientazione: uso quella del global path nel punto più vicino
    # robot_pose.pose.orientation = req_path.poses[idx_robot].pose.orientation

    # path_msg.poses.append(robot_pose)

    # 3) Se non ho waypoint ricalcolati, attacco direttamente il global path
    if not new_waypoints_map:
        for pose in req_path.poses:
            path_msg.poses.append(pose)
    else:
        # 4) Aggiungo i waypoint ricalcolati (in frame map)
        for i, waypoint in enumerate(new_waypoints_map):
            pose_msg = PoseStamped()
            pose_msg.header.frame_id = header_frame
            pose_msg.header.stamp = rospy.Time.now()
            pose_msg.pose.position = waypoint
            pose_msg.pose.orientation = Quaternion(0, 0, 0, 1)  # placeholder
            path_msg.poses.append(pose_msg)

        # 5) Riattacco il resto del global path a valle dell'ultimo waypoint nuovo
        last_new_point = new_waypoints_map[-1]
        attach_idx = find_closest_index_in_path(req_path, last_new_point)

        for pose in req_path.poses[attach_idx + 1:]:
            path_msg.poses.append(pose)

    # 6) Ricalcolo orientazioni smooth su TUTTO il path
    if path_msg.poses:
        all_points = [p.pose.position for p in path_msg.poses]
        yaw0 = yaw_from_quaternion(start_q.x, start_q.y, start_q.z, start_q.w)
        smooth_quats = smooth_quats_for_points(all_points, yaw0,
                                               max_dyaw=max_dyaw, alpha=alpha,
                                               current_risk=current_risk)
        for i, q in enumerate(smooth_quats):
            path_msg.poses[i].pose.orientation = q

    return path_msg

def mov_correction(waypoints):
    for i in range(20):
        # print(i)
        # print(waypoints[i])
        if compute_distance(waypoints[i], start) <= compute_distance(waypoints[i+1], start):
            break
    return waypoints[-len(waypoints)+i+1:]


def find_nearest_goal_free(arr, row, col):
    h, w = arr.shape

    # Clamp iniziale
    row = int(min(max(row, 0), h - 1))
    col = int(min(max(col, 0), w - 1))

    # Se il punto iniziale è già sicuro
    if arr[row, col] < 0.5:
        # print("goal_safe") # Troppo spam in console
        # publish_marker(col, row) 
        return row, col

    # Cerchiamo alternative
    mask = arr < 0.3
    indices = np.argwhere(mask)

    if indices.size == 0:
        # rospy.logwarn("Nessun punto safe trovato nella mappa!")
        return row, col 

    # Distanza euclidea
    distances_sq = np.sum((indices - np.array([row, col]))**2, axis=1)
    nearest_index = np.argmin(distances_sq)
    nearest_row, nearest_col = indices[nearest_index]

    publish_marker(nearest_col, nearest_row)
    return nearest_row, nearest_col

    
def find_next_waypoint(waypoints, position):

    min_distance = float('inf')
    index=-1

    for waypoint in waypoints:

        distance = compute_distance(waypoint, position)
        if distance < min_distance:
            min_distance = distance

            index=index+1
        else:
            break    

    return waypoints[index:]
    
def sparsify_path(poses, min_dist=0.05):
    """
    Mantiene solo i punti che distano almeno min_dist dal precedente.
    poses: lista di PoseStamped
    """
    if not poses:
        return []

    new_poses = [poses[0]]
    last_kept_pos = poses[0].pose.position

    for i in range(1, len(poses)):
        curr_pos = poses[i].pose.position
        dist = math.hypot(curr_pos.x - last_kept_pos.x, curr_pos.y - last_kept_pos.y)
        
        if dist >= min_dist:
            new_poses.append(poses[i])
            last_kept_pos = curr_pos
            
    # Assicuriamoci di tenere sempre l'ultimo punto (il goal)
    if len(poses) > 1 and new_poses[-1] != poses[-1]:
        new_poses.append(poses[-1])
        
    return new_poses

def wrap_pi(a):
    return (a + math.pi) % (2*math.pi) - math.pi

def smooth_quats_for_points(points, yaw0, max_dyaw=0.25, alpha=0.6, current_risk=None):
    """
    points: lista di geometry_msgs/Point
    yaw0: yaw iniziale (rad)
    ritorna: lista di geometry_msgs/Quaternion, stessa lunghezza di points

    Idea:
      - calcolo yaw_raw (atan2)
      - faccio smoothing su delta angolare (wrap_pi) + rate limit
      - MA mantengo yaw cumulativo NON wrappato (unwrapped) per evitare salti a ±pi
    """
    if not points:
        return []
    if len(points) == 1:
        q = quaternion_from_euler(0, 0, yaw0)
        return [Quaternion(*q)]

    # yaw grezzo tangente
    yaw_raw = []
    for i in range(len(points)):
        if i < len(points) - 1:
            dx = points[i+1].x - points[i].x
            dy = points[i+1].y - points[i].y
        else:
            dx = points[i].x - points[i-1].x
            dy = points[i].y - points[i-1].y

        if dx*dx + dy*dy > 1e-9:
            yaw_raw.append(math.atan2(dy, dx))
        else:
            yaw_raw.append(yaw_raw[-1] if yaw_raw else yaw0)

    reverse_in_risky_area = current_risk is not None and current_risk > 1.0

    # smoothing + rate limit (UNWRAPPED yaw state)
    yaws = [yaw0]
    for i in range(1, len(points)):
        prev = yaws[-1]
        target = yaw_raw[i]

        # In area rischiosa, se il tratto successivo e' dietro al robot,
        # mantieni il fronte attuale e lascia al controller il moto in retro.
        if reverse_in_risky_area and abs(wrap_pi(target - prev)) > (math.pi / 2.0):
            target = prev

        # errore angolare minimo
        err = wrap_pi(target - prev)

        # smoothing sul delta
        delta_smooth = alpha * err

        # rate limit sul delta
        delta_smooth = max(-max_dyaw, min(max_dyaw, delta_smooth))

        # aggiorno lo stato *senza wrap* (continuità)
        yaws.append(prev + delta_smooth)

    # quaternion
    quats = []
    for y in yaws:
        q = quaternion_from_euler(0, 0, y)
        quats.append(Quaternion(*q))

    return quats


class Location:

    def __init__(self, x, y, predecessor, goal, H, w=15):
        self.x = x
        self.y = y
        self.predecessor = predecessor
        self.goal = goal
        self.H = H
        self.w = w

        # Costi
        self.g = 0.0
        self.h = 0.0
        self.f = 0.0   # Ammissibile (g + h)
        self.fp = 0.0  # Non ammissibile (g + w*h)
        self.g_edge = 0.0
        
        # Calcoli iniziali
        self.calculate_costs()

    def __eq__(self, other):
        return (self.x == other.x) and (self.y == other.y)

    def __hash__(self):
        # Necessario per poter usare Location in set/dict
        return hash((self.x, self.y))

    def calculate_h(self):
        # Euristica euclidea
        if self.goal is not None:
            dx = res * (self.x - self.goal.x)
            dy = res * (self.y - self.goal.y)
            self.h = np.sqrt(dx**2 + dy**2)
        else:
            self.h = 0.0

    def calculate_g_edge(self):
        # Costo extra della cella (oppure della transizione)
        # Esempio: self.g_edge = H[y, x]
        self.g_edge = float(self.H[self.y, self.x])

    def calculate_g(self):
        if self.predecessor is None:
            self.g = 0.0
        else:
            # Diagonale +1.4, altrimenti +1.0
            diag = (self.x != self.predecessor.x) and (self.y != self.predecessor.y)
            step_cost = 1.4 * res if diag else 1.0 * res
            self.g = self.predecessor.g + step_cost + self.g_edge

    def calculate_f(self):
        self.f = self.g + self.h           # ammissibile
        self.fp = self.g + self.w * self.h # per l'espansione Anytime Weighted

    def calculate_costs(self):
        self.calculate_h()
        self.calculate_g_edge()
        self.calculate_g()
        self.calculate_f()

    def is_goal(self):
        if self.goal is None:
            return False
        return (self.x == self.goal.x) and (self.y == self.goal.y)

class Board:
    board = []

    def __init__(self, n_xs, n_ys):
        self.n_xs = n_xs
        self.n_ys = n_ys


def generate_successors(node, board_obj):
    #Valid successors for each node
    
    successors_list = []
    moves = [
        (-1, 0), (1, 0),  # left, right
        (0, -1), (0, 1),  # down, up
        (-1, 1), (1, 1),  # diag up-left, up-right
        (-1, -1), (1, -1) # diag down-left, down-right
    ]

    for dx, dy in moves:
        nx = node.x + dx
        ny = node.y + dy

        # Check limits
        if 0 <= nx < board_obj.n_xs and 0 <= ny < board_obj.n_ys:
            # Se la mappa ha un valore > 50, scarto quella cella
            if node.H[ny, nx] <= 50:
                s = Location(nx, ny, node, node.goal, node.H)
                successors_list.append(s)

    return successors_list


def get_min(temp):
    min_index = 0
    for i in range(len(temp)):
        if temp[i].fp < temp[min_index].fp:
            min_index = i

    min_index2 = min_index
    for i in range(len(temp)):
        if temp[i].fp == temp[min_index].fp:
            if temp[i].h < temp[min_index2].h:
                min_index2 = i

    return temp[min_index2]


def get_waypoint_orientations(waypoints, start_orientation, goal_orientation):

    orientations = []
    for i, waypoint in enumerate(waypoints):
        if i == 0:
            orientations.append(start_orientation)
        elif i == len(waypoints) - 1:
            orientations.append(goal_orientation)
        else:
            # For all other waypoints, use the direction of motion between the previous and next waypoints.
            prev_waypoint = waypoints[i-1]
            dx = waypoint.x - prev_waypoint.x
            dy = waypoint.y - prev_waypoint.y
            # Normalize the direction vector and convert to a quaternion.
            norm = np.sqrt(dx**2 + dy**2)
            if norm > 0:
                x = dx / norm
                y = dy / norm
                w = np.arctan2(y, x)
                orientation = Quaternion(
                    x=0, y=0, z=np.sin(w/2), w=np.cos(w/2))
            else:
                # If the direction vector is zero, use the identity quaternion.
                orientation = Quaternion(x=0, y=0, z=0, w=1)
        orientations.append(orientation)
    return orientations

board_object = Board(dim_map, dim_map)
# print("DIM MAP",dim_map)

def wrap_pi(a):
    return (a + math.pi) % (2*math.pi) - math.pi


def anytime_astar(start, goal, risk_costs,
                  th0=None,                    # yaw iniziale del robot (rad)
                  max_time=0.8,
                  risk_weight=1.0,
                  early_radius_cells=5,        # ~ prime celle vicino allo start
                  forward_cone_deg=60.0,  
                  back_cone_deg=15.0,     # definisce cosa è "avanti"
                  side_pen=0.6,
                  back_pen=1.0):
    """
    A* semplificato, risk-aware, con isteresi sulla direzione orizzontale.

    start, goal: [x, y] in coordinate di griglia
    risk_costs: matrice 2D numpy con il costo/rischio per cella
    hysteresis_dir:
        0  -> nessuna preferenza
        +1 -> preferisci spostarti verso dx (x crescente)
        -1 -> preferisci spostarti verso sx (x decrescente)
    """

    global failed
    failed = False

    h, w = risk_costs.shape
    sx, sy = int(start[0]), int(start[1])
    gx, gy = int(goal[0]), int(goal[1])
    forward_cone = math.radians(forward_cone_deg)
    back_cone = math.radians(back_cone_deg)

    # Se start o goal fuori mappa, fallisci subito
    if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
        # rospy.logwarn("anytime_astar: start (%d,%d) o goal (%d,%d) fuori mappa (%d,%d)",
        #               sx, sy, gx, gy, w, h)
        failed = True
        new_path = []
        world_x = sx * res + map_or_x
        world_y = sy * res + map_or_y
        for _ in range(3):
            new_path.append(Point(world_x, world_y, 0.0))
        return new_path

    def heuristic(x, y):
        return res * math.hypot(x - gx, y - gy)

    # 8-neighbors
    neighbors = [
        (-1, 0), (1, 0),
        (0, -1), (0, 1),
        (-1, 1), (1, 1),
        (-1, -1), (1, -1)
    ]

    start_time = time.time()

    open_heap = []
    counter_local = itertools.count()
    g_score = {(sx, sy): 0.0}
    came_from = {}

    h0 = heuristic(sx, sy)
    f0 = g_score[(sx, sy)] + h0
    heapq.heappush(open_heap, (f0, next(counter_local), sx, sy))

    best_node = (sx, sy)
    best_h = h0

    while open_heap:
        if time.time() - start_time > max_time:
            # tempo massimo raggiunto -> uso il best_node trovato
            break

        f_curr, _, x, y = heapq.heappop(open_heap)

        # Se abbiamo raggiunto il goal, ci fermiamo
        if (x, y) == (gx, gy):
            best_node = (x, y)
            break

        h_curr = heuristic(x, y)
        if h_curr < best_h:
            best_h = h_curr
            best_node = (x, y)

        for dx, dy in neighbors:
            nx = x + dx
            ny = y + dy

            if not (0 <= nx < w and 0 <= ny < h):
                continue

            # Costo di movimento base (euclideo, scalato da res)
            step_dist = math.hypot(dx, dy)
            base_move_cost = res * step_dist

            # Costo/rischio della cella di arrivo
            cell_risk = float(risk_costs[ny, nx])
            step_cost = base_move_cost + risk_weight * cell_risk
            if th0 is not None:
            # siamo "vicini all'inizio"?
                dist0 = math.hypot(x - sx, y - sy)
                if dist0 <= early_radius_cells:
                    step_angle = math.atan2(dy, dx)
                    delta = abs(wrap_pi(step_angle - th0))

                    # classifico il passo
                    is_forward = (delta <= forward_cone)
                    is_backward = (delta >= (math.pi - back_cone))
                    is_side = (not is_forward) and (not is_backward)

                    # penalità base
                    if is_side:
                        step_cost += side_pen
                    elif is_backward:
                        step_cost += back_pen

            # # Isteresi: favorisci dx con hysteresis_dir=+1, sx con -1
            # if hysteresis_dir != 0 and dx != 0:
            #     if math.copysign(1, dx) == hysteresis_dir:
            #         # premio andare nella stessa direzione
            #         step_cost -= hyst_weight
            #     else:
            #         # penalità se vai dalla parte opposta
            #         step_cost += hyst_weight

            # Evita step a costo negativo
            if step_cost < 0.0:
                failed = True
                # rospy.logwarn("anytime_astar: step_cost negativo, fallisco.")
                continue

            tentative_g = g_score[(x, y)] + step_cost
            old_g = g_score.get((nx, ny), float('inf'))

            if tentative_g < old_g:
                g_score[(nx, ny)] = tentative_g
                came_from[(nx, ny)] = (x, y)
                h_next = heuristic(nx, ny)
                f_next = tentative_g + h_next
                heapq.heappush(open_heap, (f_next, next(counter_local), nx, ny))

    # Se non abbiamo trovato neanche best_node, fallisci
    if best_node is None or (best_node not in g_score):
        # rospy.logwarn("anytime_astar: nessun nodo raggiunto, fallisco.")
        failed = True
        new_path = []
        world_x = sx * res + map_or_x
        world_y = sy * res + map_or_y
        for _ in range(3):
            new_path.append(Point(world_x, world_y, 0.0))
        return new_path

    # Ricostruisci il percorso da best_node a start
    path_cells = []
    cx, cy = best_node
    path_cells.append((cx, cy))
    while (cx, cy) != (sx, sy):
        if (cx, cy) not in came_from:
            break
        cx, cy = came_from[(cx, cy)]
        path_cells.append((cx, cy))

    path_cells.reverse()

    # Converte le celle in punti nel mondo (frame della risk map: odom)
    new_path = []
    for (ix, iy) in path_cells:
        world_x = ix * res + map_or_x
        world_y = iy * res + map_or_y
        new_path.append(Point(world_x, world_y, 0.0))

    # print(f"Anytime A* completato in {time.time() - start_time:.2f} sec.")
    return new_path
# def anytime_astar(start, goal, H, max_time=0.25):

#     global failed, risky
#     failed = False
#     risky = False
    
#     start_time = time.time()

#     # Crea i nodi
#     goal_node = Location(goal[0], goal[1], None, None, H)
#     start_node = Location(start[0], start[1], None, goal_node, H)

#     # open_list come coda prioritaria su fp
#     open_list = []
#     heapq.heappush(open_list, (start_node.fp, next(counter), start_node))
#     # set dei visitati
#     closed_set = set()

#     # upper_bound: nodo goal migliore trovato finora (None se non trovato)
#     upper_bound = None  
#     best_cost = float('inf')

#     while open_list:
#         # Controllo tempo
#         if time.time() - start_time > max_time:
#             break

#         # Estraggo nodo con fp minore
#         _, _, current = heapq.heappop(open_list)

#         # Se già visitato, salto
#         if current in closed_set:
#             continue
#         closed_set.add(current)

#         # Se il suo f (ammissibile) >= best_cost, non vale la pena espanderlo
#         if current.f >= best_cost:
#             continue

#         # Se è goal, aggiorno l'upper_bound
#         if current.is_goal():
#             if current.f < best_cost:
#                 upper_bound = current
#                 best_cost = current.f
#             # Non interrompo la ricerca: continuo a cercare se esiste un percorso migliore
#             # (Anytime)
#             continue

#         # Genero i successori
#         successors = generate_successors(current, board_object)
#         for s in successors:
#             # Se s è già nel closed_set, salto
#             if s in closed_set:
#                 continue
#             # Se ho un bound e s.f >= best_cost, potatura
#             if s.f >= best_cost:
#                 continue
#             # Altrimenti lo inserisco in open_list
#             heapq.heappush(open_list, (s.fp, next(counter), s))

#     # Fine del while (o perché terminato il tempo o perché non c'è più niente in open_list)

#     if upper_bound is None: #or cost > 20:
#         print('NO PATH FOUND, STOP THE ROBOT')
#         if not open_list:
#             print("Terminato perché non ci sono più nodi aperti.")
#         elif time.time() - start_time > max_time:
#             print("Terminato perché ha superato il tempo massimo.")

#         #print(upper_bound)
#         new_path = []
#         new_path.append(Point(start[0]*res+map_or_x, start[1]*res+map_or_y, 0))
#         new_path.append(Point(start[0]*res+map_or_x, start[1]*res+map_or_y, 0))
#         new_path.append(Point(start[0]*res+map_or_x, start[1]*res+map_or_y, 0))
#         failed = True

#     # else:vado a ritroso e trovo il path
#     else:
#         temp = upper_bound.predecessor
#         failed = False
#         new_path = []
#         while temp is not None:
#             # new_path.append(Point(temp.x*res+res/2+map_or_x, temp.y*res+res/2+map_or_y, 0))
#             new_path.append(Point(temp.x*res+map_or_x, temp.y*res+map_or_y, 0))
#             temp = temp.predecessor
#         new_path.reverse()

#         print(f"Anytime A* completato in {time.time() - start_time:.2f} sec.")
#         print(f"Miglior costo trovato: {best_cost:.2f}")
#     return new_path
    
def board_to_world(grid_x, grid_y):
    """Converte coordinate griglia in coordinate mondo"""
    world_x = grid_x * res + map_or_x
    world_y = grid_y * res + map_or_y
    return world_x, world_y

def publish_marker(grid_x, grid_y):
    """Pubblica un marker in RViz per il punto trovato"""
    

    # Convertire il punto dalla griglia alle coordinate mondo
    world_x, world_y = board_to_world(grid_x, grid_y)

    # Creare il marker
    marker = Marker()
    marker.header.frame_id = "/darko/map"  
    marker.header.stamp = rospy.Time.now()
    marker.ns = "goal_marker"
    marker.id = 0
    marker.type = Marker.SPHERE
    marker.action = Marker.ADD
    marker.pose.position.x = world_x
    marker.pose.position.y = world_y
    marker.pose.position.z = 0  # Supponiamo z=0
    marker.scale.x = 0.2  # Dimensione del marker
    marker.scale.y = 0.2
    marker.scale.z = 0.2
    marker.color.a = 1.0  # Opacità
    marker.color.r = 1.0  # Rosso
    marker.color.g = 0.0
    marker.color.b = 0.0

    # Pubblicare il marker
    marker_pub.publish(marker)
    # rospy.loginfo(f"Marker pubblicato in: ({world_x}, {world_y})")

def find_closest_index_in_path(req_path, point_map):
    """
    Trova l'indice del waypoint in req_path.poses più vicino a point_map (geometry_msgs/Point).
    Lavora in frame map.
    """
    min_dist = float('inf')
    min_idx = 0
    for i, pose_st in enumerate(req_path.poses):
        p = pose_st.pose.position
        dx = p.x - point_map.x
        dy = p.y - point_map.y
        d2 = dx*dx + dy*dy
        if d2 < min_dist:
            min_dist = d2
            min_idx = i
    return min_idx

def _path_points_xy(points):
    # points: lista di geometry_msgs/Point
    if points is None:
        return np.zeros((0, 2), dtype=np.float32)
    return np.array([[p.x, p.y] for p in points], dtype=np.float32)

def path_divergence_meters(path_a, path_b, use_percentile=90):
    """
    Misura quanto due path sono diversi in metri.
    - path_a, path_b: list[Point] (odom)
    - use_percentile: 90 -> più robusto della media (ignora un po' rumore)
    Ritorna: distanza (m)
    """
    A = _path_points_xy(path_a)
    B = _path_points_xy(path_b)
    if len(A) < 2 or len(B) < 2:
        return 0.0

    # distanza di ogni punto di A dal punto più vicino in B
    # (O(N*M) ma qui i segmenti sono corti, ok a 2Hz)
    dA = []
    for i in range(len(A)):
        diff = B - A[i]
        d2 = (diff[:, 0]**2 + diff[:, 1]**2)
        dA.append(float(np.sqrt(np.min(d2))))
    dB = []
    for j in range(len(B)):
        diff = A - B[j]
        d2 = (diff[:, 0]**2 + diff[:, 1]**2)
        dB.append(float(np.sqrt(np.min(d2))))

    if use_percentile is not None:
        da = float(np.percentile(dA, use_percentile))
        db = float(np.percentile(dB, use_percentile))
    else:
        da = float(np.mean(dA))
        db = float(np.mean(dB))

    return max(da, db)

def dynamic_improve_threshold(div_m,
                              thr_min=0.0, thr_max=0.25,
                              d0=0.15, d1=1.00,
                              gamma=2.0):
    """
    Mappa diversità (metri) -> improve_thr (ratio).
    - div_m <= d0 => thr ~ thr_min
    - div_m >= d1 => thr ~ thr_max
    - in mezzo: interpolazione non lineare (gamma>1 rende più 'severo' quando cresce)
    """
    if div_m <= d0:
        return thr_min
    if div_m >= d1:
        return thr_max

    t = (div_m - d0) / (d1 - d0)     # [0,1]
    t = max(0.0, min(1.0, t))
    t = t**gamma
    return thr_min + t * (thr_max - thr_min)

def create_path_message(new_waypoints_map, start_orientation, req_path):
    """
    Costruisce un nuovo Path:
      - prima i waypoint ricalcolati (in frame map),
      - poi il resto del global path a valle del punto più vicino all'ultimo waypoint nuovo.
    Nessun 'find_next_waypoint', nessun doppio path.
    """
    path_msg = Path()
    path_msg.header.frame_id = header_frame
    path_msg.header.stamp = rospy.Time.now()

    if not new_waypoints_map:
        rospy.logwarn("create_path_message: lista new_waypoints_map vuota, ritorno il global path originale.")
        path_msg = req_path
        path_msg.header.stamp = rospy.Time.now()
        return path_msg

    # 1) Aggiungo i nuovi waypoint locali
    last_pose = None
    for i, waypoint in enumerate(new_waypoints_map):
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = header_frame
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.pose.position = waypoint

        if i == 0:
            # orientazione all'inizio: quella del primo punto del global path (circa robot->path)
            pose_msg.pose.orientation = start_orientation
        else:
            # orientazione lungo il tratto locale: direzione tra i waypoint successivi
            prev_wp = new_waypoints_map[i-1]
            dx = waypoint.x - prev_wp.x
            dy = waypoint.y - prev_wp.y
            angle = math.atan2(dy, dx)
            quat = quaternion_from_euler(0, 0, angle)
            pose_msg.pose.orientation = Quaternion(*quat)

        path_msg.poses.append(pose_msg)
        last_pose = pose_msg

    # 2) Trovo dove riattaccare il global path:
    #    prendo l'ultimo waypoint nuovo, cerco il waypoint del global path più vicino e
    #    riattacco da quello successivo in poi.
    last_new_point = new_waypoints_map[-1]
    attach_idx = find_closest_index_in_path(req_path, last_new_point)
    

    # 3) Aggiungo il resto del global path da attach_idx+1 in poi
    for pose in req_path.poses[attach_idx + 1:]:
        path_msg.poses.append(pose)
    
    path_msg.poses = sparsify_path(path_msg.poses, min_dist=0.1)

    return path_msg

def segment_cost_astarlike(points_odom, risk_costs, risk_weight=2.0):
    """
    points_odom: lista di geometry_msgs/Point (frame odom)
    risk_costs: matrice [row=y, col=x]
    Ritorna un costo simile a quello usato in anytime_astar:
      sum( dist_step + risk_weight * cell_risk(next_cell) )
    """
    if points_odom is None or len(points_odom) < 2:
        return float('inf')

    h, w = risk_costs.shape
    total = 0.0

    # Precalcola coordinate griglia (board) e filtra quelle non valide
    board_pts = []
    for p in points_odom:
        c = point_to_board([p.x, p.y], res)
        if c is None:
            return float('inf')
        x, y = int(c[0]), int(c[1])
        if x < 0 or y < 0 or x >= w or y >= h:
            return float('inf')
        board_pts.append((x, y))

    for (x0, y0), (x1, y1) in zip(board_pts[:-1], board_pts[1:]):
        dx = x1 - x0
        dy = y1 - y0
        step_dist = res * math.hypot(dx, dy)  # coerente con griglia
        cell_risk = float(risk_costs[y1, x1])
        total += step_dist + risk_weight * cell_risk

    return total


class RiskReplanningNode:
    def __init__(self):
        rospy.init_node('replanning_subscriber_node', anonymous=True)

        self.map_frame = "darko/map"
        self.odom_frame = "darko/odom"
        self.base_frame = "darko/base_footprint"
        # TF2
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # Parametri e Variabili di stato
        self.latest_path = None
        self.path_received = False

        self.current_goal = None             # geometry_msgs/Point dell'ultimo goal del global path
        self.goal_reached = False            # True = abbiamo raggiunto il goal, non pubblicare risk_path
        self.goal_tolerance = rospy.get_param("~goal_tolerance", 0.3)  # metri
        self.debug_odom_pub = rospy.Publisher('/darko/debug/odom_waypoints', MarkerArray, queue_size=1)
        self.hysteresis_dir = 0
        self.last_risk_path = None          # ultimo path pubblicato su /robot/risk_path
        self.new_global_received = False
        self.last_publish_time = rospy.Time(0)
        self.last_published_path = None
        self.publish_divergence_thr = 0.15  # metri: soglia minima per ripubblicare
        self.heartbeat_sec = 3.0            # pubblica comunque dopo 3s

        # Flags e variabili globali (ereditate dal tuo codice)
        # Nota: Idealmente queste dovrebbero essere tutte self.variabile, 
        # ma le lascio globali se le tue funzioni helper esterne (es. sev_coll_risk) le usano così.
        global vel, start, loc_grid_flag, occ_grid_flag, vel_flag, position_flag, occupancy_grid, loc_grid, marker_pub, speed_grid_flag, speed_grid
        
        # Inizializza flag a False per sicurezza
        loc_grid_flag = False
        occ_grid_flag = False
        speed_grid_flag = False
        vel_flag = False
        position_flag = False

        self.true_counter=0
        self.path_counter=0

        # --- SUBSCRIBERS ---
        rospy.Subscriber('/darko/move_base/GlobalPlanner/plan', Path, self.path_callback)
        
        rospy.Subscriber(coll_map_topic, OccupancyGrid, occ_map_callback)
        rospy.Subscriber(speed_map_topic, OccupancyGrid, speed_map_callback)
        rospy.Subscriber(loc_map_topic, OccupancyGrid, loc_map_callback)
        self.robot_pose_sub = rospy.Subscriber(pose_topic, PoseWithCovarianceStamped, robotPosition_cb)
        rospy.Subscriber(odom_topic, Odometry, velocity_cb)

        # --- PUBLISHERS ---
        self.nav_path_pub = rospy.Publisher('/robot/risk_path', Path, queue_size=10)
        # self.ref_vel_pub = rospy.Publisher('/risk_planner_flag', RiskPlannerFlag, queue_size=10)
        marker_pub = rospy.Publisher("visualization_marker", Marker, queue_size=10)
        self.safe_vel_pub = rospy.Publisher('/darko/safe_vel', Float32, queue_size=10)
        self.last_v_des = 1.0 # m/s
        self.w_max_pub = rospy.Publisher('/darko/w_max', Float32, queue_size=10)

        self.risky_point_marker_pub = rospy.Publisher('/darko/debug/risky_speed_point', Marker, queue_size=1)
        self.mppi_reset_pub = rospy.Publisher('/darko/mppi_reset_ctrl', Bool, queue_size=1)
        self.debug_div_pub = rospy.Publisher('/darko/debug/divergence_check', MarkerArray, queue_size=1)

        self.w_max_default = rospy.get_param("~w_max_default", 1.0)
        self.w_max_risky = rospy.get_param("~w_max_risky", 0.05)
        self.w_risk_thr = rospy.get_param("~w_risk_thr", 0.1)

        self.check_speed_timer = rospy.Timer(rospy.Duration(0.2), self.velocity_limit_callback)


        # --- LOOP A 2Hz ---
        self.run()

    def transform_pose(self, pose_stamped, target_frame):
        try:
            # Trasforma dal frame di pose_stamped a target_frame
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                pose_stamped.header.frame_id,
                rospy.Time(0),
                rospy.Duration(0.2)
            )
            return tf2_geom.do_transform_pose(pose_stamped, transform)
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            rospy.logwarn("TF transform failed: %s", str(e))
            return None

    def _get_robot_pose_tf(self):
        """Ottiene la posizione corrente del robot via TF (map -> base_footprint).
        Usa odometria corrente + correzione AMCL, molto più reattivo del raw AMCL.
        Ritorna (Point, Quaternion) in map frame, o None se TF non disponibile."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rospy.Time(0), rospy.Duration(0.1))
            pos = Point(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
            ori = Quaternion(t.transform.rotation.x, t.transform.rotation.y,
                            t.transform.rotation.z, t.transform.rotation.w)
            return pos, ori
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None

    def publish_debug_waypoints(self, waypoints_odom, start_odom, chosen_index, window_size):
        """
        Visualizza i waypoint nel frame ODOM per capire perché l'algoritmo sceglie quel punto.
        """
        marker_array = MarkerArray()
        
        # Marker per la finestra di ricerca (bordo visuale approssimato)
        # Disegniamo una sfera trasparente attorno al robot per vedere il limite
        limit_marker = Marker()
        limit_marker.header.frame_id = self.odom_frame
        limit_marker.header.stamp = rospy.Time.now()
        limit_marker.ns = "debug_limit"
        limit_marker.id = 9999
        limit_marker.type = Marker.CYLINDER
        limit_marker.action = Marker.ADD
        limit_marker.pose.position = start_odom
        limit_marker.scale.x = window_size * 2
        limit_marker.scale.y = window_size * 2
        limit_marker.scale.z = 0.1
        limit_marker.color.a = 0.1 # Molto trasparente
        limit_marker.color.r = 1.0
        limit_marker.color.g = 1.0
        limit_marker.color.b = 0.0
        marker_array.markers.append(limit_marker)

        for i, wp in enumerate(waypoints_odom):
            marker = Marker()
            marker.header.frame_id = self.odom_frame
            marker.header.stamp = rospy.Time.now()
            marker.ns = "debug_points"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = wp
            marker.pose.orientation.w = 1.0
            
            # Logica Colore
            if i == chosen_index:
                # IL PRESCELTO: BLU E GROSSO
                marker.scale.x = 0.3
                marker.scale.y = 0.3
                marker.scale.z = 0.3
                marker.color.a = 1.0
                marker.color.b = 1.0 
                marker.color.r = 0.0
                marker.color.g = 0.0
                marker.text = "CHOSEN"
            else:
                marker.scale.x = 0.1
                marker.scale.y = 0.1
                marker.scale.z = 0.1
                marker.color.a = 0.8
                
                # Calcola distanza per vedere come lo vede l'algoritmo
                dist = math.hypot(wp.x - start_odom.x, wp.y - start_odom.y)
                
                if dist <= window_size:
                    # DENTRO: VERDE
                    marker.color.g = 1.0
                    marker.color.r = 0.0
                else:
                    # FUORI: ROSSO (questi dovrebbero essere dopo il break)
                    marker.color.r = 1.0
                    marker.color.g = 0.0
                    
            marker_array.markers.append(marker)

        # self.debug_odom_pub.publish(marker_array)

    def path_callback(self, msg):
        self.latest_path = msg
        self.path_received = True
        self.new_global_received = True     # <--- NUOVO

        # NON resettare last_risk_path: serve come riferimento per il distance-check
        # (altrimenti il check confronta il robot col nuovo path, a cui è sempre vicino)

        if msg.poses:
            self.current_goal = msg.poses[-1].pose.position
            self.goal_reached = False
            # rospy.loginfo("Nuovo global path ricevuto, goal aggiornato e risk_path riabilitato.")
        else:
            self.current_goal = None
            self.goal_reached = True
            rospy.logwarn("Path globale vuoto, disabilito risk_path.")

    def run(self):
        """Loop principale a 2Hz"""
        rate = rospy.Rate(2)
        rospy.loginfo("Risk Replanning Node started at 2 Hz")
        

        while not rospy.is_shutdown():
            try:
                self.replanning_logic()
            except Exception as e:
                rospy.logerr("Exception in replanning_logic: %s", str(e))
                # qui puoi anche decidere di pubblicare un path vuoto o un segnale di stop
            rate.sleep()

    def velocity_limit_callback(self, event):
        global vel, start, speed_grid_flag, speed_grid
        
        # Se non abbiamo ancora path o mappe, usiamo valori safe di default
        if not self.path_received or self.latest_path is None or not speed_grid_flag:
            # Pubblica max limits di default o resta in attesa
             # v=1.0, w=1.0 per esempio, o più conservativo
            self.safe_vel_pub.publish(Float32(0.5))
            self.w_max_pub.publish(Float32(1.0))
            return

        # Recupera path corrente: preferisci il risk path se disponibile
        if self.last_risk_path is not None and self.last_risk_path.poses:
            req_path = self.last_risk_path
        else:
            req_path = self.latest_path
        
        # Converti path in odom (come in replanning_logic)
        # NOTA: qui facciamo una conversione veloce solo per checkare la velocità
        # Idealmente potremmo salvare 'waypoints_odom' da replanning_logic se fosse garantito girare spesso,
        # ma replanning_logic gira a 1Hz. Qui siamo a 10Hz.
        
        # 1) Posizione robot via TF (odom -> base_footprint, molto più reattivo di AMCL)
        try:
            t = self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, rospy.Time(0), rospy.Duration(0.1))
            start_odom = Point(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
        except:
            return

        # 2) Waypoints in odom (ottimizzazione: trasformiamo solo i prossimi N metri?)
        # Per semplicità, trasformiamo tutto il path, ma attenzione alle performance.
        # Se il path è lungo, potrebbe essere pesante farlo a 10Hz.
        # Alternativa: usiamo il path salvato self.last_waypoints_odom se esiste?
        # Non lo salviamo ancora. Facciamo la trasformazione.
        
        waypoints_odom = []
        # Prendiamo solo i primi N punti per velocità
        for pose_st in req_path.poses[:50]:
            pose_map = PoseStamped()
            pose_map.header.frame_id = req_path.header.frame_id
            pose_map.header.stamp = req_path.header.stamp
            p = pose_st.pose
            pose_map.pose.position = Point(p.position.x, p.position.y, p.position.z)
            pose_map.pose.orientation = Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
            pose_odom = self.transform_pose(pose_map, self.odom_frame)
            if pose_odom:
                waypoints_odom.append(pose_odom.pose.position)

        if not waypoints_odom:
            return

        # Trova waypoint più vicino
        waypoints_odom = find_next_waypoint(waypoints_odom, start_odom)
        
        # Calcola speed limit
        speed_risk_costs = np.flipud(speed_grid)
        
        v_des, risky_point, dist_to_risky = speed_from_first_risky_point(
            waypoints_odom, speed_risk_costs,
            thr=9.0, horizon_m=3.3, t_react=2.0,
            v_min=0.2, v_max=1.0, robot_pos=start_odom
        )

        # Pubblica marker di debug per il primo punto rischioso
        self._publish_risky_point_marker(risky_point, dist_to_risky, v_des)

        # Filtro
        v_des = max(0.2, 0.6 * v_des + 0.3 * self.last_v_des + 0.1 * vel)
        self.last_v_des = v_des

        # W limit: se il robot si trova in una cella con rischio > 3, limita w_max
        # per scoraggiare rotazioni in zone a rischio (evita che il robot torni indietro)
        w_max = self.w_max_default
        coord_robot = point_to_board([start_odom.x, start_odom.y], res)
        if coord_robot is not None:
            xr, yr = int(coord_robot[0]), int(coord_robot[1])
            h_sg, w_sg = speed_risk_costs.shape
            if 0 <= xr < w_sg and 0 <= yr < h_sg:
                robot_cell_risk = float(speed_risk_costs[yr, xr])
                if robot_cell_risk > 1.0:
                    w_max = self.w_max_risky

        # Pubblica w_max su topic dedicato (per MPPI e altri subscriber)
        w_max_msg = Float32()
        w_max_msg.data = float(w_max)
        self.w_max_pub.publish(w_max_msg)

        # Pubblica v_des su safe_vel
        self.safe_vel_pub.publish(Float32(float(v_des)))

    def _publish_risky_point_marker(self, risky_point, dist_along, v_des):
        """Pubblica un marker in RViz sul primo punto rischioso usato per il calcolo velocità."""
        m = Marker()
        m.header.frame_id = self.odom_frame
        m.header.stamp = rospy.Time.now()
        m.ns = "risky_speed_point"
        m.id = 0
        m.type = Marker.SPHERE

        if risky_point is not None:
            m.action = Marker.ADD
            m.pose.position.x = risky_point.x
            m.pose.position.y = risky_point.y
            m.pose.position.z = 0.3
            m.scale.x = 0.25
            m.scale.y = 0.25
            m.scale.z = 0.25
            # Arancione
            m.color.a = 1.0
            m.color.r = 1.0
            m.color.g = 0.5
            m.color.b = 0.0
            m.lifetime = rospy.Duration(1.0)
        else:
            # Nessun punto rischioso: cancella il marker
            m.action = Marker.DELETE

        self.risky_point_marker_pub.publish(m)

        # Marker testo con info distanza e velocità
        mt = Marker()
        mt.header.frame_id = self.odom_frame
        mt.header.stamp = rospy.Time.now()
        mt.ns = "risky_speed_point"
        mt.id = 1
        mt.type = Marker.TEXT_VIEW_FACING

        if risky_point is not None:
            mt.action = Marker.ADD
            mt.pose.position.x = risky_point.x
            mt.pose.position.y = risky_point.y
            mt.pose.position.z = 0.6
            mt.scale.z = 0.15
            mt.color.a = 1.0
            mt.color.r = 1.0
            mt.color.g = 1.0
            mt.color.b = 1.0
            mt.text = "d=%.2fm v=%.2f" % (dist_along, v_des)
            mt.lifetime = rospy.Duration(1.0)
        else:
            mt.action = Marker.DELETE

        self.risky_point_marker_pub.publish(mt)

    def _publish_divergence_debug(self, new_path_msg, old_path_msg, dist, need_reset):
        """Pubblica marker di debug: punto ~1m avanti al robot sul nuovo path, nearest sul vecchio, linea tra i due."""
        ma = MarkerArray()
        stamp = rospy.Time.now()

        if old_path_msg is None or len(new_path_msg.poses) < 2 or len(old_path_msg.poses) < 2:
            delete_marker = Marker()
            delete_marker.header.frame_id = header_frame
            delete_marker.action = Marker.DELETEALL
            ma.markers.append(delete_marker)
            self.debug_div_pub.publish(ma)
            return

        robot_xy = np.array([start.x, start.y], dtype=np.float32)

        # Trova il punto usato dal check (stesso di _first_meter_lateral_divergence)
        new_xy = np.array([[ps.pose.position.x, ps.pose.position.y]
                           for ps in new_path_msg.poses], dtype=np.float32)
        new_d2 = (new_xy[:, 0] - robot_xy[0])**2 + (new_xy[:, 1] - robot_xy[1])**2
        robot_idx_new = int(np.argmin(new_d2))
        target_idx = robot_idx_new + 20

        if target_idx >= len(new_path_msg.poses):
            delete_marker = Marker()
            delete_marker.header.frame_id = header_frame
            delete_marker.action = Marker.DELETEALL
            ma.markers.append(delete_marker)
            self.debug_div_pub.publish(ma)
            return

        p_new = new_path_msg.poses[target_idx].pose.position

        # Nearest sul vecchio path (solo da robot in poi)
        old_xy = np.array([[ps.pose.position.x, ps.pose.position.y]
                           for ps in old_path_msg.poses], dtype=np.float32)
        old_d2_robot = (old_xy[:, 0] - robot_xy[0])**2 + (old_xy[:, 1] - robot_xy[1])**2
        robot_idx_old = int(np.argmin(old_d2_robot))
        old_xy_ahead = old_xy[robot_idx_old:]

        if len(old_xy_ahead) < 2:
            return

        diff = old_xy_ahead - np.array([p_new.x, p_new.y], dtype=np.float32)
        nearest_local = int(np.argmin(diff[:, 0]**2 + diff[:, 1]**2))
        nearest_global = robot_idx_old + nearest_local
        p_old = old_path_msg.poses[nearest_global].pose.position

        # Colore: verde se OK, rosso se reset
        r, g = (1.0, 0.0) if need_reset else (0.0, 1.0)

        # Marker 0: sfera sulla posizione robot (giallo)
        m0 = Marker()
        m0.header.frame_id = header_frame
        m0.header.stamp = stamp
        m0.ns = "div_check"
        m0.id = 0
        m0.type = Marker.SPHERE
        m0.action = Marker.ADD
        m0.pose.position.x = start.x
        m0.pose.position.y = start.y
        m0.pose.position.z = 0.15
        m0.pose.orientation.w = 1.0
        m0.scale.x = m0.scale.y = m0.scale.z = 0.10
        m0.color.r, m0.color.g, m0.color.b, m0.color.a = 1.0, 1.0, 0.0, 1.0
        ma.markers.append(m0)

        # Marker 1: sfera sul punto ~1m avanti (nuovo path) - verde/rosso
        m1 = Marker()
        m1.header.frame_id = header_frame
        m1.header.stamp = stamp
        m1.ns = "div_check"
        m1.id = 1
        m1.type = Marker.SPHERE
        m1.action = Marker.ADD
        m1.pose.position = p_new
        m1.pose.orientation.w = 1.0
        m1.scale.x = m1.scale.y = m1.scale.z = 0.12
        m1.color.r, m1.color.g, m1.color.b, m1.color.a = r, g, 0.0, 1.0
        ma.markers.append(m1)

        # Marker 2: sfera sul nearest del vecchio path (blu)
        m2 = Marker()
        m2.header.frame_id = header_frame
        m2.header.stamp = stamp
        m2.ns = "div_check"
        m2.id = 2
        m2.type = Marker.SPHERE
        m2.action = Marker.ADD
        m2.pose.position = p_old
        m2.pose.orientation.w = 1.0
        m2.scale.x = m2.scale.y = m2.scale.z = 0.12
        m2.color.r, m2.color.g, m2.color.b, m2.color.a = 0.0, 0.5, 1.0, 1.0
        ma.markers.append(m2)

        # Marker 3: linea tra i due punti
        m3 = Marker()
        m3.header.frame_id = header_frame
        m3.header.stamp = stamp
        m3.ns = "div_check"
        m3.id = 3
        m3.type = Marker.LINE_STRIP
        m3.action = Marker.ADD
        m3.points.append(Point(p_new.x, p_new.y, p_new.z))
        m3.points.append(Point(p_old.x, p_old.y, p_old.z))
        m3.scale.x = 0.04
        m3.color.r, m3.color.g, m3.color.b, m3.color.a = r, g, 0.0, 0.8
        m3.pose.orientation.w = 1.0
        ma.markers.append(m3)

        # Marker 4: testo con distanza
        m4 = Marker()
        m4.header.frame_id = header_frame
        m4.header.stamp = stamp
        m4.ns = "div_check"
        m4.id = 4
        m4.type = Marker.TEXT_VIEW_FACING
        m4.action = Marker.ADD
        m4.pose.position.x = (p_new.x + p_old.x) / 2.0
        m4.pose.position.y = (p_new.y + p_old.y) / 2.0
        m4.pose.position.z = 0.3
        m4.pose.orientation.w = 1.0
        m4.scale.z = 0.15
        m4.color.r, m4.color.g, m4.color.b, m4.color.a = 1.0, 1.0, 1.0, 1.0
        m4.text = "div: %.2fm %s" % (dist, "RESET" if need_reset else "ok")
        ma.markers.append(m4)

        self.debug_div_pub.publish(ma)

    def _first_meter_lateral_divergence(self, new_path_msg, old_path_msg):
        """
        Trova il punto ~20 wp avanti dal robot sul nuovo path,
        e la sua distanza minima dalla parte rilevante del vecchio path.
        """
        if old_path_msg is None or len(new_path_msg.poses) < 2 or len(old_path_msg.poses) < 2:
            return 0.0

        robot_xy = np.array([start.x, start.y], dtype=np.float32)

        # Trova indice più vicino al robot sul nuovo path
        new_xy = np.array([[ps.pose.position.x, ps.pose.position.y]
                           for ps in new_path_msg.poses], dtype=np.float32)
        new_d2 = (new_xy[:, 0] - robot_xy[0])**2 + (new_xy[:, 1] - robot_xy[1])**2
        robot_idx_new = int(np.argmin(new_d2))

        # Punto ~20 wp avanti dal robot sul nuovo path
        target_idx = robot_idx_new + 20
        if target_idx >= len(new_path_msg.poses):
            return 0.0
        p = new_path_msg.poses[target_idx].pose.position

        # Trova indice più vicino al robot sul vecchio path, cerca solo da lì in poi
        old_xy = np.array([[ps.pose.position.x, ps.pose.position.y]
                           for ps in old_path_msg.poses], dtype=np.float32)
        old_d2 = (old_xy[:, 0] - robot_xy[0])**2 + (old_xy[:, 1] - robot_xy[1])**2
        robot_idx_old = int(np.argmin(old_d2))

        old_xy_ahead = old_xy[robot_idx_old:]
        if len(old_xy_ahead) < 2:
            return 0.0

        diff = old_xy_ahead - np.array([p.x, p.y], dtype=np.float32)
        return float(np.sqrt(np.min(diff[:, 0]**2 + diff[:, 1]**2)))

    def _maybe_publish_path(self, new_path_msg, force=False):
        """Pubblica il path solo se significativamente diverso o heartbeat scaduto."""
        now = rospy.Time.now()
        heartbeat_expired = (now - self.last_publish_time).to_sec() > self.heartbeat_sec

        should_publish = force or heartbeat_expired

        if not should_publish and self.last_published_path is not None:
            new_pts = [p.pose.position for p in new_path_msg.poses]
            old_pts = [p.pose.position for p in self.last_published_path.poses]
            div = path_divergence_meters(new_pts, old_pts, use_percentile=90)
            if div > self.publish_divergence_thr:
                should_publish = True
                # rospy.loginfo("Path divergenza %.2fm > soglia %.2fm, pubblico.", div, self.publish_divergence_thr)
        elif self.last_published_path is None:
            should_publish = True

        # Debug markers: pubblica sempre (2Hz) per tracciare posizione robot e check
        first_m_div = self._first_meter_lateral_divergence(new_path_msg, self.last_published_path)
        need_reset = first_m_div > 0.5
        self._publish_divergence_debug(new_path_msg, self.last_published_path, first_m_div, need_reset)

        if should_publish:
            new_path_msg.header.stamp = now
            new_path_msg.header.frame_id = header_frame
            self.nav_path_pub.publish(new_path_msg)

            if need_reset:
                self.mppi_reset_pub.publish(Bool(data=True))
                rospy.loginfo("MPPI reset: primo metro divergenza %.2fm", first_m_div)

            self.last_published_path = new_path_msg
            self.last_publish_time = now
            if heartbeat_expired and not force:
                rospy.loginfo("Heartbeat: ripubblico path (%.1fs senza pubblicazioni).",
                              (now - self.last_publish_time).to_sec())

        self.last_risk_path = new_path_msg
        return should_publish

    def replanning_logic(self):
        global vel, start, th_robot_q, th_robot_yaw, loc_grid_flag, occ_grid_flag, vel_flag, position_flag, occupancy_grid, loc_grid, speed_grid, speed_grid_flag


        # 1. Controlla se abbiamo tutti i dati necessari
        if not self.path_received or self.latest_path is None:
            return

        if not (loc_grid_flag and occ_grid_flag and vel_flag and position_flag and speed_grid_flag):
            rospy.logwarn_throttle(2, "Waiting for maps, velocity or position data...")
            return

        # Aggiorna posizione robot via TF (più reattivo di AMCL raw)
        tf_pose = self._get_robot_pose_tf()
        if tf_pose is not None:
            start = tf_pose[0]
            th_robot_q = tf_pose[1]
            th_robot_yaw = yaw_from_quaternion(th_robot_q.x, th_robot_q.y, th_robot_q.z, th_robot_q.w)

        # --- NUOVO: se abbiamo raggiunto il goal, non pubblichiamo risk_path ---
        if self.current_goal is not None:
            dist_to_goal = compute_distance(start, self.current_goal)

            if dist_to_goal < self.goal_tolerance:
                if not self.goal_reached:
                    rospy.loginfo(
                        "Goal raggiunto (dist=%.2f < tol=%.2f). Sospendo pubblicazione risk_path fino al prossimo global path.",
                        dist_to_goal, self.goal_tolerance
                    )
                self.goal_reached = True

        if self.goal_reached:
            # Non fare replanning, non pubblicare niente
            return

        # LOGICA ORIGINALE ADATTATA
        risky = False
        start_time1 = time.time()

        # Usa self.latest_path invece di req.path
        if self.new_global_received or self.last_risk_path is None or self.path_counter >= 5:
            self.path_counter = 0
            req_path = self.latest_path
        else:
            self.path_counter +=1
            req_path = self.last_risk_path

        # Path di riferimento per il distance-check = ultimo risk_path pubblicato
        # (è il path che il robot sta effettivamente seguendo)
        if self.last_risk_path is not None and self.last_risk_path.poses:
            dist_check_path = self.last_risk_path
        else:
            dist_check_path = req_path

        # 1) Converto i waypoint del path da map -> odom
        waypoints_odom = []
        for pose_st in req_path.poses:
            pose_map = PoseStamped()
            pose_map.header.frame_id = req_path.header.frame_id
            pose_map.header.stamp = req_path.header.stamp
            p = pose_st.pose
            pose_map.pose.position = Point(p.position.x, p.position.y, p.position.z)
            pose_map.pose.orientation = Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)

            pose_odom = self.transform_pose(pose_map, self.odom_frame)
            if pose_odom is None:
                continue
            waypoints_odom.append(pose_odom.pose.position)

        if not waypoints_odom:
            rospy.logwarn("Nessun waypoint trasformato in odom, salto iterazione.")
            return

        # 2) Trasforma anche 'start' in odom
        start_pose_map = PoseStamped()
        start_pose_map.header.frame_id = req_path.header.frame_id  # "darko/map"
        start_pose_map.pose.position = Point(start.x, start.y, start.z)
        start_pose_map.pose.orientation = Quaternion(th_robot_q.x, th_robot_q.y, th_robot_q.z, th_robot_q.w)
        start_pose_odom = self.transform_pose(start_pose_map, self.odom_frame)
        th_robot_yaw_odom = yaw_from_quaternion(
            start_pose_odom.pose.orientation.x,
            start_pose_odom.pose.orientation.y,
            start_pose_odom.pose.orientation.z,
            start_pose_odom.pose.orientation.w
        )

        start_odom = start_pose_odom.pose.position

        # 3) Ora lavora SEMPRE in odom
        waypoints_odom = find_next_waypoint(waypoints_odom, start_odom)

        # Waypoints del path che il robot sta seguendo (per distance check)
        if dist_check_path is req_path:
            dist_check_wp = waypoints_odom
        else:
            dist_check_wp = []
            for pose_st in dist_check_path.poses:
                pose_map = PoseStamped()
                pose_map.header.frame_id = dist_check_path.header.frame_id
                pose_map.header.stamp = dist_check_path.header.stamp
                p = pose_st.pose
                pose_map.pose.position = Point(p.position.x, p.position.y, p.position.z)
                pose_map.pose.orientation = Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                pose_odom = self.transform_pose(pose_map, self.odom_frame)
                if pose_odom is None:
                    continue
                dist_check_wp.append(pose_odom.pose.position)
            dist_check_wp = find_next_waypoint(dist_check_wp, start_odom) if dist_check_wp else waypoints_odom

        #sev_coll = sev_coll_risk(vel)
        occ_risk_coll = risk_compute_log(occupancy_grid)
        H = risk_map_compute(occ_risk_coll, loc_grid)
        risk_costs = np.flipud(H)

        # -- NUOVO: calcolo risk map specifica per la velocità
        # speed_risk_coll = risk_compute_log(speed_grid)
        # H_speed = risk_map_compute(speed_risk_coll, loc_grid)
        speed_risk_costs = np.flipud(speed_grid)


        # Check Risk
        is_ok = check_risk(waypoints_odom, risk_costs)
        # is_ok = True

        # --- Check distanza robot-path: se troppo lontano, forza replanning ---
        min_dist_to_path = float('inf')
        closest_idx = 0
        for i, wp in enumerate(dist_check_wp):
            d = math.hypot(wp.x - start_odom.x, wp.y - start_odom.y)
            if d < min_dist_to_path:
                min_dist_to_path = d
                closest_idx = i

        dist_force_thr = rospy.get_param("~dist_force_accept", 0.3)
        if min_dist_to_path > dist_force_thr:
            rospy.loginfo("Robot distante %.2fm dal path corrente (>%.2fm), forzo replanning.",
                          min_dist_to_path, dist_force_thr)
            is_ok = False

        # --- Check aggiuntivo: quando arriva un nuovo global path ---
        # Se il path risulta safe ma il robot è lontano, verifica il tratto rettilineo
        if is_ok and self.new_global_received:
            # Trova il punto più vicino del path (in odom) al robot
            min_dist_to_path = float('inf')
            closest_idx = 0
            for i, wp in enumerate(waypoints_odom):
                d = math.hypot(wp.x - start_odom.x, wp.y - start_odom.y)
                if d < min_dist_to_path:
                    min_dist_to_path = d
                    closest_idx = i

            if min_dist_to_path > 1.0:
                # Crea segmento rettilineo robot -> punto più vicino del path
                bridge_pts = make_straight_segment(start_odom, waypoints_odom[closest_idx])
                # Unione: segmento artificiale + pezzo di path dal closest_idx in poi
                combined_wps = bridge_pts + list(waypoints_odom[closest_idx:])
                # Crea Point wrapper per check_risk (servono oggetti con .x, .y)
                bridge_safe = check_risk(combined_wps, risk_costs)
                if not bridge_safe:
                    rospy.loginfo(
                        "Path safe ma robot distante %.2fm: il tratto rettilineo non e' sicuro, forzo replanning.",
                        min_dist_to_path)
                    is_ok = False


        # print(time.time() - start_time1)

        new_path_msg = Path()

        if is_ok == True and self.true_counter <4:
            self.true_counter +=1
            # Path è sicuro: uso il global path, ma facendolo partire dalla POSIZIONE ATTUALE DEL ROBOT
            new_path_msg = build_risk_path_from_robot(
                start,      # posizione AMCL in frame map
                th_robot_q,  # orientazione AMCL in frame map
                req_path,   # global path originale
                new_waypoints_map=None  # nessun replanning locale
            )

            self._maybe_publish_path(new_path_msg, force=self.new_global_received)
            self.new_global_received = False

        else:
            self.true_counter = 0
            start_waypoint = (start_odom.x, start_odom.y)          
            goal_waypoint, ind = choose_next_goal(waypoints_odom, start_odom)

            # self.publish_debug_waypoints(waypoints_odom, start_odom, ind, window_size=3.2)
            
            if goal_waypoint is None:
                rospy.logwarn("Nessun goal valido trovato, salto iterazione di replanning.")
                return

            start_orientation = th_robot_q

            # --- start/goal in BOARD (sempre in odom) ---
            start_board = point_to_board(start_waypoint, res)
            # rospy.loginfo("start board %s", start_board)

            goal_board = point_to_board(goal_waypoint, res)
            if goal_board is None or start_board is None:
                rospy.logwarn("Start o goal fuori mappa / non valido, salto replanning.")
                return

            # Trova goal safe vicino sulla griglia
            tr = find_nearest_goal_free(occ_risk_coll, goal_board[1], goal_board[0])
            goal_board = [tr[1], tr[0]]

            # rospy.loginfo("Replanning logic start...")

            # --- Penalità laterale adattiva in base alla speed_map ---
            sb_x, sb_y = int(start_board[0]), int(start_board[1])
            h_sp, w_sp = speed_risk_costs.shape
            if 0 <= sb_x < w_sp and 0 <= sb_y < h_sp:
                robot_speed_risk = float(speed_risk_costs[sb_y, sb_x])
            else:
                robot_speed_risk = 0.0

            if robot_speed_risk > 1.0:
                # In zona occupata: curvare è molto costoso, forza avanti/indietro
                astar_side_pen = 3.0
                astar_radius = 12
                back_pen = 0.0
            else:
                # Fuori pericolo: curvare costa pochissimo
                astar_side_pen = 2.5
                astar_radius = 5
                back_pen = 0.1

            # --- 1) Anytime A* in odom (via griglia) ---
            new_waypoints_odom = anytime_astar(
                start_board,
                goal_board,
                risk_costs,
                th0=th_robot_yaw_odom,
                early_radius_cells=astar_radius,
                side_pen=astar_side_pen,
                back_pen=back_pen
            )

            global failed
            if failed or len(new_waypoints_odom) < 2:
                rospy.logwarn("Replanning fallito o path troppo corto, riuso il global path originale.")
                # req_path.header.stamp = rospy.Time.now()
                # req_path.header.frame_id = self.map_frame
                # self.nav_path_pub.publish(req_path)
                self.last_risk_path = req_path
                self.new_global_received = False
                return

            # if len(new_waypoints_odom) >= 2:
            #     dx_tot = new_waypoints_odom[20].x - new_waypoints_odom[0].x
            #     # una soglia piccola per evitare rumore
            #     if abs(dx_tot) > 0.05:
            #         self.hysteresis_dir = 1 if dx_tot > 0.0 else -1
            #     else:
            #         self.hysteresis_dir = 0
            # else:
            #     # se il percorso è troppo corto, non aggiorno (mantengo hysteresis_dir)
            #     pass

            # --- 2) Check rischio sul nuovo path (sempre in odom) ---
            #is_ok_new = check_risk(new_waypoints_odom, np.flipud(occ_risk_coll))
            risk_weight_cost = rospy.get_param("~cost_risk_weight", 2.0)

            # Vecchio segmento
            old_segment = [start_odom] + waypoints_odom[:max(1, ind+1)]

            cost_old = segment_cost_astarlike(old_segment, risk_costs, risk_weight=risk_weight_cost)
            cost_new = segment_cost_astarlike(new_waypoints_odom, risk_costs, risk_weight=risk_weight_cost)

            # ---- NUOVO: divergenza e soglia dinamica ----
            thr_min = rospy.get_param("~improve_thr_min", 0.0)
            thr_max = rospy.get_param("~improve_thr_max", 0.25)
            d0 = rospy.get_param("~path_div_d0", 0.15)     # m
            d1 = rospy.get_param("~path_div_d1", 1.0)      # m
            gamma = rospy.get_param("~path_div_gamma", 2.0)

            div_m = path_divergence_meters(old_segment, new_waypoints_odom, use_percentile=90)
            improve_thr = dynamic_improve_threshold(div_m, thr_min=thr_min, thr_max=thr_max, d0=d0, d1=d1, gamma=gamma)

            # rospy.loginfo("Cost old seg: %.3f | cost new seg: %.3f | div=%.2fm -> improve_thr=%.3f",
            #             cost_old, cost_new, div_m, improve_thr)

            accept_new = (cost_new <= (1.0 - improve_thr) * cost_old)

            # Se il robot è a più di 0.3m dal path corrente, accetta il nuovo path a prescindere dal costo
            if not accept_new:
                min_dist_to_current = float('inf')
                for wp in dist_check_wp:
                    d = math.hypot(wp.x - start_odom.x, wp.y - start_odom.y)
                    if d < min_dist_to_current:
                        min_dist_to_current = d
                dist_force_thr = rospy.get_param("~dist_force_accept", 0.3)
                if min_dist_to_current > dist_force_thr:
                    rospy.loginfo("Robot distante %.2fm dal path corrente (>%.2fm), forzo accettazione nuovo path.",
                                  min_dist_to_current, dist_force_thr)
                    accept_new = True

            if not accept_new:
                # rospy.loginfo("Nuovo path NON abbastanza migliore (<10%%). Tengo il vecchio.")
                # Usa l'ultimo risk path calcolato (se esiste), non il global originale
                keep_base = self.last_risk_path if (self.last_risk_path is not None and self.last_risk_path.poses) else req_path
                keep_msg = build_risk_path_from_robot(
                    start,
                    th_robot_q,
                    keep_base,
                    new_waypoints_map=None,
                    current_risk=robot_speed_risk
                )
                self._maybe_publish_path(keep_msg, force=self.new_global_received)
                self.new_global_received = False
                return

            # --- 3) Trasforma i waypoint del nuovo path in MAP ---
            new_waypoints_map = []
            for p in new_waypoints_odom:
                pose_odom = PoseStamped()
                pose_odom.header.frame_id = self.odom_frame
                pose_odom.pose.position = p
                pose_odom.pose.orientation = Quaternion(0, 0, 0, 1)

                pose_map = self.transform_pose(pose_odom, self.map_frame)
                if pose_map is None:
                    continue

                new_waypoints_map.append(pose_map.pose.position)

            if not new_waypoints_map:
                rospy.logwarn("Nessun nuovo waypoint trasformato in map, salto replanning.")
                return

            new_path_msg = build_risk_path_from_robot(
                start,              # posizione del robot in map
                th_robot_q,        # orientazione del robot in map
                req_path,           # global path originale
                new_waypoints_map,   # tratto ricalcolato in map
                current_risk=robot_speed_risk
            )
            self._maybe_publish_path(new_path_msg, force=True)
            self.new_global_received = False

            # rospy.loginfo("Total processing time: %.3f", time.time() - start_time1)


if __name__ == '__main__':
    try:
        node = RiskReplanningNode()
    except rospy.ROSInterruptException:
        pass
