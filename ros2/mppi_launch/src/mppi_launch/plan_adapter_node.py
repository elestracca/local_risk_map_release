#!/usr/bin/env python3

import rclpy
import time
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped # Importa PoseStamped
from nav2_msgs.action import ComputePathToPose

import threading

class Ros1PlanAdapter(Node):
    
    def __init__(self):
        super().__init__('ros1_plan_adapter')
        
        self._path_lock = threading.Lock()
        self._latest_path = None
        self._path_event = threading.Event()

        self._last_goal = None      # PoseStamped dell'ultimo goal servito
        self._same_goal_count = 0   # Count identical consecutive goals
        self._goal_lock = threading.Lock()
        self._last_path_time = 0.0
        
        self._active_goal_handle = None # Track active goal
        self._active_goal_lock = threading.Lock() # Lock for the handle
        
        # === 1. PUBLISHER SUL GOAL DI ROS1 ===
        # Questo invierà il goal al bridge (che lo inoltrerà a ROS1)
        self.goal_publisher = self.create_publisher(
            PoseStamped,
            '/darko/move_base_simple/goal', # Il topic che sappiamo funzionare!
            10)
        
        # === 2. SUBSCRIBER AL PIANO DI ROS1 ===
        self.declare_parameter('path_topic', '/robot/risk_path')
        self.path_topic_name = self.get_parameter('path_topic').get_parameter_value().string_value
        self.get_logger().info(f"Subscribing to path topic: {self.path_topic_name}")
        self.path_subscriber = self.create_subscription(
            Path,
            self.path_topic_name,
            self.path_callback,
            qos_profile_sensor_data) # QoS affidabile
        print("qui1")
        # === 3. ACTION SERVER PER IL BT DI NAV2 ===
        self.action_server = ActionServer(
            self,
            ComputePathToPose,
            'compute_path_to_pose',
            self.execute_callback)
        
        # self.get_logger().info("Adattatore Piano ROS1 (v2 - con Goal Publisher) avviato.")

    def _same_goal(self, a: PoseStamped, b: PoseStamped,
                   pos_tol: float = 0.02) -> bool:
        """True se i due goal sono praticamente uguali (stesso frame, stessa posizione)."""
        if a is None or b is None:
            return False

        if a.header.frame_id != b.header.frame_id:
            return False

        dx = a.pose.position.x - b.pose.position.x
        dy = a.pose.position.y - b.pose.position.y
        return (dx*dx + dy*dy) <= (pos_tol * pos_tol)

    def path_callback(self, msg):
        with self._path_lock:
            self._latest_path = msg
            self._last_path_time = self.get_clock().now().nanoseconds / 1e9 # Salva il tempo di arrivo
        self._path_event.set()
        # self.get_logger().info("Nuovo piano ricevuto da ROS1.") # Commented out to reduce CPU usage

    def execute_callback(self, goal_handle):
        # self.get_logger().info("Richiesta 'ComputePathToPose' ricevuta...")
        
        # --- GESTIONE PREEMPTION ---
        with self._active_goal_lock:
            # Mi registro come goal attivo. Qualsiasi altro thread che sta girando
            # si accorgerà di non essere più quello attivo e terminerà.
            self._active_goal_handle = goal_handle

        start_request_time = self.get_clock().now().nanoseconds / 1e9
        result = ComputePathToPose.Result()

        goal_pose_stamped = goal_handle.request.goal
        goal_pose_stamped.header.frame_id = "darko/map"

        # --- DEDUPLICAZIONE GOAL ---
        should_publish = True
        is_cached_path_valid = False

        with self._goal_lock:
             if self._same_goal(self._last_goal, goal_pose_stamped):
                 self._same_goal_count += 1
             else:
                 self._same_goal_count = 0
                 self._last_goal = goal_pose_stamped
             
             # Se è lo stesso goal per più di 3 volte, smetto di chiedere a move_base
             if self._same_goal_count > 3:
                 should_publish = False
                 # self.get_logger().info(f"Goal inviato {self._same_goal_count} volte. Riuso path in cache.")
        
        # --- RESET EVENT (Solo se devo aspettare un nuovo path) ---
        if should_publish:
            with self._path_lock:
                # self._latest_path = None # NON RESETTARE IL PATH! Ci serve per la cache.
                self._path_event.clear()
        else:
             # Se non pubblico, controllo subito se ho un path valido in cache
             with self._path_lock:
                 if self._latest_path:
                      result.path = self._latest_path
                      goal_handle.succeed()
                      return result
                 else:
                      # Se non ho un path in cache (strano), lo forzo a ripubblicare
                      should_publish = True
                      self._path_event.clear()

        # --- PUBBLICA GOAL (Solo se necessario) ---
        if should_publish:
            self.goal_publisher.publish(goal_pose_stamped)

        # --- LOOP DI ATTESA CON FILTRO TEMPORALE ---
        # Tutte le scadenze (timeout totale e tempo minimo) sono in TEMPO SIMULATO,
        # lette dal clock del nodo (use_sim_time=True -> /clock). L'unico uso di
        # tempo reale è il timeout di _path_event.wait(): NON è una scadenza
        # semantica, ma solo una granularità di risveglio/yield che evita il
        # busy-spin e permette di svegliarsi appena arriva un nuovo piano.
        timeout_sec = 10.0   # secondi SIMULATI: tempo massimo dato a move_base
        min_wait_time = 0.5  # secondi SIMULATI: non accettare nulla prima di mezzo secondo

        end_time = start_request_time + timeout_sec

        while (self.get_clock().now().nanoseconds / 1e9) < end_time:
            # --- CHECK PREEMPTION ---
            with self._active_goal_lock:
                if self._active_goal_handle != goal_handle:
                    self.get_logger().warn("Goal PREEMPTED da una nuova richiesta!")
                    goal_handle.abort()
                    return result

            # Risveglio appena arriva un piano (o dopo 0.1 s reali di yield).
            self._path_event.wait(timeout=0.1)

            with self._path_lock:
                # Serve un piano valido in cache per poter decidere.
                if not (self._latest_path and len(self._latest_path.poses) > 0):
                    self._path_event.clear()
                    continue

                # CONTROLLO 1: il piano deve essere arrivato DOPO la richiesta
                # (confronto in tempo simulato: _last_path_time viene dal clock del nodo).
                if should_publish and self._last_path_time < start_request_time:
                    self.get_logger().warn("Ricevuto piano VECCHIO, lo ignoro...")
                    self._path_event.clear()
                    continue

                # CONTROLLO 2: tempo minimo, misurato in TEMPO SIMULATO.
                # Piano fresco ma troppo presto: non lo accetto ancora, azzero
                # l'evento e rivaluto al giro dopo. Il piano resta in cache
                # (_latest_path non viene cancellato), quindi verrà accettato appena
                # il tempo simulato supera min_wait_time, anche senza nuovi piani.
                elapsed = (self.get_clock().now().nanoseconds / 1e9) - start_request_time
                if should_publish and elapsed < min_wait_time:
                    # self.get_logger().warn(f"Piano ricevuto troppo presto ({elapsed:.2f}s), aspetto ancora...")
                    self._path_event.clear()
                    continue

                # Se passa i controlli, è un piano valido
                result.path = self._latest_path
                goal_handle.succeed()
                # self.get_logger().info(f"Piano valido accettato dopo {elapsed:.2f}s")
                return result

        # Se esce dal loop senza aver ritornato
        with self._active_goal_lock:
             if self._active_goal_handle == goal_handle:
                 self.get_logger().error("Timeout o nessun piano valido ricevuto.")
                 goal_handle.abort()
             else:
                 self.get_logger().warn("Timeout su goal PREEMPTED (già gestito).")
        
        return result


def main(args=None):
    rclpy.init(args=args)
    node = Ros1PlanAdapter()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()