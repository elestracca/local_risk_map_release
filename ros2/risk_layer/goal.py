#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import time
import csv
import math
from std_msgs.msg import Bool, Float32, Empty
from rclpy.qos import qos_profile_sensor_data


def get_quaternion_from_euler(roll, pitch, yaw):
    """
    Converte un angolo di eulero (in gradi) in quaternione per ROS 2.
    """
    roll = math.radians(roll)
    pitch = math.radians(pitch)
    yaw = math.radians(yaw)

    qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
    qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
    qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
    qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)

    return [qx, qy, qz, qw]


class NavigationEvaluator(Node):
    def __init__(self):
        super().__init__('nav_evaluator')

        self._action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        self.collision_sub = self.create_subscription(
            Bool,
            '/darko/collision_flag',
            self.collision_callback,
            qos_profile_sensor_data
        )

        self.area_sub = self.create_subscription(
            Bool,
            '/darko/area_flag',
            self.area_callback,
            qos_profile_sensor_data
        )

        # --- NEW: relative speed subscriber ---
        # Topic name: aggiorna se nel tuo setup si chiama diversamente
        self.relative_speed_sub = self.create_subscription(
            Float32,
            '/darko/relative_impact_speed_total',
            self.relative_speed_callback,
            qos_profile_sensor_data
        )
        self.last_relative_speed = 0.0

        # --- collision state ---
        self.in_collision = False
        self.total_collisions = 0
        self.goal_collisions = 0

        # --- area violation state (edge-trigger) ---
        self.in_area_violation = False
        self.total_area_violations = 0
        self.goal_area_violations = 0

        # --- abort counter ---
        self.total_aborts = 0
        self.goal_aborts = 0

        # --- goal handle + abort flag (per interrompere subito su collisione) ---
        self._current_goal_handle = None
        self._collision_abort_requested = False

        self._teleport_pub = self.create_publisher(PoseStamped, '/darko/teleport_cmd', 10)
        self._initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self._drift_reset_pub = self.create_publisher(Bool, '/darko/odom_noiser/reset', 10)
        self.goal_time_in_risk_area = 0.0
        self._risk_inside = False
        self._risk_enter_time = None
    # --- NEW: callback relative speed ---
    def relative_speed_callback(self, msg: Float32):
        self.last_relative_speed = float(msg.data)

    def collision_callback(self, msg: Bool):
        is_touching = msg.data

        # Rising edge: False -> True
        if is_touching and not self.in_collision:
            self.in_collision = True

            self.goal_collisions += 1
            self.total_collisions += 1

            self.get_logger().warn(
                f"Collisione! Goal: {self.goal_collisions} | Totale: {self.total_collisions} | "
                f"v_rel={self.last_relative_speed:.3f} m/s"
            )

            # Abort immediato del goal corrente
            self._collision_abort_requested = True

            if self._current_goal_handle is not None:
                try:
                    cancel_future = self._current_goal_handle.cancel_goal_async()
                    # best-effort: non bloccare troppo
                    rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=0.5)
                except Exception as e:
                    self.get_logger().warn(f"Cancel su collisione fallito (best-effort): {e}")

        elif (not is_touching) and self.in_collision:
            self.in_collision = False

    def area_callback(self, msg: Bool):
        is_in_area = msg.data
        now = time.time()

        # --- NEW: accumulate time in area (per-goal) ---
        # Rising edge: outside -> inside
        if is_in_area and not self._risk_inside:
            self._risk_inside = True
            self._risk_enter_time = now

        # Falling edge: inside -> outside  => accumulate
        elif (not is_in_area) and self._risk_inside:
            self._risk_inside = False
            if self._risk_enter_time is not None:
                self.goal_time_in_risk_area += (now - self._risk_enter_time)
            self._risk_enter_time = None

        # --- tua logica violazioni (edge-trigger) ---
        if is_in_area and not self.in_area_violation:
            self.in_area_violation = True
            self.goal_area_violations += 1
            self.total_area_violations += 1
            self.get_logger().warn(
                f"Violazione Risk Area! Goal: {self.goal_area_violations} | Totale: {self.total_area_violations}"
            )
        elif (not is_in_area) and self.in_area_violation:
            self.in_area_violation = False

    def _finalize_risk_time_for_goal(self):
        if self._risk_inside and self._risk_enter_time is not None:
            self.goal_time_in_risk_area += (time.time() - self._risk_enter_time)
        self._risk_inside = False
        self._risk_enter_time = None


    def reset_drift(self):
        self.get_logger().info("Reset odom drift")
        msg = Bool()
        msg.data = True
        self._drift_reset_pub.publish(msg)

    def teleport_robot(self, x, y, yaw_deg):
        self.get_logger().info(f"TELEPORT: Sposto il robot a x={x}, y={y}...")

        q = get_quaternion_from_euler(0, 0, yaw_deg)

        msg = PoseStamped()
        msg.header.frame_id = 'darko/map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.x = q[0]
        msg.pose.orientation.y = q[1]
        msg.pose.orientation.z = q[2]
        msg.pose.orientation.w = q[3]

        self._teleport_pub.publish(msg)

    def _spin_wait_future(self, future, timeout_sec=None, check_collision_abort=False, poll_dt=0.05):
        """
        Attende un future usando spin_once() così possiamo interrompere subito su collisione.
        Ritorna True se future completato, False se timeout o abort collisione.
        """
        start = time.time()
        while rclpy.ok():
            if future.done():
                return True

            if check_collision_abort and self._collision_abort_requested:
                return False

            if timeout_sec is not None and (time.time() - start) > timeout_sec:
                return False

            rclpy.spin_once(self, timeout_sec=poll_dt)

        return False

    def _cancel_current_goal(self, goal_handle):
        """
        Metodo di utilità per annullare il goal corrente in modo sicuro.
        """
        if goal_handle is not None:
            self.get_logger().info("Annullamento del goal in corso...")
            try:
                cancel_future = goal_handle.cancel_goal_async()
                # Attendiamo brevemente che l'annullamento venga elaborato
                rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=1.0)
            except Exception as e:
                self.get_logger().warn(f"Errore durante l'annullamento del goal: {e}")

    def send_goal(self, x, y, yaw_deg,
                  min_success_time_sec: float = 3.0,
                  max_resends: int = 2,
                  resend_sleep_sec: float = 0.3,
                  aborted_extra_retries: int = 4,
                  aborted_retry_sleep_sec: float = 0.3):
        """
        Invia il goal e attende il risultato.

        Comportamento:
        - collisione: abort immediato => ritorna "COLLISION_ABORTED"
        - ABORTED (senza collisione): riprova lo stesso goal per altri `aborted_extra_retries` tentativi
        - "SUCCESS sospetto": logica originale con max_resends
        """

        # Reset per questo goal
        self.goal_collisions = 0
        self.in_collision = False

        self.goal_area_violations = 0
        self.in_area_violation = False

        self.goal_aborts = 0

        self._collision_abort_requested = False
        self._current_goal_handle = None

        self._action_client.wait_for_server()
        self.goal_time_in_risk_area = 0.0
        self._risk_inside = False
        self._risk_enter_time = None

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'darko/map'
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0

        q = get_quaternion_from_euler(0, 0, yaw_deg)
        goal_msg.pose.pose.orientation.x = q[0]
        goal_msg.pose.pose.orientation.y = q[1]
        goal_msg.pose.pose.orientation.z = q[2]
        goal_msg.pose.pose.orientation.w = q[3]

        attempt = 0
        total_start = time.time()
        GLOBAL_TIMEOUT = 120.0  # Tempo massimo per l'intero goal
        start_time_goal = time.time()

        attempt = 0
        aborted_retry_count = 0

        while True:
            if (time.time() - start_time_goal) > GLOBAL_TIMEOUT:
                self.get_logger().error(f"TIMEOUT GLOBALE raggiunti {GLOBAL_TIMEOUT}s!")
                self._finalize_risk_time_for_goal()
                return "TIMEOUT_EXCEEDED", (time.time() - start_time_goal), self.goal_collisions, self.goal_area_violations, self.goal_aborts

            attempt += 1
            goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

            self.get_logger().info(
                f"Invio goal (tentativo {attempt}): x={x}, y={y}, yaw={yaw_deg}"
            )

            # --- snapshot speed at send time (optional) ---
            start_time = time.time()

            # 1) send goal async
            send_goal_future = self._action_client.send_goal_async(goal_msg)
            ok = self._spin_wait_future(send_goal_future, timeout_sec=10.0, check_collision_abort=True)

            if not ok:
                duration = time.time() - start_time
                if self._collision_abort_requested:
                    self._finalize_risk_time_for_goal()
                    return "COLLISION_ABORTED", duration, self.goal_collisions, self.goal_area_violations, self.goal_aborts
                return "SEND_TIMEOUT", duration, self.goal_collisions, self.goal_area_violations, self.goal_aborts

            goal_handle = send_goal_future.result()
            if not goal_handle or not goal_handle.accepted:
                self._finalize_risk_time_for_goal()
                return "REJECTED", 0.0, self.goal_collisions, self.goal_area_violations, self.goal_aborts

            self._current_goal_handle = goal_handle

            # 2) wait result async
            get_result_future = goal_handle.get_result_async()
            time_left = GLOBAL_TIMEOUT - (time.time() - start_time_goal)
            ok = self._spin_wait_future(get_result_future, timeout_sec=time_left, check_collision_abort=True)

            duration = time.time() - start_time_goal
            if not ok:
                if self._collision_abort_requested:
                    self._finalize_risk_time_for_goal()
                    return "COLLISION_ABORTED", duration, self.goal_collisions, self.goal_area_violations, self.goal_aborts

                self.get_logger().error("Timeout raggiunto durante l'esecuzione del task!")
                self._cancel_current_goal(goal_handle)
                self._finalize_risk_time_for_goal()
                return "TIMEOUT_EXCEEDED", duration, self.goal_collisions, self.goal_area_violations, self.goal_aborts

            result = get_result_future.result()
            status = result.status if result else None

            status_str = "UNKNOWN"
            if status == 4:
                status_str = "SUCCESS"
            elif status == 6:
                status_str = "ABORTED"
            elif status == 5:
                status_str = "CANCELED"

            self._current_goal_handle = None

            # --- retry extra solo per ABORTED (senza collisione) ---
            if status_str == "ABORTED":
                self.goal_aborts += 1
                self.total_aborts += 1
                if aborted_retry_count < aborted_extra_retries:
                    aborted_retry_count += 1
                    self.get_logger().warn(
                        f"Goal ABORTED (senza collisione). "
                        f"Riprovo stesso goal: retry {aborted_retry_count}/{aborted_extra_retries}. "
                        f"Aborts goal: {self.goal_aborts} | totale: {self.total_aborts}"
                    )
                    try:
                        cancel_future = goal_handle.cancel_goal_async()
                        rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=1.0)
                    except Exception:
                        pass
                    time.sleep(aborted_retry_sleep_sec)
                    continue
                self.get_logger().warn(
                    f"Goal ABORTED definitivamente dopo {aborted_extra_retries} retry. "
                    f"Aborts goal: {self.goal_aborts} | totale: {self.total_aborts}"
                )
                self._finalize_risk_time_for_goal()
                return "ABORTED", duration, self.goal_collisions, self.goal_area_violations, self.goal_aborts

            # tua logica "success sospetto" (come prima)
            if status_str == "SUCCESS" and duration < min_success_time_sec:
                self.get_logger().warn(
                    f"SUCCESS sospetto dopo {duration:.2f}s (<{min_success_time_sec:.2f}s). "
                    f"Reinvio il goal (tentativo {attempt}/{max_resends+1})."
                )

                try:
                    cancel_future = goal_handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=1.0)
                except Exception as e:
                    self.get_logger().warn(f"Cancel best-effort fallito: {e}")

                if attempt <= max_resends:
                    time.sleep(resend_sleep_sec)
                    continue

                total_duration = time.time() - total_start
                return "SUSPICIOUS_SUCCESS", total_duration, self.goal_collisions, self.goal_area_violations, self.goal_aborts

            return status_str, duration, self.goal_collisions, self.goal_area_violations, self.goal_aborts


def main(args=None):
    rclpy.init(args=args)
    node = NavigationEvaluator()

    N_ITERATIONS = 10

    goals = [
        (7.5, 7.0, 0),
        (-7.0, -6.5, 180),
        (7.5, -7.5, 0),
        (-5.5, 7.5, 90),
        (-6.5, -4.5, 180),
        (2.1, 1.0, 0.05)
    ]

    filename = "cluttered_risk_high.csv"

    with open(filename, mode='w', newline='') as file:
        writer = csv.writer(file)
        # --- NEW: aggiungo colonna RelativeSpeed ---
        writer.writerow(["Iteration", "Goal X", "Goal Y", "Goal Yaw", "Status", "Time (s)", "Collisions", "TotalCollisions", "AreaViolations", "Aborts", "TotalAborts", "TimeInRiskArea(s)", "RelativeSpeed(m/s)"])

        print(f"Inizio test: {N_ITERATIONS} iterazioni previste.")
        print("-" * 60)

        for i in range(N_ITERATIONS):
            print(f"\n >>> INIZIO ITERAZIONE {i+1} di {N_ITERATIONS} <<<\n")
            time.sleep(1.0)  # Piccola pausa tra le iterazioni
            node.reset_drift()

            for x, y, yaw in goals:
                time.sleep(1.0)

                print(f"[Iter {i+1}] Navigazione verso [{x}, {y}, {yaw}°]...")

                status, duration, collisions, area_violations, aborts = node.send_goal(x, y, yaw)

                print(f" -> Esito: {status}")
                print(f" -> Tempo: {duration:.2f} s")
                print(f" -> Collisioni (goal): {collisions} | Collisioni (totale): {node.total_collisions}")
                print(f" -> Violazioni Area: {area_violations}")
                print(f" -> Aborts (goal): {aborts} | Aborts (totale): {node.total_aborts}")
                print(f" -> v_rel (last): {node.last_relative_speed:.3f} m/s")
                print("-" * 30)

                # --- NEW: scrivo la v_rel SOLO se COLLISION_ABORTED, altrimenti vuoto ---
                rel_speed_cell = f"{node.last_relative_speed:.4f}" if status == "COLLISION_ABORTED" else ""

                time_in_risk_cell = f"{node.goal_time_in_risk_area:.3f}"

                writer.writerow([
                    i+1, x, y, yaw, status, f"{duration:.2f}",
                    collisions, node.total_collisions,
                    area_violations,
                    aborts, node.total_aborts,
                    time_in_risk_cell, rel_speed_cell
                ])                
                file.flush()

                # collisione/abort/timeout => teleport e vai al goal successivo
                if status in ["ABORTED", "CANCELED", "COLLISION_ABORTED", "TIMEOUT_EXCEEDED"]:
                    print("!!! FALLITO. Teleporto il robot alla posizione del goal per continuare...")
                    node.teleport_robot(x, y, yaw)
                    time.sleep(3.0)

    print("\nTEST COMPLETATO.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
