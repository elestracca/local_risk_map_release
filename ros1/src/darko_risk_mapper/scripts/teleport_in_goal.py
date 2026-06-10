#!/usr/bin/env python
# DA ESEGUIRE IN AMBIENTE ROS1

import rospy
import time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from gazebo_msgs.srv import SetModelState
from gazebo_msgs.msg import ModelState

class GazeboAmclManager:
    def __init__(self):
        rospy.init_node('gazebo_amcl_manager')
        
        self.robot_name = 'darko'
        self.map_frame = 'darko/map' # Solitamente in ROS1 è 'map', verifica se usi namespace
        
        # Publisher locale per AMCL (ROS1 -> ROS1, zero latenza)
        self.amcl_pub = rospy.Publisher('/darko/initialpose', PoseWithCovarianceStamped, queue_size=10)
        
        # Subscriber che ascolta il comando da ROS2 (via Bridge)
        rospy.Subscriber('/darko/teleport_cmd', PoseStamped, self.callback)
        
        rospy.loginfo("--- MANAGER AVVIATO ---")
        rospy.loginfo("Pronto a gestire Reset Gazebo + AMCL in sequenza.")

    def callback(self, msg):
        rospy.loginfo(f"RICEVUTO COMANDO RESET: X={msg.pose.position.x:.2f}, Y={msg.pose.position.y:.2f}")

        # --- FASE 1: GAZEBO (Spostamento Fisico) ---
        state_msg = ModelState()
        state_msg.model_name = self.robot_name
        state_msg.pose = msg.pose
        state_msg.pose.position.z = 0.05 # Alziamo un pelo
        
        # RESET VELOCITÀ (Fondamentale per fermare l'inerzia)
        state_msg.twist.linear.x = 0.0
        state_msg.twist.linear.y = 0.0
        state_msg.twist.angular.z = 0.0
        state_msg.reference_frame = 'world'

        try:
            rospy.wait_for_service('/gazebo/set_model_state', timeout=2.0)
            srv = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
            resp = srv(state_msg)
            if not resp.success:
                rospy.logwarn(f"Gazebo ha rifiutato lo spostamento: {resp.status_message}")
                return
        except Exception as e:
            rospy.logerr(f"Errore critico servizio Gazebo: {e}")
            return

        rospy.loginfo("1. Gazebo spostato. Attendo assestamento fisico...")

        # --- FASE 2: ATTESA (Cruciale) ---
        # Diamo tempo al robot di toccare terra e al laser di aggiornarsi
        # Se AMCL legge il laser mentre il robot è in volo, la localizzazione fallisce.
        rospy.sleep(1.0)

        # --- FASE 3: AMCL (Reset Localizzazione) ---
        amcl_msg = PoseWithCovarianceStamped()
        
        # TRUCCO DEL TIMESTAMP:
        # Usiamo Time(0) per dire "trasformata più recente possibile".
        # Questo risolve i problemi di drift tra odom e map.
        amcl_msg.header.stamp = rospy.Time(0) 
        amcl_msg.header.frame_id = self.map_frame
        
        amcl_msg.pose.pose = msg.pose
        amcl_msg.pose.pose.position.z = 0.0 # AMCL vuole Z=0
        
        # Matrice di Covarianza "Standard" (Simula il click su RViz)
        # Dice ad AMCL: "Sono qui, con una incertezza di circa 0.5m"
        # Se metti tutto a 0, AMCL potrebbe bloccarsi (filter collapse).
        cov = [0.0] * 36
        cov[0] = 0.25  # X variance
        cov[7] = 0.25  # Y variance
        cov[35] = 0.06 # Yaw variance
        amcl_msg.pose.covariance = cov

        # Pubblichiamo più volte per sicurezza
        for _ in range(3):
            self.amcl_pub.publish(amcl_msg)
            rospy.sleep(0.1)
            
        rospy.loginfo("2. InitialPose inviato ad AMCL (localmente). Reset completato.")

if __name__ == '__main__':
    try:
        GazeboAmclManager()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass