RISK PLANNER
Update to 28/04/2023

The risk planner is a service called by the global planner smp_iliad_global_planner. It takes as input a nav_msgs/Path Message and returns a nav_msgs/Path Message and a bool to indicate success.

Files:
- risk_anytime_test.py : Light version, currently on the robot.
- risk_anytime_complete_2704.py : Complete version, works well only in simulation.
- serv_client_test.py : Service client and PID to test the planner. 

To test the service on its own, you can use serv_client_test.py node. This will require to launch also:

- Merge laser topic: darko_merge.launch in darko_risk_mapper/launch/
- Detection active: detection_and_tracking.launch in darko_detection_and_tracking/launch
- localisation map: in darko_risk_mapper/maps/localization/  folder
- occupancy grid map in /robot/map topic
- robot pose: /robot/mcl_pose_estimate
- darko_risk_mapper: roslaunch darko_risk_mapper darko_risk_map.launch 

The risk planner is a service called by smp_iliad_global_planner. It takes as input a nav_msgs/Path Message, and returns a nav_msgs/Path Message and a bool to indicate success.

Files:
- risk_anytime_test.py : Light version, currently on the robot.
- risk_anytime_complete_2704.py : Complete version, works well only in simulation.
- serv_client_test.py : Service client and PID to the test the planner. 

To test the service on its own, you can use serv_client_test.py node. This will require to launch also:
collision priority: roslaunch darko_risk_mapper darko_collision_priority.launch

Then: rosrun darko_risk_planner serv_client_test.py
      rosrun darko_risk_planner risk_anytime_test.py or rosrun darko_risk_planner risk_anytime_complete_2704.py
      
Node parameters:
- "global_frame": map frame, default robot_map
- "map_topic": map topic, default /robot/map
- "odom_topic":  default /robot/robotnik_base_control/odom
- "header_frame": default /darko/map
- "localization_risk_map_topic": default /robot/localization_map"
- "collision_risk_map_topic": default /robot7collision_risk_map
- "obstacles_topic" default /robot/objects_tracked  (detection_and_tracking)
- "pose_topic" default /robot/mcl_pose_estimate"
- "local_map_dim" default="4.0"   local map dimention (in m), it is only one side. with 4 m the full local map is 8x8
- "local_map_res" default="0.1"   local map resolution

This node has as output:
- risk replanning (for visualization): /robot/risk_path
- service response
