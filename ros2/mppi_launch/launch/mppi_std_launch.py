from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
import os
from ament_index_python.packages import get_package_share_directory
import rclpy
from tf2_ros import Buffer, TransformListener
import time

def wait_for_tf(context, node_name='controller_server', timeout=5.0):
    """
    Funzione che aspetta che almeno un TF sia disponibile.
    """
    rclpy.init(args=None)
    node = rclpy.create_node('tf_waiter')
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)

    start_time = time.time()
    got_tf = True
    rclpy.spin_once(node, timeout_sec=0.1)  # Permette al listener di inizializzarsi
    while (time.time() - start_time) < timeout:
        try:
            # prova a leggere trasformata odom -> base_link
            tf_buffer.lookup_transform('/darko/base_link', '/darko/odom', rclpy.Time(0))
            got_tf = True
            break
        except Exception:
            time.sleep(0.1)

    node.destroy_node()
    rclpy.shutdown()
    return got_tf

def delayed_controller(context, *args, **kwargs):
    """
    Azione che crea il nodo controller_server solo dopo che il TF è pronto.
    """
    if wait_for_tf(context):
        # Nodo controller_server (con MPPI)
        mppi_params_file = '/home/elena/ros2_humble/src/ros2/mppi_launch/config/mppi_params_std.yaml'
        # mppi_params_file = '/home/elena/ros2_humble/src/ros2/mppi_launch/config/mppi_params_ros.yaml'

        configured_params = RewrittenYaml(
            source_file=mppi_params_file,
            param_rewrites={},
            root_key='',
            convert_types=True
        )
        log_level = LaunchConfiguration('log_level')
        remappings = [('/cmd_vel', '/nominal_cmd_vel'), ('/plan','/robot/risk_path')]
        # remappings = [('/cmd_vel', '/nominal_cmd_vel'), ('/plan','/darko/move_base/GlobalPlanner/plan')]


        controller_server_node = Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            respawn=False,
            respawn_delay=0.1,
            parameters=[configured_params, {'use_sim_time': True}],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        )

        remappings_bt_nav = [
            ('/cmd_vel', '/nominal_cmd_vel'),
            # ('plan', '/darko/move_base/GlobalPlanner/plan')  # Assicurati che il BT nav usi lo stesso topic del piano
            ('/plan', '/robot/risk_path')  # Assicurati che il BT nav usi lo stesso topic del piano
        ]
        
        bt_navigator_share_dir = get_package_share_directory('nav2_bt_navigator')
        
        # Costruisci il percorso completo al file XML corretto
        bt_xml_filename = os.path.join(
            bt_navigator_share_dir,
            'behavior_trees',
            'navigate_to_pose_w_replanning_and_recovery.xml'
        )

        behavior_server_node = Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_params, {'use_sim_time': True}],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=[('/cmd_vel', '/nominal_cmd_vel')],
        )

        bt_navigator_node = Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[
                configured_params, 
                {
                    'use_sim_time': True,
                    'bt_xml_filename': bt_xml_filename  # <<< MODIFICA AGGIUNTA QUI
                }
            ],
            remappings=remappings_bt_nav
        )

        
        # Questo è il nodo Python che implementa l'action server fittizio.
        plan_adapter_node = Node(
            package='mppi_launch',
            executable='plan_adapter_node',
            name='ros1_plan_adapter',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                # 'path_topic': '/darko/move_base/GlobalPlanner/plan',
                'path_topic': '/robot/risk_path',  # <<< MODIFICA AGGIUNTA QUI
            }],
        )

        # <<< MODIFICA 4: Aggiornato il Lifecycle Manager >>>
        lifecycle_manager_node = Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': [
                    'controller_server',
                    'behavior_server',
                    'bt_navigator'  # <<< DEVE GESTIRE ANCHE IL BT NAVIGATOR
                ]
            }]
        )
        
        # <<< MODIFICA 5: Restituisce tutti i nodi necessari >>>
        return [controller_server_node, bt_navigator_node, lifecycle_manager_node, plan_adapter_node, behavior_server_node]

def generate_launch_description():
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Logging level'
    )

    ld = LaunchDescription()
    ld.add_action(log_level_arg)
    ld.add_action(TimerAction(
        period=2.0,
        actions=[OpaqueFunction(function=delayed_controller)]
    ))

    return ld

