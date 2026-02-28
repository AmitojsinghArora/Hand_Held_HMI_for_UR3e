from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.actions import ExecuteProcess
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    container = ComposableNodeContainer(
        name="moveit_servo_demo_container",
        namespace="/",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[
            ComposableNode(
                package="joy",
                plugin="joy::Joy",
                name="joy_node",
            ),
            ComposableNode(
                package="moveit_servo",
                plugin="moveit_servo::JoyToServoPub",
                name="controller_to_servo_node",
            ),
            
        ],
    )
    configure_fv_controller =  ExecuteProcess(
        cmd=[
            [
            'ros2 control load_controller forward_velocity_controller --set-state inactive && '
            'ros2 control switch_controllers --activate forward_velocity_controller --deactivate joint_trajectory_controller',
            ]
        ],
        shell=True,
    )
    return LaunchDescription(
        [
            container,
            configure_fv_controller, 
        ]
    )
