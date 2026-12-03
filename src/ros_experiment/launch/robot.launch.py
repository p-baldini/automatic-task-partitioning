"""Launches the nodes of one physical robot: the Thymio driver, plus its gossip, policy and evaluation nodes.

Usage: ros2 launch ros_experiment robot.launch.py robot_id:=0 [port:=/dev/ttyACM0]
The namespace is thymio_<robot_id>, as in simulation. The launch ends when the driver exits (e.g., Thymio unplugged).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    robot_id = int(LaunchConfiguration("robot_id").perform(context))
    node = lambda package, executable, **params: Node(package=package, executable=executable, output="screen",
                                                      namespace=f"thymio_{robot_id}", parameters=[params])
    driver = node("ros_thymio_driver", "driver", robot_id=robot_id, port=LaunchConfiguration("port"))
    return [
        driver,
        node("ros_gossip", "gossip"),
        node("ros_policy_rust", "policy"),
        node("ros_evaluation", "evaluation"),
        RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=[Shutdown()])),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("robot_id", default_value="0"),
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        OpaqueFunction(function=launch_setup),
    ])
