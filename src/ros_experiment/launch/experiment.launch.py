"""Launches ARGoS plus the gossip, policy, evaluation and odometry nodes of every robot.

Usage: ros2 launch ros_experiment experiment.launch.py [n_robots:=10] [arena:=/path/to/arena.argos]
The number of robots must match the quantity of Thymios in the arena file (namespaces are thymio_0 ... thymio_N-1).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = [("ros_gossip", "gossip"), ("ros_policy_rust", "policy"), ("ros_evaluation", "evaluation"),
         ("ros_odometry", "odometry")]  # (package, executable) of each robot


def _launch_setup(context, *args, **kwargs):
    n_robots = int(LaunchConfiguration("n_robots").perform(context))
    argos = ExecuteProcess(cmd=["argos3", "-c", LaunchConfiguration("arena")], output="screen")
    actions = [argos]
    # Positions tracked by ros_odometry for the other nodes (each registers and reads them by name)
    parameters = {"ros_odometry": [{"positions": ["nest"]}]}
    # Every node follows the simulation time, which the ARGoS loop functions publish on /clock
    sim_time = {"use_sim_time": True}
    for i in range(n_robots):
        for package, executable in NODES:
            actions.append(Node(package=package, executable=executable, namespace=f"thymio_{i}",
                                output="screen", parameters=[sim_time, *parameters.get(package, [])]))
    # The experiment ends when ARGoS exits
    actions.append(RegisterEventHandler(OnProcessExit(target_action=argos, on_exit=[Shutdown()])))
    return actions


def generate_launch_description() -> LaunchDescription:
    root = os.environ.get("PIXI_PROJECT_ROOT", os.getcwd())
    return LaunchDescription([
        DeclareLaunchArgument("n_robots", default_value="10"),
        DeclareLaunchArgument("arena", default_value=os.path.join(root, "exp", "arena.argos")),
        OpaqueFunction(function=_launch_setup),
    ])
