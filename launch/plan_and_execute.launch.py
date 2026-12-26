"""Bring up the arm on a mock system, MoveIt 2 over it, and one plan-and-execute run.

The order matters and is not a guess: the joint state broadcaster has to be publishing before the
trajectory controller can be activated, and both have to be active before move_group will execute
anything, so the spawners are chained and move_group starts after them. The demo node starts last and
waits for a current state of its own rather than assuming one.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def load_yaml(path):
    with open(path, "r") as handle:
        return yaml.safe_load(handle)


def generate_launch_description():
    share = get_package_share_directory("arm6_moveit")
    xacro_file = os.path.join(share, "urdf", "arm6.urdf.xacro")
    srdf_file = os.path.join(share, "srdf", "arm6.srdf")

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", xacro_file]), value_type=str)
    with open(srdf_file, "r") as handle:
        semantic = handle.read()

    kinematics_file = os.path.join(share, "config", "kinematics.yaml")
    joint_limits_file = os.path.join(share, "config", "joint_limits.yaml")
    controllers_file = os.path.join(share, "config", "ros2_controllers.yaml")
    moveit_controllers_file = os.path.join(share, "config", "moveit_controllers.yaml")
    kinematics = load_yaml(kinematics_file)
    joint_limits = load_yaml(joint_limits_file)
    # move_group's controller description is a plain parameter tree, not a node-scoped YAML file: as a
    # file rcl refused it with "Cannot have a value before ros__parameters", so it goes in as a dict
    moveit_controllers = load_yaml(moveit_controllers_file)

    planning = {
        "default_planning_pipeline": "ompl",
        "planning_pipelines": ["ompl"],
        "ompl": {
            # Jazzy's move_group reads planning_plugins (an array); the singular planning_plugin is
            # what the older examples carry and it is kept so the file says both
            "planning_plugins": ["ompl_interface/OMPLPlanner"],
            "planning_plugin": "ompl_interface/OMPLPlanner",
            # a list, not a space-joined string: Jazzy's move_group declares this as a string array and
            # threw "expected [string_array] got [string]" on the joined form
            # the names Jazzy actually declares; the older list (default_planner_request_adapters/...)
            # is what move_group refused with "does not exist. Declared types are ..."
            "request_adapters": [
                "default_planning_request_adapters/ValidateWorkspaceBounds",
                "default_planning_request_adapters/CheckStartStateBounds",
                "default_planning_request_adapters/CheckStartStateCollision",
                "default_planning_request_adapters/CheckForStackedConstraints",
                "default_planning_request_adapters/ResolveConstraintFrames",
            ],
            # without this the plan comes back with every point stamped 0.0 and the trajectory
            # controller refuses it: "Time between points 0 and 1 is not strictly increasing"
            "response_adapters": [
                "default_planning_response_adapters/AddTimeOptimalParameterization",
            ],
            "start_state_max_bounds_error": 0.1,
        },
    }

    # the kinematics file is keyed by group name, so it goes under robot_description_kinematics;
    # passing it bare set a parameter called "arm" at the root and move_group said so: "No kinematics
    # plugins defined. Fill and load kinematics.yaml!"
    moveit_parameters = [{"robot_description": robot_description},
                         {"robot_description_semantic": semantic},
                         {"robot_description_kinematics": kinematics},
                         {"robot_description_planning": joint_limits},
                         moveit_controllers, planning]
    demo_parameters = [{"robot_description": robot_description},
                       {"robot_description_semantic": semantic},
                       {"robot_description_kinematics": kinematics},
                       {"group": "arm", "target_offset_x": 0.05,
                                    "target_offset_z": -0.03, "planning_time": 5.0,
                                    "tolerance_mm": 5.0, "tolerance_deg": 2.0}]

    robot_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        output="screen", parameters=[{"robot_description": robot_description}])

    control = Node(
        package="controller_manager", executable="ros2_control_node", output="screen",
        parameters=[{"robot_description": robot_description}, controllers_file])

    spawn_jsb = Node(
        package="controller_manager", executable="spawner", output="screen",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"])
    spawn_jtc = Node(
        package="controller_manager", executable="spawner", output="screen",
        arguments=["joint_trajectory_controller", "--controller-manager", "/controller_manager"])

    move_group = Node(
        package="moveit_ros_move_group", executable="move_group", output="screen",
        parameters=moveit_parameters)

    demo = Node(
        package="arm6_moveit", executable="plan_and_execute", output="screen",
        parameters=demo_parameters)

    after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=spawn_jsb, on_exit=[spawn_jtc]))
    # three seconds after the trajectory controller is spawned, which is long enough for the controller
    # manager to have activated it; the demo node waits for its own current state in any case
    after_jtc = RegisterEventHandler(
        OnProcessExit(target_action=spawn_jtc,
                      on_exit=[TimerAction(period=3.0, actions=[move_group, demo])]))

    return LaunchDescription([
        DeclareLaunchArgument("unused", default_value="nothing"),
        robot_state_publisher, control, spawn_jsb, after_jsb, after_jtc,
    ])
