"""Second RViz with the MoveIt HandEyeCalibration panel preset for the AR4 + Astra (eye-to-hand,
ChArUco 7x5 on the flange). Run it next to a running demo.launch.py; it opens no robot port."""
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def xacro(pkg, *path, args=""):
    return ParameterValue(Command([PathJoinSubstitution([FindExecutable(name="xacro")]), " ",
                                   PathJoinSubstitution([FindPackageShare(pkg), *path]), " ", args]),
                          value_type=str)


def generate_launch_description():
    share = get_package_share_directory("annin_ar4_moveit_config")
    with open(os.path.join(share, "config", "kinematics.yaml"), encoding="utf-8") as f:
        kinematics = yaml.safe_load(f)
    return LaunchDescription([Node(
        package="rviz2", executable="rviz2", name="rviz_handeye", output="log",
        arguments=["-d", os.path.join(share, "rviz", "handeye.rviz")],
        parameters=[{
            # same model as demo.launch.py; the ros2_control backend tag is unused by RViz
            "robot_description": xacro("ar4_hardware", "urdf", "ar4_mks.urdf.xacro", args="ar_model:=mk3"),
            "robot_description_semantic": xacro("annin_ar4_moveit_config", "srdf", "ar.srdf.xacro",
                                                args="name:=ar4 tf_prefix:="),
            "robot_description_kinematics": kinematics,
        }])])
