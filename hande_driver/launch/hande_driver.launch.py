"""Robotiq Hand-E のドライバ。params_file に相手の IP と測った値を書いたファイルを渡す（既定のファイルは無い）。

    ros2 launch hande_driver hande_driver.launch.py params_file:=/path/to/hande.yaml

実機につながるので、人の明示の指示なしに走らせない（AGENTS.md「安全」）。

SROS2 が要る：ROS_SECURITY_ENABLE=true・ROS_SECURITY_STRATEGY=Enforce・ROS_SECURITY_KEYSTORE（enclave
/hande_driver を含む）。ノードは enclave /hande_driver で立つ（ここで --enclave を渡す）。無ければ起動しない。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    params_file = LaunchConfiguration("params_file")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                description="相手の IP と測った値を書いたパラメータファイル（必須。既定値は無い）",
            ),
            Node(
                package="hande_driver",
                executable="hande_driver",
                name="hande_driver",
                output="screen",
                parameters=[params_file],
                ros_arguments=["--enclave", "/hande_driver"],
            ),
        ]
    )
