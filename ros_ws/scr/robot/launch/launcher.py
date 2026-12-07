from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = False

    return LaunchDescription([
        Node(
            package="robot",
            executable="odomEnc",
            name="odomEnc",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        # Node(
        #     package="robot",
        #     executable="radioPose",
        #     name="radioPose",
        #     output="screen",
        # ),
        Node(
            package="robot",
            executable="laserMap",
            name="laserMap",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
    ])