from launch import LaunchDescription
from launch_ros.actions import Node




def generate_launch_description():
    ld = LaunchDescription()

    talker_node = Node(
        package="cpp_pubsub",
        executable="odom_data",
    )
    ld.add_action(talker_node)
    return ld
