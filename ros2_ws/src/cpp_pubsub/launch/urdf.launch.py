from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    robot_description = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([
                FindPackageShare("cpp_pubsub"),
                "urdf",
                "robot.urdf.xacro"
            ])
        ]),
        value_type=str
    )


    # Publishes TF from URDF
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                "robot_description": robot_description
            }
        ]
    )


    # Opens Gazebo Harmonic
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py"
            ])
        ),
        launch_arguments={
           "gz_args": "-r /home/administrator/Desktop/test2.sdf"
        }.items()
    )

    rviz = Node(
    package="rviz2",
    executable="rviz2",
    name="rviz2",
    output="screen",
    arguments=[
        "-d",
        PathJoinSubstitution([
            FindPackageShare("cpp_pubsub"),
            "rviz",
            "robot.rviz"
        ])
    ]
)


    # Spawn robot into Gazebo
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name",
            "my_robot",
            "-topic",
            "robot_description"
        ],
        output="screen"
    )
 
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry",
            "/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model",
            "/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
          
             # Left camera
            "/camera/left/image_raw@sensor_msgs/msg/Image@gz.msgs.Image",
            "/camera/left/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo",

            # Right camera
            "/camera/right/image_raw@sensor_msgs/msg/Image@gz.msgs.Image",
            "/camera/right/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo",
        ],
        parameters=[{
            'lazy': False,
        }],
        output="screen"
    )



    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
        rviz
    ])