import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from pj1_control.field_layout import START


def generate_launch_description():

    # =========================================================
    # 1. LOKASI PACKAGE
    # =========================================================

    desc_share = get_package_share_directory('pj1_description')
    gz_share = get_package_share_directory('pj1_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # File robot, world, dan konfigurasi RViz
    xacro_file = os.path.join(
        desc_share,
        'urdf',
        'pj1.urdf.xacro'
    )

    world = os.path.join(
        gz_share,
        'worlds',
        'pj1_world.sdf'
    )

    rviz_cfg = os.path.join(
        desc_share,
        'rviz',
        'pj1.rviz'
    )

    # =========================================================
    # 2. ARGUMEN PELUNCURAN
    # =========================================================

    autonomous = LaunchConfiguration('autonomous')
    use_rviz = LaunchConfiguration('rviz')
    use_camera_viewer = LaunchConfiguration('camera_viewer')

    sim = {
        'use_sim_time': True
    }

    # =========================================================
    # 3. DESKRIPSI ROBOT
    # =========================================================

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    # =========================================================
    # 4. DAFTAR NODE
    # =========================================================

    return LaunchDescription([

        # -----------------------------------------------------
        # Argumen
        # -----------------------------------------------------

        DeclareLaunchArgument(
            'autonomous',
            default_value='true',
            description='true = robot berjalan otomatis'
        ),

        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='true = membuka RViz'
        ),

        DeclareLaunchArgument(
            'camera_viewer',
            default_value='true',
            description='true = membuka jendela kamera'
        ),

        # -----------------------------------------------------
        # Gazebo membutuhkan lokasi resource robot
        # -----------------------------------------------------

        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.dirname(desc_share)
        ),

        # -----------------------------------------------------
        # Gazebo Sim
        # -----------------------------------------------------

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    ros_gz_sim,
                    'launch',
                    'gz_sim.launch.py'
                )
            ),
            launch_arguments={
                'gz_args': f'-r {world}',
                'on_exit_shutdown': 'true'
            }.items()
        ),

        # -----------------------------------------------------
        # Robot State Publisher
        # -----------------------------------------------------

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {
                    'robot_description': robot_description,
                    'use_sim_time': True
                }
            ]
        ),

        # -----------------------------------------------------
        # Spawn robot ke Gazebo
        # -----------------------------------------------------

        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_robot',
            output='screen',
            arguments=[
                '-topic',
                'robot_description',
                '-name',
                'pj1',
                '-x',
                str(START[0]),
                '-y',
                str(START[1]),
                '-z',
                '0.03',
                '-Y',
                str(START[2])
            ]
        ),

        # -----------------------------------------------------
        # ROS-Gazebo Bridge
        # -----------------------------------------------------

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            output='screen',

            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',

                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',

                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',

                '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',

                '/world/pj1_world/model/pj1/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
            ],

            remappings=[
                (
                    '/world/pj1_world/model/pj1/joint_state',
                    '/joint_states'
                )
            ],

            parameters=[sim]
        ),

        # -----------------------------------------------------
        # Encoder Odometry
        # -----------------------------------------------------

        Node(
            package='pj1_control',
            executable='encoder_odometry',
            name='encoder_odometry',
            output='screen',
            parameters=[sim]
        ),

        # -----------------------------------------------------
        # Vision Node
        # -----------------------------------------------------

        Node(
            package='pj1_control',
            executable='vision_node',
            name='vision_node',
            output='screen',
            parameters=[sim]
        ),

        # -----------------------------------------------------
        # Navigator
        # -----------------------------------------------------

        Node(
            package='pj1_control',
            executable='navigator',
            name='navigator',
            output='screen',
            parameters=[sim],
            condition=IfCondition(autonomous)
        ),

        # -----------------------------------------------------
        # RViz
        # Memuat konfigurasi pj1.rviz
        # -----------------------------------------------------

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            output='screen',
            arguments=[
                '-d',
                rviz_cfg
            ],
            parameters=[sim],
            condition=IfCondition(use_rviz)
        ),

        # -----------------------------------------------------
        # Camera Viewer
        # Jendela kamera tambahan
        # -----------------------------------------------------

        Node(
            package='rqt_image_view',
            executable='rqt_image_view',
            name='camera_viewer',
            output='screen',
            arguments=[
                '/camera/image_raw'
            ],
            condition=IfCondition(use_camera_viewer)
        ),

    ])
