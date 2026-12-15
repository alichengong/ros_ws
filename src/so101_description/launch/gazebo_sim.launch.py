import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_so101 = FindPackageShare('so101_description')
    pkg_ros_gz_sim = FindPackageShare('ros_gz_sim')

    controllers_yaml = PathJoinSubstitution([
      FindPackageShare('so101_description'), 'config', 'so101_controllers.yaml'
    ])

    # 1. XACRO 解析
    xacro_file = PathJoinSubstitution([
        pkg_so101, 'urdf', 'lerobot', 'so101', 'so101.urdf.xacro'
    ])
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file,
        ' gz_ros2_control_parameters_file:=', controllers_yaml]),
        value_type=str
    )

    # 2. Gazebo
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': 'empty.sdf -r', 'use_sim_time': 'true'}.items()
    )

    # 3. robot_state_publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen'
    )

    # 4. 生成机器人
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'so101', '-z', '0.1'],
        output='screen'
    )

    # 5. 时钟桥接（Gazebo -> ROS）
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock@gz.msgs.Clock',
        ],
        output='screen'
    )

    # 6. 控制器：joint_state_broadcaster（等 create 退出后启动）
    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster', 
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '0',
            '--switch-timeout', '30'
        ],
        output='screen'
    )

    # 7. 控制器：arm_controller（等 joint_state_broadcaster 退出后启动）
    load_arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller', 
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '0',
            '--switch-timeout', '30'
        ],
        output='screen'
    )

    # 关键：用事件处理器控制启动顺序
    return LaunchDescription([
        gz_sim,
        robot_state_publisher,
        clock_bridge,
        spawn_robot,
        # create 节点退出后，才加载 joint_state_broadcaster
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_robot,
                on_exit=[load_joint_state_broadcaster],
            )
        ),
        # joint_state_broadcaster 加载后，再加载 arm_controller
        RegisterEventHandler(
            OnProcessExit(
                target_action=load_joint_state_broadcaster,
                on_exit=[load_arm_controller],
            )
        )
    ])