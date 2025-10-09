from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    urdf_xacro = PathJoinSubstitution([
        get_package_share_directory('ur20_display'),
        'urdf', 'ur20_with_gripper.urdf.xacro'
    ])

    robot_description = Command(['xacro ', urdf_xacro])

    joint_names = ['shoulder_pan_joint','shoulder_lift_joint','elbow_joint',
                   'wrist_1_joint','wrist_2_joint','wrist_3_joint']
    joint_positions = [0.0, -1.57, 1.57, 0.0, 0.0, 0.0]

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}]
    )

    ur_node = Node(
        package='ur20_display',
        executable='ur20_state_node',
        output='screen',
        parameters=[{
            'joint_names': joint_names,
            'joint_positions': joint_positions,
            'bonus_enable': True,  
            'traj_period': 10.0,
            'traj_rate_hz': 100 
        }],
    )

    rviz_cfg = PathJoinSubstitution([
        get_package_share_directory('ur20_display'),
        'config', 'ur20_display.rviz'
    ])
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        output='screen'
    )

    return LaunchDescription([rsp, ur_node, rviz])
