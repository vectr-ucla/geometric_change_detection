import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    current_pkg = FindPackageShare('change_detection')
    change_yaml_path = PathJoinSubstitution([current_pkg, 'cfg', 'change.yaml'])
    ground_yaml_path = PathJoinSubstitution([current_pkg, 'cfg', 'ground.yaml'])
    manager_yaml_path = PathJoinSubstitution([current_pkg, 'cfg', 'manager.yaml'])
    rviz_config_path = PathJoinSubstitution([current_pkg, 'launch', 'change.rviz'])

    return LaunchDescription([
        DeclareLaunchArgument('change_namespace', default_value='change_detector', description='Change Detector Node Namespace'),
        DeclareLaunchArgument('pose_topic', default_value='/dliom/odom_node/optmap_pose', description='Pose Topic'),
        DeclareLaunchArgument('desc_topic', default_value='/optmap/pc_descriptor_node/descriptor', description='Descriptor Topic'),
        DeclareLaunchArgument('optmap_service_topic', default_value='/optmap/optmap_hull', description='Optmap service topic'),
        DeclareLaunchArgument('rviz', default_value='false', description='Launch RViz'),

        # Change Detector Node
        Node(
            package='change_detection',
            executable='change_detector_node',
            name='change_detector',
            namespace=LaunchConfiguration('change_namespace'),
            output='screen',
            emulate_tty=True,
            parameters=[change_yaml_path,
                        ground_yaml_path,
                        manager_yaml_path],
            remappings=[('pose', LaunchConfiguration('pose_topic')),
                        ('desc', LaunchConfiguration('desc_topic')),
                        ('optmap_service', LaunchConfiguration('optmap_service_topic'))]
        ),

        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='detector_rviz',
            arguments=['-d', rviz_config_path],
            condition=IfCondition(LaunchConfiguration('rviz'))
        ),
    ])
