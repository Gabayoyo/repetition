import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    robot_model = LaunchConfiguration('robot_model').perform(context)
    robot_name = LaunchConfiguration('robot_name').perform(context)
    use_control = LaunchConfiguration('use_control').perform(context).lower() == 'true'
    use_rviz = LaunchConfiguration('use_rviz').perform(context).lower() == 'true'

    pkg_share = FindPackageShare('kinematics_package').perform(context)
    actions = []

    if use_control:
        urdf_path = os.path.join(pkg_share, 'urdf', f'{robot_model}.urdf.xacro')
        motor_yaml_path = os.path.join(pkg_share, 'config', robot_model, 'motor.yaml')
        mode_yaml_path = os.path.join(pkg_share, 'config', robot_model, 'mode.yaml')

        robot_description_content = Command([
            FindExecutable(name='xacro'),
            ' ',
            urdf_path,
            ' robot_name:=',
            robot_name,
            ' base_link_frame:=base_link',
        ])

        xsarm_control_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('interbotix_xsarm_control'),
                    'launch',
                    'xsarm_control.launch.py',
                ])
            ),
            launch_arguments={
                'robot_model': robot_model,
                'robot_name': robot_name,
                'robot_description': robot_description_content,
                'motor_configs': motor_yaml_path,
                'mode_configs': mode_yaml_path,
                'use_rviz': 'false',
            }.items(),
        )

        arm_controller_node = Node(
            package='kinematics_package',
            executable='arm_controller',
            name='arm_controller',
            parameters=[{'robot_name': robot_name}],
            output='screen',
        )

        actions.extend([xsarm_control_launch, arm_controller_node])

    if use_rviz:
        rviz_config_path = os.path.join(pkg_share, 'config', robot_model, f'{robot_model}.rviz')

        rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            namespace=robot_name,
            arguments=['-d', rviz_config_path],
            output='screen',
        )

        actions.append(rviz_node)

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_model', default_value='px100'),
        DeclareLaunchArgument('robot_name', default_value=LaunchConfiguration('robot_model')),
        DeclareLaunchArgument('use_control', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
