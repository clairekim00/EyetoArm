"""eyetoarm_amr 노드 3개(연결부·배터리·들기)를 로봇 이름공간 안에 띄운다. Gazebo·Nav2·MQTT 브로커는 따로."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """노드 3개와 인자(namespace, params_file, connector_config)."""
    share = get_package_share_directory('eyetoarm_amr')
    ns = LaunchConfiguration('namespace')
    params = LaunchConfiguration('params_file')
    connector_cfg = LaunchConfiguration('connector_config')
    remap_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='amr1', description='로봇 이름공간 = Gazebo 모델 이름'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'amr_nodes.yaml')),
        DeclareLaunchArgument('connector_config', default_value=os.path.join(share, 'config', 'vda_connector.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='eyetoarm_amr', executable='battery', namespace=ns, name='battery', output='screen',
             parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time')}], remappings=remap_tf),
        Node(package='eyetoarm_amr', executable='lift', namespace=ns, name='lift', output='screen',
             parameters=[params, {'use_sim_time': LaunchConfiguration('use_sim_time')}], remappings=remap_tf),
        Node(package='eyetoarm_amr', executable='vda_connector', namespace=ns, name='vda_connector', output='screen',
             parameters=[params, {'config_file': connector_cfg, 'use_sim_time': LaunchConfiguration('use_sim_time')}],
             remappings=remap_tf),
    ])
