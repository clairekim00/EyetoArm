"""E 단독 실행: 중앙 에이전트 + 가짜 이동 로봇 + 가짜 분류 팔을 한 번에 띄운다 (작업계획 12/5·12/6).

mosquitto는 따로 떠 있어야 한다. 진짜 C 실행 관리자·진짜 이동 로봇 연결부와 함께 띄우지 않는다
(가짜가 같은 이름을 씀). 시작은 화면처럼 MQTT로 보낸다:
  mosquitto_pub -t eyetoarm/agent/command -q 1 -m '{"request_id":"r1","command":"START"}'

예:  ros2 launch central_agent standalone.launch.py
     ros2 launch central_agent standalone.launch.py fail:=pick classes:="[BOLT_A, NUT]"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('classes', default_value='[BOLT_A]',
                              description='가짜 분류 팔이 세는 부품 종류'),
        DeclareLaunchArgument('interval_s', default_value='1.0', description='개수 하나 올리는 간격 s'),
        DeclareLaunchArgument('fail', default_value='none',
                              description='가짜 로봇 실패: none | reject | pick | drive'),
        DeclareLaunchArgument('fail_count', default_value='1',
                              description='실패시킬 order 수(-1 = 매번)'),
        DeclareLaunchArgument('soc', default_value='90.0', description='가짜 로봇 시작 배터리 %'),
        DeclareLaunchArgument('drive_s', default_value='2.0'),
        DeclareLaunchArgument('action_s', default_value='1.0'),
        DeclareLaunchArgument('restore', default_value='false',
                              description='E 상태 파일에서 이어서 시작(기본: 새로 시작)'),
        Node(package='central_agent', executable='agent_node', name='central_agent',
             output='screen', parameters=[{'restore': arg('restore')}]),
        Node(package='central_agent', executable='fake_bin_counts', name='c_sort_goal_receiver',
             output='screen',
             parameters=[{'classes': arg('classes'), 'interval_s': arg('interval_s')}]),
        ExecuteProcess(cmd=['ros2', 'run', 'central_agent', 'fake_amr',
                            '--fail', arg('fail'), '--fail-count', arg('fail_count'),
                            '--soc', arg('soc'), '--drive-s', arg('drive_s'),
                            '--action-s', arg('action_s')],
                       name='fake_amr', output='screen'),
    ])
