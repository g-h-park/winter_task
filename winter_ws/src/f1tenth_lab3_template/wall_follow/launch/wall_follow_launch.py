import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():

    # 패키지 내의 config 파일 경로를 자동으로 찾음
    config = os.path.join(
        get_package_share_directory('wall_follow'),
        'config',
        'params.yaml'
    )

    return LaunchDescription([
        # 1. Wall Follow Node 실행
        Node(
            package='wall_follow',
            executable='wall_follow_node',
            name='wall_follow_node',
            output='screen',
            parameters=[config]
            #parameters=[
            #    {'kp': 1.0},
            #    {'kd': 0.1},
            #    {'lookahead_ratio': 0.5}
            #]
        ),

        # 2. RQT Plot 실행 (그래프)
        # arguments에 토픽 이름을 넣으면 자동으로 그래프를 그려줌
        Node(
            package='rqt_plot',
            executable='rqt_plot',
            name='rqt_plot',
            arguments=['/wall_follow_error/data'] 
        )
    ])