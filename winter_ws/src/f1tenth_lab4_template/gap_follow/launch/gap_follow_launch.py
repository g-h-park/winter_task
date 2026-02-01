import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 패키지 내의 config 파일 경로를 자동으로 찾음
    config = os.path.join(
        get_package_share_directory('gap_follow'),
        'config',
        'gap_params.yaml'
    )

    return LaunchDescription([
        Node(
            package='gap_follow',
            executable='reactive_node',
            name='reactive_node',
            output='screen',
            parameters=[config] # <--- 여기서 YAML 파일을 로드함!
        )
    ])