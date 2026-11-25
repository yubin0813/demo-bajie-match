"""题目一 RViz 展示：robot_state_publisher + rviz2。

用法（在作品仓库根目录）：
    source /opt/ros/humble/setup.bash
    source <bajie_robot 工作空间>/install/setup.bash
    ros2 launch src/question1_project/launch/display_fixed.launch.py

说明：
    - 本 launch 不启动 joint_state_publisher_gui：/joint_states 由题一脚本独占发布，
      避免两个发布者抢同一个话题导致 RViz 抖动；
    - use_sim_time 固定为 false，本流程没有 /clock；
    - URDF 取自官方 bajie_robot 包，RViz 配置使用本仓库内的 rviz/display_fixed.rviz；
    - 先启动本 launch，再在另一个终端运行题一脚本。
"""

import os
import sys

from ament_index_python.packages import (PackageNotFoundError,
                                          get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    try:
        pkg_path = get_package_share_directory('bajie_robot')
    except PackageNotFoundError as exc:
        raise RuntimeError(
            '未找到 bajie_robot 包，请先编译官方 URDF 工作空间并 source install/setup.bash'
        ) from exc
    here = os.path.dirname(os.path.abspath(__file__))
    rviz_config = os.path.normpath(os.path.join(here, '..', 'rviz', 'display_fixed.rviz'))

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_jsp = LaunchConfiguration('use_joint_state_publisher')
    publish_zero = LaunchConfiguration('publish_zero_joints')

    # 启动时先发 2 秒零位，让 RViz 立刻显示完整模型；随后自动退出
    zero_joints = ExecuteProcess(
        cmd=[sys.executable, os.path.join(here, 'zero_joints.py')],
        output='screen',
        condition=IfCondition(publish_zero),
    )

    # xacro 会往 stderr 打一条 load_yaml 弃用警告，launch 默认会因此报错，这里降级为 warn
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg_path, 'urdf', 'bajie_robot.urdf.xacro')],
                on_stderr='warn'),
        value_type=str,
    )

    robot_state_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'robot_description': robot_description}],
    )

    # 可选：没有题一脚本时，用 joint_state_publisher 发零位，方便单独预览完整模型。
    # 录视频/跑题一时保持 false，避免和 q1.py 抢 /joint_states。
    jsp_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        condition=IfCondition(use_jsp),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use simulation clock if true'),
        DeclareLaunchArgument('use_joint_state_publisher', default_value='false',
                              description='没有 q1.py 时持续发零位'),
        DeclareLaunchArgument('publish_zero_joints', default_value='true',
                              description='启动时发 2 秒零位，先显示完整模型'),
        robot_state_node,
        zero_joints,
        jsp_node,
        rviz_node,
    ])