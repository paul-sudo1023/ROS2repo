from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    command_ui = Node(
        package='STM32_node',
        executable='command_ui',
        name='command_ui',
        output='screen',
        emulate_tty=True,
    )

    stm_uart = Node(
        package='STM32_node',
        executable='stm_uart',
        name='stm_uart',
        output='screen',
        emulate_tty=True,
    )

    data_log = Node(
        package='STM32_node',
        executable='data_log',
        name='data_log',
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        command_ui,
        stm_uart,
        data_log,
    ])