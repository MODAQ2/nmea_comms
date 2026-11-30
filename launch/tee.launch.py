from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud', default_value='115200'),
        GroupAction([
            PushRosNamespace('navsat'),
            Node(
                package='nmea_comms',
                executable='serial_node',
                name='nmea_serial',
                parameters=[{
                    'port': LaunchConfiguration('port'),
                    'baud': LaunchConfiguration('baud'),
                }],
            ),
            # Transmit sentences received from the serial port to clients
            # connected to the socket connection.
            Node(
                package='nmea_comms',
                executable='socket_node',
                name='nmea_socket',
                remappings=[
                    ('nmea_sentence', 'socket_in'),
                    ('nmea_sentence_out', 'nmea_sentence'),
                ],
            ),
        ]),
    ])
