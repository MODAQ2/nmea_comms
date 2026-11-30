nmea_comms
==========

Generalized ROS interface to NMEA-speaking devices. 

Provides a serial node and socket server node, which relay CRLF-terminated strings on `rx` and `tx`
ROS topics using the [nmea_msgs/Sentence](http://docs.ros.org/latest-available/api/nmea_msgs/html/msg/Sentence.html) message type.

This package targets ROS 2 (ament_cmake, rclcpp). Build with `colcon build --packages-select nmea_comms`.

Run the nodes with:

    ros2 run nmea_comms serial_node --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200
    ros2 run nmea_comms socket_node --ros-args -p port:=29500
    ros2 launch nmea_comms tee.launch.py port:=/dev/ttyUSB0 baud:=115200

Parameters: `port`, `baud` (serial only), `frame_id` (default `navsat`).
