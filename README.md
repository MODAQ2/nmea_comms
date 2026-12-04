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

Parameters: `port`, `baud` (serial only), `frame_id` (default `navsat`),
`publish_typed` (serial only, default `true`), and `publish_raw_nmea_string` (serial only,
default `true`). Set `publish_raw_nmea_string` to `false` to disable all publishing on
`nmea_sentence`, including unrecognised or invalid sentences. This does not affect typed
publishing or the `nmea_sentence_out` subscription. Parameters are read at startup.

When `publish_typed` is enabled, `serial_node` also converts each valid sentence (checksum verified)
into the matching `nmea_msgs` message and publishes it on a topic named after the message in lower
case: `gpgga`, `gprmc`, `gpgsv`, `gpgsa`, `gpgst`, `gpvtg`, `gpzda`, `gphdt`, `gpgll`, `gngns`,
`hdg`, `hdm`, `ths`, `tirot`, `mhu`, `mmb`, `mta`, `mwd`, `vwr`, `vwt`, `wimda`, `wimwv` and `xdr`.
Any talker ID is accepted (e.g. `$GNGGA` goes to `gpgga`; the original address is in `message_id`).
Latitude/longitude are unsigned decimal degrees with the hemisphere in `lat_dir`/`lon_dir`, and empty
fields become NaN (floats) or 0 (integers). Unrecognised sentences are published on
`nmea_sentence` only when raw publishing is enabled.
