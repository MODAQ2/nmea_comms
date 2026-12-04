/**
Software License Agreement (BSD)

\file      serial_node.cpp
\authors   Mike Purvis <mpurvis@clearpathrobotics.com>
\copyright Copyright (c) 2014, Clearpath Robotics, Inc., All rights reserved.

Redistribution and use in source and binary forms, with or without modification, are permitted provided that
the following conditions are met:
 * Redistributions of source code must retain the above copyright notice, this list of conditions and the
   following disclaimer.
 * Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
   following disclaimer in the documentation and/or other materials provided with the distribution.
 * Neither the name of Clearpath Robotics nor the names of its contributors may be used to endorse or promote
   products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WAR-
RANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, IN-
DIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT
OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include "rclcpp/rclcpp.hpp"

#include <unistd.h>
#include <fcntl.h>
#include <termios.h>

#include "nmea_comms/rx.h"

static const rclcpp::Logger LOGGER = rclcpp::get_logger("nmea_comms");


void manage_connection(rclcpp::Node::SharedPtr n, std::string port, int32_t baud, std::string frame_id,
                       bool publish_typed, bool publish_raw_nmea_string)
{
  if (rx_prune_threads() > 0)
  {
    // Serial thread already active. Nothing to do here.
    return;
  }

  // Only output error messages when things were previously peachy.
  static int previous_success = 1;

  while (rclcpp::ok())
  {
    RCLCPP_DEBUG_STREAM(LOGGER, "Opening serial port: " << port);
    int serial_fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_NDELAY | O_NONBLOCK);

    if (serial_fd == -1)
    {
      if (previous_success)
      {
        RCLCPP_ERROR_STREAM(LOGGER, "Could not open " << port << ".");
      }
      goto retry_connection;
    }

    if (!isatty(serial_fd))
    {
      if (previous_success)
      {
        RCLCPP_ERROR_STREAM(LOGGER, "File " << port << " is not a tty.");
      }
      goto close_serial;
    }

    struct termios options;
    tcgetattr(serial_fd, &options);
    options.c_cflag = 0;
    options.c_cflag |= CS8;

    options.c_cflag |= (CLOCAL | CREAD);

    RCLCPP_DEBUG_STREAM(LOGGER, "Setting baud rate: " << baud);
    switch (baud)
    {
    case 4800:
      cfsetispeed(&options, B4800);
      cfsetospeed(&options, B4800);
      break;
    case 9600:
      cfsetispeed(&options, B9600);
      cfsetospeed(&options, B9600);
      break;
    case 19200:
      cfsetispeed(&options, B19200);
      cfsetospeed(&options, B19200);
      break;
    case 38400:
      cfsetispeed(&options, B38400);
      cfsetospeed(&options, B38400);
      break;
    case 57600:
      cfsetispeed(&options, B57600);
      cfsetospeed(&options, B57600);
      break;
    case 115200:
      cfsetispeed(&options, B115200);
      cfsetospeed(&options, B115200);
      break;
    default:
      RCLCPP_FATAL_STREAM(LOGGER, "Unsupported baud rate: " << baud);
      rclcpp::shutdown();
    }
    options.c_iflag = 0;
    options.c_oflag = 0;
    options.c_lflag = 0;
    options.c_cc[VMIN]  = 0;
    options.c_cc[VTIME] = 1;
    tcsetattr(serial_fd, TCSAFLUSH, &options);

    // Successful connection setup; kick off servicing thread.
    RCLCPP_INFO_STREAM(LOGGER, "Successfully connected on " << port << ".");
    previous_success = 1;
    rx_thread_start(n, serial_fd, frame_id, 1000000000 / baud * 10, publish_typed, publish_raw_nmea_string);
    break;

close_serial:
    close(serial_fd);

retry_connection:
    if (previous_success)
    {
      RCLCPP_ERROR(LOGGER, "Retrying connection every 1 second.");
      previous_success = 0;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));
  }
}


int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto n = std::make_shared<rclcpp::Node>("nmea_serial_node");

  std::string port = n->declare_parameter<std::string>("port", "/dev/ttyUSB0");
  int32_t baud = n->declare_parameter<int>("baud", 115200);
  std::string frame_id = n->declare_parameter<std::string>("frame_id", "navsat");
  bool publish_raw_nmea_string = n->declare_parameter<bool>("publish_raw_nmea_string", true);

  bool publish_typed = n->declare_parameter<bool>("publish_typed", true);

  auto timer = n->create_wall_timer(std::chrono::seconds(1),
                                    [=]() { manage_connection(n, port, baud, frame_id, publish_typed, publish_raw_nmea_string); });

  rclcpp::spin(n);

  rx_stop_all();
  rclcpp::shutdown();

  return 0;
}
