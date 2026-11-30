/**
Software License Agreement (BSD)

\file      socket_node.cpp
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
#include "nmea_msgs/msg/sentence.hpp"

#include "nmea_comms/rx.h"
#include "nmea_comms/tx.h"

#include <poll.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <strings.h>
#include <unistd.h>
#include <thread>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("nmea_comms");


void msg_callback(const nmea_msgs::msg::Sentence::ConstSharedPtr)
{
  // noop
}


int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto n = std::make_shared<rclcpp::Node>("nmea_socket_node");

  int listener_fd = socket(AF_INET, SOCK_STREAM, 0);
  if (listener_fd < 0)
  {
    RCLCPP_FATAL(LOGGER, "ERROR opening socket");
    rclcpp::shutdown();
  }

  int port = n->declare_parameter<int>("port", 29500);
  std::string frame_id = n->declare_parameter<std::string>("frame_id", "navsat");

  /* Initialize socket structure */
  struct sockaddr_in serv_addr, cli_addr;
  bzero((char *) &serv_addr, sizeof(serv_addr));
  serv_addr.sin_family = AF_INET;
  serv_addr.sin_addr.s_addr = INADDR_ANY;
  serv_addr.sin_port = htons(port);

  /* Now bind the host address using bind() call.*/
  int previous_success = 1;
  while (1)
  {
    if (bind(listener_fd, (struct sockaddr *) &serv_addr,
             sizeof(serv_addr)) < 0)
    {
      if (previous_success)
      {
        RCLCPP_ERROR(LOGGER, "Unable to bind socket. Is port %d in use? Retrying every 1s.", port);
        previous_success = 0;
      }
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
    else
    {
      break;
    }
  }

  // Start ROS spinning in the background.
  std::thread spinner([n]() { rclcpp::spin(n); });

  // Dummy publisher and subscriber, so the topics persistently exist even
  // when no clients are connected.
  auto dummy_pub = n->create_publisher<nmea_msgs::msg::Sentence>("nmea_sentence", 5);
  auto dummy_sub = n->create_subscription<nmea_msgs::msg::Sentence>("nmea_sentence_out", 5, msg_callback);

  // Now start listening for the clients, here
  // process will go in sleep mode and will wait
  // for the incoming connection
  listen(listener_fd, 5);

  unsigned int clilen = sizeof(cli_addr);

  RCLCPP_INFO(LOGGER, "Now listening for connections on port %d.", port);
  struct pollfd pollfds[] = { { listener_fd, POLLIN, 0 } };
  while (rclcpp::ok())
  {
    int retval = poll(pollfds, 1, 500);
    if (retval > 0)
    {
      int new_client_fd = accept(listener_fd, (struct sockaddr *) &cli_addr, &clilen);
      if (new_client_fd < 0)
      {
        // Error of some kind?
      }
      else
      {
        rx_thread_start(n, new_client_fd, frame_id);
      }
    }
    else
    {
      // just in case
      rclcpp::sleep_for(std::chrono::milliseconds(200));
    }
  }

  rx_stop_all();
  rclcpp::shutdown();
  spinner.join();
  close(listener_fd);
  return 0;
}
