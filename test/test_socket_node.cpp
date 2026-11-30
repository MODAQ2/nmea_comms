/**
Software License Agreement (BSD)

\file      test_socket_node.cpp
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

#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <gtest/gtest.h>

#include <chrono>
#include <thread>
#include <mutex>
#include <string.h>
#include <unistd.h>
#include "rclcpp/rclcpp.hpp"
#include "nmea_msgs/msg/sentence.hpp"


static void sleep_s(double s)
{
  std::this_thread::sleep_for(std::chrono::duration<double>(s));
}

class NMEASocketTest : public testing::Test
{
  public:
    rclcpp::Node::SharedPtr n;
    rclcpp::Publisher<nmea_msgs::msg::Sentence>::SharedPtr tx;
    rclcpp::Subscription<nmea_msgs::msg::Sentence>::SharedPtr rx;
    rclcpp::executors::SingleThreadedExecutor executor;
    std::thread spinner;
    const char *mock_sentence;
    std::mutex mutex;
    nmea_msgs::msg::Sentence::ConstSharedPtr last_received;
    int total_received;

    NMEASocketTest() : mock_sentence("$JUST,a,test*00"), total_received(0)
    {
      n = std::make_shared<rclcpp::Node>("test_socket_node");
      tx = n->create_publisher<nmea_msgs::msg::Sentence>("nmea_sentence_out", 5);
      rx = n->create_subscription<nmea_msgs::msg::Sentence>(
        "nmea_sentence", 100, std::bind(&NMEASocketTest::_rx_callback, this, std::placeholders::_1));
      executor.add_node(n);
      spinner = std::thread([this]() { executor.spin(); });
    }

    void connect(int* sockfd)
    {
      *sockfd = socket(AF_INET, SOCK_STREAM, 0);

      struct sockaddr_in serv_addr; 
      memset(&serv_addr, '0', sizeof(serv_addr)); 
      serv_addr.sin_addr.s_addr = 0x0100007F;  // 127.0.0.1
      serv_addr.sin_family = AF_INET;
      serv_addr.sin_port = htons(29500);

      ASSERT_EQ(0, ::connect(*sockfd, (struct sockaddr *)&serv_addr, sizeof(serv_addr)));
    }

    void disconnect(int* sockfd)
    {
      close(*sockfd); 
    }

    ~NMEASocketTest()
    {
      executor.cancel();
      spinner.join();
    }

    void _rx_callback(const nmea_msgs::msg::Sentence::ConstSharedPtr msg) {
      RCLCPP_INFO_STREAM(n->get_logger(), "Received: [" << msg->sentence << "]");
      std::lock_guard<std::mutex> lock(mutex);
      total_received++;
      last_received = msg;
    }
};

TEST_F(NMEASocketTest, basic_rx_test)
{
  int dev;
  connect(&dev);

  // Time for publisher and subscriber to link up.
  sleep_s(1.0);

  char buffer[40];
  int len = sprintf(buffer, "%s%s", mock_sentence, "\r\n");
  EXPECT_EQ(len, write(dev, buffer, len));

  // Time for message to arrive.
  sleep_s(0.1);

  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_TRUE(nullptr != last_received);
  ASSERT_EQ(1, total_received);
  ASSERT_STREQ(mock_sentence, last_received->sentence.c_str());
  disconnect(&dev);
}


TEST_F(NMEASocketTest, multi_rx_test)
{
  const int num_devs = 5;
  const int msgs_per_dev = 10;
  int devs[num_devs], i;

  for (i = 0; i < num_devs; i++) {
    connect(&devs[i]);
  }

  // Time for publishers and subscribers to link up.
  sleep_s(2.0);

  for (int m = 0; m < msgs_per_dev; m++) {
    for (i = 0; i < num_devs; i++) {
      char buffer[40];
      int len = sprintf(buffer, "$MSG,blah,%d,%d*00%s", i, m, "\r\n");
      RCLCPP_INFO(n->get_logger(), "Sending msg #%d on dev #%d: [%s]", m, i, buffer);
      EXPECT_EQ(len, write(devs[i], buffer, len));

      // TODO: Understand better why this sleep and spin are necessary here; seems like they shouldn't be.
      sleep_s(0.01);
    }
  }

  // Time for final messages to arrive.
  sleep_s(0.1);

  {
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(num_devs * msgs_per_dev, total_received);
  }

  for (i = 0; i < num_devs; i++) {
    disconnect(&(devs[i]));
  }
}


TEST_F(NMEASocketTest, basic_tx_test)
{
  int dev;
  connect(&dev);

  // Time for publisher and subscriber to link up.
  sleep_s(1.0);

  nmea_msgs::msg::Sentence msg;
  msg.sentence = mock_sentence;
  tx->publish(msg);

  // If this fails, GoogleTest will kill it after 60s.
  char buffer[40];
  ASSERT_EQ(strlen(mock_sentence), read(dev, buffer, strlen(mock_sentence)));

  ASSERT_STREQ(mock_sentence, buffer); 

  disconnect(&dev);
}


int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
