/**
Software License Agreement (BSD)

\file      rx.cpp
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

#include "nmea_comms/rx.h"
#include "nmea_comms/tx.h"
#include "nmea_comms/checksum.h"
#include "nmea_comms/typed_publishers.h"

#include <poll.h>
#include <sstream>
#include <sys/ioctl.h>
#include <string.h>
#include <unistd.h>
#include <atomic>
#include <list>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "nmea_msgs/msg/sentence.hpp"

static const rclcpp::Logger LOGGER = rclcpp::get_logger("nmea_comms");

#define RX_INITIAL_LENGTH 40
#define RX_SUCCESSIVE_LENGTH 8

static void _handle_sentence(rclcpp::Publisher<nmea_msgs::msg::Sentence>::SharedPtr &publisher,
                             TypedPublishers *typed, const rclcpp::Time &stamp, const char *sentence,
                             const char *frame_id, bool publish_raw_nmea_string)
{
  RCLCPP_DEBUG(LOGGER, "Sentence RX: %s", sentence);
  nmea_msgs::msg::Sentence sentence_msg;
  sentence_msg.sentence = sentence;
  sentence_msg.header.stamp = stamp;
  sentence_msg.header.frame_id = frame_id;

  bool untyped = typed && !typed->publish(sentence_msg.sentence, sentence_msg.header);
  if (untyped)
  {
    RCLCPP_DEBUG(LOGGER, "Sentence not converted to a typed message: %s", sentence);
  }

  if (publish_raw_nmea_string)
  {
    publisher->publish(sentence_msg);
  }
}

static std::atomic<bool> threads_active(true);

static void _thread_func(rclcpp::Node::SharedPtr n, int fd, std::string frame_id,
                         uint32_t byte_time_ns, bool publish_typed, bool publish_raw_nmea_string)
{
  RCLCPP_DEBUG(LOGGER, "New connection handler thread beginning.");

  auto pub = n->create_publisher<nmea_msgs::msg::Sentence>("nmea_sentence", 5);
  auto sub = n->create_subscription<nmea_msgs::msg::Sentence>("nmea_sentence_out", 5,
                                                              [fd](const nmea_msgs::msg::Sentence::ConstSharedPtr msg)
                                                              { tx_msg_callback(msg, fd); });

  std::unique_ptr<TypedPublishers> typed;
  if (publish_typed)
  {
    typed.reset(new TypedPublishers(n));
  }

  struct pollfd pollfds[] = {{fd, POLLIN, 0}};
  char buffer[2048];
  char *buffer_write = buffer;
  char *buffer_end = &buffer[sizeof(buffer)];

  while (threads_active && rclcpp::ok())
  {
    errno = 0;
    int retval = poll(pollfds, 1, 500);
    RCLCPP_DEBUG(LOGGER, "Poll retval=%d, errno=%d, revents=%d", retval, errno, pollfds[0].revents);

    if (retval == 0)
    {
      // No event, just 1 sec timeout.
      continue;
    }
    else if (retval < 0)
    {
      RCLCPP_FATAL(LOGGER, "Error polling device. Terminating node.");
      rclcpp::shutdown();
    }
    else if (pollfds[0].revents & (POLLHUP | POLLERR | POLLNVAL))
    {
      RCLCPP_INFO(LOGGER, "Device error/hangup.");
      RCLCPP_DEBUG(LOGGER, "Shutting down publisher and subscriber.");
      pub.reset();
      sub.reset();
      typed.reset();
      RCLCPP_DEBUG(LOGGER, "Closing file descriptor.");
      close(fd);
      RCLCPP_DEBUG(LOGGER, "Exiting handler thread.");
      return;
    }

    // We can save some CPU by sleeping if the number waiting bytes is really small
    if (byte_time_ns > 0)
    {
      int waiting_bytes;
      errno = ioctl(fd, FIONREAD, &waiting_bytes);
      if (errno == 0)
      {
        int wait_for = 0;
        int buffer_plus_waiting = (buffer_write - buffer) + waiting_bytes;
        if (buffer_plus_waiting < RX_INITIAL_LENGTH)
        {
          wait_for = RX_INITIAL_LENGTH - buffer_plus_waiting;
        }
        else if (waiting_bytes < RX_SUCCESSIVE_LENGTH)
        {
          wait_for = RX_SUCCESSIVE_LENGTH - waiting_bytes;
        }
        if (wait_for > 0)
        {
          struct timespec req = {0, wait_for * byte_time_ns}, rem;
          RCLCPP_DEBUG_STREAM(LOGGER, "Sleeping for " << wait_for << " bytes (" << byte_time_ns << " ns)");
          nanosleep(&req, &rem);
        }
      }
    }

    // Read in contents of buffer and null-terminate it.
    rclcpp::Time now = n->now();
    errno = 0;
    retval = read(fd, buffer_write, buffer_end - buffer_write - 1);
    RCLCPP_DEBUG(LOGGER, "Read retval=%d, errno=%d", retval, errno);
    RCLCPP_DEBUG_EXPRESSION(LOGGER, retval < 0, "Read error: %s", strerror(errno));
    if (retval > 0)
    {
      if (strnlen(buffer_write, retval) != retval)
      {
        RCLCPP_WARN(LOGGER, "Null byte received from serial port, flushing buffer.");
        buffer_write = buffer;
        continue;
      }
      buffer_write += retval;
    }
    else if (retval == 0)
    {
      RCLCPP_INFO(LOGGER, "Device stream ended.");
      RCLCPP_DEBUG(LOGGER, "Shutting down publisher and subscriber.");
      pub.reset();
      sub.reset();
      typed.reset();
      RCLCPP_DEBUG(LOGGER, "Closing file descriptor.");
      close(fd);
      RCLCPP_DEBUG(LOGGER, "Exiting handler thread.");
      return;
    }
    else
    {
      // retval < 0, indicating an error of some kind.
      if (errno == EAGAIN)
      {
        // Can't read from the device, try again.
        continue;
      }
      else
      {
        RCLCPP_FATAL(LOGGER, "Error reading from device. retval=%d, errno=%d, revents=%d", retval, errno, pollfds[0].revents);
        rclcpp::shutdown();
      }
    }
    RCLCPP_DEBUG_STREAM(LOGGER, "Buffer size after reading from fd: " << buffer_write - buffer);
    *buffer_write = '\0';

    char *buffer_read = buffer;
    while (1)
    {
      char *sentence = strchr(buffer_read, '$');
      if (sentence == NULL)
        break;
      char *sentence_end = strchr(sentence, '\r');
      if (sentence_end == NULL)
        break;
      *sentence_end = '\0';
      _handle_sentence(pub, typed.get(), now, sentence, frame_id.c_str(),publish_raw_nmea_string);
      buffer_read = sentence_end + 1;
    }

    int remainder = buffer_write - buffer_read;
    if (remainder > 2000)
    {
      RCLCPP_WARN(LOGGER, "Buffer size >2000 bytes, resetting buffer.");
      remainder = 0;
    }
    RCLCPP_DEBUG_STREAM(LOGGER, "Remainder in buffer is: " << remainder);
    memmove(buffer, buffer_read, remainder);
    buffer_write = buffer + remainder;
  }
  close(fd);
}

struct RxThread
{
  std::thread thread;
  std::atomic<bool> done;
  RxThread() : done(false) {}
};

static std::list<std::unique_ptr<RxThread>> rx_threads;

int rx_prune_threads()
{
  auto thread_iter = rx_threads.begin();
  while (thread_iter != rx_threads.end())
  {
    if ((*thread_iter)->done)
    {
      (*thread_iter)->thread.join();
      thread_iter = rx_threads.erase(thread_iter);
    }
    else
    {
      ++thread_iter;
    }
  }
  return rx_threads.size();
}

void rx_stop_all()
{
  threads_active = false;
  // Handler threads poll with a 500ms timeout, so they exit promptly.
  int thread_close_i = rx_threads.size();
  for (auto &rx_thread : rx_threads)
  {
    rx_thread->thread.join();
  }
  rx_threads.clear();
  RCLCPP_INFO_STREAM(LOGGER, "Closed " << thread_close_i << " thread(s) cleanly.");
}

void rx_thread_start(rclcpp::Node::SharedPtr n, int fd, std::string frame_id, uint32_t byte_time_ns,
                     bool publish_typed, bool publish_raw_nmea_string)
{
  rx_prune_threads();
  rx_threads.emplace_back(new RxThread());
  RxThread *rx = rx_threads.back().get();
  rx->thread = std::thread([=]()
                           {
    _thread_func(n, fd, frame_id, byte_time_ns, publish_typed, publish_raw_nmea_string);
    rx->done = true; });
}
