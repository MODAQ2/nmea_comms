#pragma once

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

// Converts raw NMEA sentences into the specific messages from nmea_msgs
// (Gpgga, Gprmc, Xdr, ...) and publishes each on its own topic, named after
// the message in lower case (e.g. "gpgga"). Sentences that are not
// recognised, are malformed, or fail their checksum are ignored.
class TypedPublishers
{
public:
  using Fields = std::vector<std::string>;

  explicit TypedPublishers(rclcpp::Node::SharedPtr n);

  // Returns true if the sentence was converted and published.
  bool publish(const std::string& sentence, const std_msgs::msg::Header& header);

  // Destroys all publishers.
  void reset();

private:
  using Handler = std::function<bool(const Fields&, const std_msgs::msg::Header&, const std::string&)>;

  template <typename Msg>
  void add(const std::string& formatter, const std::string& topic, size_t min_fields,
           bool (*parse)(const Fields&, Msg&));

  rclcpp::Node::SharedPtr node_;
  std::map<std::string, Handler> handlers_;
};
