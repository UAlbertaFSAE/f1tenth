#include <memory>
#include <rclcpp/publisher.hpp>
#include "std_msgs/msg/string.hpp"
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "../include/TelemetryNode.hpp"
#include <chrono>
#include <thread>

#include "vci/msg/vci_packet.hpp"
#include "vci/msg/vci_signal.hpp"

using namespace std;
using namespace std::chrono_literals;

TelemetryNode::TelemetryNode(const vector<Topic>* topics): Node("TelemetryNode"){

  for (size_t i = 0; i < topics->size(); ++i) {
    publishers_.push_back(
      create_topic_publisher(topics->at(i))
    );
  }
}

TelemetryPublisher TelemetryNode::create_topic_publisher(Topic topic) {
  TelemetryPublisher publisher;
  publisher.topic = topic;
  publisher.publisher = this->create_publisher<vci::msg::VciPacket>(topic.name, 0);

  thread publisher_thread(&TelemetryNode::create_publisher_routine, this, &publisher);

  return publisher;
}

 void TelemetryNode::create_publisher_routine(const TelemetryPublisher* publisher) const {
  std::queue<vci::msg::VciPacket> message_buffer = publisher->message_buffer;

  while (rclcpp::ok()) {
    std::unique_lock lck(*publisher->buffer_mutex);

    publisher->buffer_is_empty->wait(lck, [&] {
      return !message_buffer.empty();
    });

    RCLCPP_INFO(this->get_logger(), "A telemetry publisher is attempting to call its callback...");

    publisher->publisher->publish(message_buffer.front());
    message_buffer.pop();
  }
}