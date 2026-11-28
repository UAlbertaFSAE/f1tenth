#ifndef CANCONTROLLER_HPP
#define CANCONTROLLER_HPP
#include <list>
#include <memory>
#include <string>
#include <vector>
#include <queue>

#include <mutex>
#include <thread>

#include "vci/msg/vci_packet.hpp"
#include "vci/msg/vci_signal.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using std::string;
using std::vector;


/**
  The SerialReceiver is going to receive a message, and then loop through a linkedlist
  of the TelemetryPublisher structs until it finds one that is meant for the message.

  Once the TelemetryPublisher receives the message, it publishes the message to the correct topic.

  So, TelemetryPublisher needs a way to
 **/

using Topic = struct Topic {
  std::string name;
  string message_type;
  std::queue<int> arbitration_ids;
};

using TelemetryPublisher = struct TelemetryPublisher {
  Topic topic;  // The going to have a list of the different ECU's that correlate to that topic
  string message_type;
  rclcpp::Publisher<vci::msg::VciPacket>::SharedPtr publisher;

  std::queue<vci::msg::VciPacket> message_buffer;

  std::mutex* buffer_mutex;
  std::condition_variable* buffer_is_empty;
  std::condition_variable* buffer_is_full;
};

class TelemetryNode : public rclcpp::Node {
public:
  explicit TelemetryNode(const vector<Topic>* topics);

  /**
    Creates the publishers and the TelemetryPublisher struct for each publisher. Uses contents
    returned by CanController::readFromLoc() to assign specific things to the TelemetryPublisher
    Then, assigns a standard callback
   **/
  TelemetryPublisher createTopicPublisher(Topic topic);

  void createTelemetrySubscriber();

  /**
   A more efficient way to create the Topic struct, that includes the topic it
   publishes to, and arbitration Id's that it listens to.

   Topic_One 123456 23456 (more_info_here)
   Topic_Two 345678 456789 (more_info_here)
 **/
  static vector<string> createTopicsFromText(string loc);

private:
  vector<TelemetryPublisher> publishers_;
  vector<Topic> topics_;


  /**
    This callback function is called when the publishe
   **/
  void createPublisherRoutine(const TelemetryPublisher* publisher) const;
};

#endif //CANCONTROLLER_HPP