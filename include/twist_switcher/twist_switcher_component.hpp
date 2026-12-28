#pragma once
#include <atomic>
#include <iostream>
#include <mutex>
#include <rclcpp/clock.hpp>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
//ros2
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/version.h>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

using std::placeholders::_1;
using namespace std::chrono_literals;

class TwistSwitcher : public rclcpp::Node
{
public:
  TwistSwitcher(const rclcpp::NodeOptions & options) : TwistSwitcher("", options) {}
  TwistSwitcher(
    const std::string & name_space = "",
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("twist_bridge_node", name_space, options)
  {
    RCLCPP_INFO(this->get_logger(), "start twist_bridge_node");
    std::vector<std::string> IN_TWIST_TOPICS = param<std::vector<std::string>>(
      "twist_bridge.topic_name.input_twist",
      std::vector<std::string>{"/input/twist1", "/input/twist2"});
    std::string OUT_TWIST_TOPIC =
      param<std::string>("twist_bridge.topic_name.output_twist", "/output/twist");
    double ROOP_RATE = param<double>("twist_bridge.roop_rate", 0.01);
    if (ROOP_RATE <= 0.0) ROOP_RATE = 0.01;
    topic_names_ = IN_TWIST_TOPICS;
    index_.store(0);
    ems_.store(false);

    // Separate reentrant callback group so EMS service & switch topic are never starved by twist callbacks/timer
    ctrl_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions ctrl_sub_opts;
    ctrl_sub_opts.callback_group = ctrl_cb_group_;

    // publisher
    twsit_pub_ =
      this->create_publisher<geometry_msgs::msg::Twist>(OUT_TWIST_TOPIC, rclcpp::QoS(10));
    ems_state_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      "twist_bridge/ems_state", rclcpp::QoS(1).transient_local().reliable());
    current_topic_pub_ = this->create_publisher<std_msgs::msg::String>(
      "twist_bridge/current_topic", rclcpp::QoS(1).transient_local().reliable());

    // subscriber
    switch_sub_ = this->create_subscription<std_msgs::msg::String>(
      "twist_bridge/switch", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (twist_list_.find(msg->data) != twist_list_.end()) {
          int next_index = twist_list_.at(msg->data);
          int prev_index = index_.exchange(next_index);
          if (next_index != prev_index) {
            twsit_pub_->publish(stop());
            publishCurrentTopic();
          }
        } else {
          RCLCPP_WARN(this->get_logger(), "Invalid topic name: %s", msg->data.c_str());
        }
      },
      ctrl_sub_opts);

    int i = 0;
    for (auto in_topic_name : IN_TWIST_TOPICS) {
      twists_.push_back(stop());
      get_twists_.push_back(false);
      auto twist_sub = this->create_subscription<geometry_msgs::msg::Twist>(
        in_topic_name, rclcpp::QoS(10),
        [this, i](const geometry_msgs::msg::Twist::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(twist_mtx_);
          twists_[i] = *msg;
          get_twists_[i] = true;
        });
      twist_subs_.push_back(twist_sub);
      twist_list_.insert(std::make_pair(in_topic_name, i));
      i++;
    }

    // service (in dedicated reentrant callback group)
    auto ems_cb = [this](
        const std_srvs::srv::SetBool::Request::SharedPtr req,
        const std_srvs::srv::SetBool::Response::SharedPtr res) {
      const bool next_ems = req->data;
      ems_.store(next_ems);
      res->success = true;
      res->message = next_ems ? "Emergency stop ON" : "Emergency stop OFF";
      if (next_ems) {
        RCLCPP_WARN(this->get_logger(), "Emergency stop ON");
        twsit_pub_->publish(stop());
      } else {
        RCLCPP_INFO(this->get_logger(), "Emergency stop OFF");
      }
      publishEmsState();
    };
#if RCLCPP_VERSION_GTE(21, 0, 0)
    ems_srv_ = this->create_service<std_srvs::srv::SetBool>(
      "twist_bridge/ems", ems_cb, rclcpp::ServicesQoS(), ctrl_cb_group_);
#else
    ems_srv_ = this->create_service<std_srvs::srv::SetBool>(
      "twist_bridge/ems", ems_cb, rmw_qos_profile_services_default, ctrl_cb_group_);
#endif

    publishEmsState();
    publishCurrentTopic();

    timer_ = this->create_wall_timer(1s * ROOP_RATE, [this]() {
      const int idx = index_.load();
      geometry_msgs::msg::Twist selected_twist;
      bool has_twist = false;
      {
        std::lock_guard<std::mutex> lock(twist_mtx_);
        if (idx >= 0 && static_cast<size_t>(idx) < get_twists_.size() && get_twists_[idx]) {
          selected_twist = twists_[idx];
          get_twists_[idx] = false;
          has_twist = true;
        }
      }
      if (has_twist) {
        geometry_msgs::msg::Twist output_twist = stop();
        if (!ems_.load()) {
          output_twist = selected_twist;
        } else {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Emergency stop ON");
        }
        twsit_pub_->publish(output_twist);
      }
    });
  }

private:
  std::atomic<bool> ems_{false};
  std::atomic<int> index_{0};
  std::mutex twist_mtx_;
  std::vector<std::string> topic_names_;
  std::unordered_map<std::string, int> twist_list_;
  rclcpp::CallbackGroup::SharedPtr ctrl_cb_group_;
  // timer
  rclcpp::TimerBase::SharedPtr timer_;
  // publisher
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twsit_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ems_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr current_topic_pub_;
  // subscriber
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr switch_sub_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr> twist_subs_;
  // service
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr ems_srv_;
  // twists
  std::vector<geometry_msgs::msg::Twist> twists_;
  std::vector<bool> get_twists_;

  void publishEmsState()
  {
    if (!ems_state_pub_) return;
    std_msgs::msg::Bool msg;
    msg.data = ems_.load();
    ems_state_pub_->publish(msg);
  }

  void publishCurrentTopic()
  {
    if (!current_topic_pub_) return;
    const int idx = index_.load();
    if (idx < 0 || static_cast<size_t>(idx) >= topic_names_.size()) return;
    std_msgs::msg::String msg;
    msg.data = topic_names_[idx];
    current_topic_pub_->publish(msg);
  }

  template <class T>
  T param(const std::string & name, const T & def)
  {
    T value;
    declare_parameter(name, def);
    get_parameter(name, value);
    return value;
  }

  geometry_msgs::msg::Twist stop()
  {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = 0.0;
    twist.linear.y = 0.0;
    twist.linear.z = 0.0;
    twist.angular.x = 0.0;
    twist.angular.y = 0.0;
    twist.angular.z = 0.0;
    return twist;
  }
};