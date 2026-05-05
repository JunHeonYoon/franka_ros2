#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "franka_msgs/msg/franka_state.hpp"
#include "franka_msgs/msg/errors.hpp"
#include "franka_semantic_components/franka_robot_state.hpp"

#include "controller_interface/controller_interface.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "realtime_tools/realtime_publisher.h"



namespace franka_robot_state_broadcaster{

class FrankaRobotStateBroadcaster : public controller_interface::ControllerInterface {
    public:

    class FrankaRobotStateRealtimePublisher
        : public realtime_tools::RealtimePublisher<franka_msgs::msg::FrankaState> {
      using PublisherSharedPtr = rclcpp::Publisher<franka_msgs::msg::FrankaState>::SharedPtr;

    public:
        // Constructor for the nested class
        // NOLINTBEGIN
    explicit FrankaRobotStateRealtimePublisher(PublisherSharedPtr publisher,
                                                int try_count,
                                                int sleep_time)
        : realtime_tools::RealtimePublisher<franka_msgs::msg::FrankaState>(
                std::move(publisher)),
          try_count_(try_count),
          sleep_time_(sleep_time) {}
    // NOLINTEND
    // we only need to hide the trylock() method
    bool trylock();
    [[nodiscard]] int try_count() const { return try_count_; }

    private:
    int try_count_;   // how many times to attempt to lock before bailing out with error message
    int sleep_time_;  // sleep interval in microseconds between lock attempts
    };

    // Lifecycle state transition functions
    controller_interface::CallbackReturn on_init() override;

    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) override;

    // Update loop
    controller_interface::return_type update(const rclcpp::Time& time,
                                            const rclcpp::Duration& period) override;

    // Configuration
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    protected:

    std::string arm_id;
    std::string interface_prefix;
    std::string state_interface_name{"robot_state"};

    const int kLock_try_count = 5;
    const int kLock_sleep_interval = 5;
    const bool kLock_log_error = true;
    const bool kLock_update_success = false;

    const std::string kLockTryCount = "lock_try_count";
    const std::string kLockSleepInterval = "lock_sleep_interval";
    const std::string kLockLogError = "lock_log_error";
    const std::string kLockUpdateSuccess = "lock_update_success";
    
    bool lock_log_error_;
    bool lock_update_success_;
    std::shared_ptr<rclcpp::Publisher<franka_msgs::msg::FrankaState>> franka_state_publisher;
    std::shared_ptr<FrankaRobotStateRealtimePublisher> realtime_franka_state_publisher;
    std::unique_ptr<franka_semantic_components::FrankaRobotState> franka_robot_state;
    size_t arm_count;
    int frequency;
};

} // namespace franka_robot_state_broadcaster