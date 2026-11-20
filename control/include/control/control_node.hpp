#pragma once

// ######################### Standard Libraries ###########################
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <mutex>
#include <string>

// ############################ Local Headers #############################
#include "datatypes.hpp"

// ############################### Messages ###############################
#include "custom_msgs/msg/sim_in.hpp"
#include "custom_msgs/msg/sim_out.hpp"

namespace control {

/**
 * @brief Implements the lateral and longitudinal controllers, both proportional.
 *
 * The node listens to the simulator state on /sim_out, keeps only the latest
 * message, and at a fixed rate computes and publishes a full actuation command
 * on /sim_in:
 *   - lateral:      lookahead point + proportional law on the lateral error -> steering angle
 *   - longitudinal: proportional law on the speed error -> throttle or brake pressures
 *   - gearshift:    two fixed engine speed thresholds -> one gear up or one gear down
 *
 * The reference to follow is a track centre line (or racing line) read once at
 * startup from a csv file.
 */
class ControlNode : public rclcpp::Node {
private:

    /******************************************************************************************************************
     *                                                 SUBSCRIBERS
     *****************************************************************************************************************/
    // Simulator state (pose, speeds, engine, brakes, ...)
    rclcpp::Subscription<custom_msgs::msg::SimOut>::SharedPtr sub_sim_out_{nullptr};

    /******************************************************************************************************************
     *                                                  PUBLISHERS
    *****************************************************************************************************************/
    // Actuation command sent back to the simulator
    rclcpp::Publisher<custom_msgs::msg::SimIn>::SharedPtr pub_command_{nullptr};

    /******************************************************************************************************************
     *                                                    TIMERS
     *****************************************************************************************************************/
    // Drives the main loop at control_rate_hz_
    rclcpp::TimerBase::SharedPtr timer_{nullptr};

    /******************************************************************************************************************
     *                                               CALLBACK GROUPS
     *****************************************************************************************************************/
    // Subscription and timer live in two separate mutually exclusive groups: each of the two
    // callbacks never runs concurrently with itself, and the two can be spun in parallel by a
    // multi threaded executor (the standalone executor currently spins them on a single thread).
    rclcpp::CallbackGroup::SharedPtr sub_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::CallbackGroup::SharedPtr timer_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    /******************************************************************************************************************
     *                                                  MESSAGES
     *****************************************************************************************************************/
    // Simulation output
    void SimOutCbk(const custom_msgs::msg::SimOut::SharedPtr msg);

    custom_msgs::msg::SimOut::SharedPtr sim_out_msg_{nullptr}; // Latest state received, null until the first message
    std::mutex sim_out_msg_mutex_;                             // Guards sim_out_msg_, written and read by two threads

    /******************************************************************************************************************
     *                                                  ATTRIBUTES
     *****************************************************************************************************************/
    // Clock
    rclcpp::Clock::SharedPtr clock_ = get_clock();

    // Track: reference line loaded once at startup
    Track track_;

    // Constants loaded once from constants.param.yaml
    VehicleConstants vehicle_;
    double control_rate_hz_{0.0}; // [Hz] Main loop rate

    /******************************************************************************************************************
     *                                               PRIVATE METHODS
     *****************************************************************************************************************/
    /**
     * @brief Main loop: reads the latest state, computes the commands and publishes them.
     */
    void TimerLoop();
    
    /**
     * @brief Steering command from the vehicle pose
     * @param t_x  CoG position in the ENU frame
     * @param t_y  CoG position in the ENU frame
     * @param t_heading Vehicle heading in the ENU frame
     */
    LateralCmd ComputeLateralCmd(double t_x, double t_y, double t_heading);

    /**
     * @brief Longitudinal command from the vehicle state
     * @param t_x  CoG position in the ENU frame
     * @param t_y  CoG position in the ENU frame
     * @param t_vx          [m/s] Longitudinal speed
     * @param t_engine_rpm  [rpm] Engine speed, drives the gearshift
     * @param t_gear        [#]   Gear currently engaged
     */
    LongitudinalCmd ComputeLongitudinalCmd(double t_x, double t_y, double t_vx, double t_engine_rpm, std::int64_t t_gear);

public:

    /******************************************************************************************************************
     *                                               PUBLIC METHODS
     *****************************************************************************************************************/
    explicit ControlNode(const rclcpp::NodeOptions &node_options);
    ~ControlNode() override;
};

} // namespace control
