#pragma once

// ######################### Standard Libraries ###########################
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <mutex>
#include <string>
#include <vector>

// ############################ Local Headers #############################
#include "datatypes.hpp"

// ############################### Messages ###############################
#include "custom_msgs/msg/sim_in.hpp"
#include "custom_msgs/msg/sim_out.hpp"

namespace control {

// Vehicle state used by the controllers (unpacked from SimOut once per cycle).
struct VehicleState {
  double x = 0.0, y = 0.0;   // [m]     CoG position, ENU frame
  double heading = 0.0;      // [rad]   heading, ENU frame
  double vx = 0.0;           // [m/s]   longitudinal speed
  double omegaz = 0.0;       // [rad/s] yaw rate
  double beta = 0.0;         // [rad]   side slip angle (meaningless at standstill: pi/2)
  double ay = 0.0;           // [m/s^2] lateral acceleration
  double engine_rpm = 0.0;   // [rpm]
  std::int64_t gear = 0;     // [#]     gear engaged
  double wheel_fl = 0.0;     // [rad/s] front wheel speeds (F10 anti-lock)
  double wheel_fr = 0.0;
  double wheel_rl = 0.0;     // [rad/s] rear wheel speeds
  double wheel_rr = 0.0;
};

/**
 * @brief Race controller v1 (Yas Marina). Same node, topics, timer and parameter split as the official baseline.
 *
 *   - lateral:      pure pursuit on the reference line from a 0.06 s predicted pose, curvature feedforward,
 *                   yaw-rate damping; the feedback is limited to a lateral-acceleration budget; steering rate limit
 *   - longitudinal: preview braking (deceleration needed to reach the upcoming reference speeds) with a
 *                   speed-dependent pressure limit (no wheel lock) and a friction ellipse; throttle with
 *                   traction control (side slip + rear wheel slip) and gradual release in fast corners
 *   - gearshift:    per-gear upshift rpm, downshift when the lower gear lands below a target rpm,
 *                   minimum time between two shifts
 * Every number comes from the vehicle tests documented in 01_analysis/vehicle_measurements.md.
 */
class ControlNode : public rclcpp::Node {
private:
    rclcpp::Subscription<custom_msgs::msg::SimOut>::SharedPtr sub_sim_out_{nullptr};
    rclcpp::Publisher<custom_msgs::msg::SimIn>::SharedPtr pub_command_{nullptr};
    rclcpp::TimerBase::SharedPtr timer_{nullptr};

    rclcpp::CallbackGroup::SharedPtr sub_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::CallbackGroup::SharedPtr timer_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    void SimOutCbk(const custom_msgs::msg::SimOut::SharedPtr msg);
    custom_msgs::msg::SimOut::SharedPtr sim_out_msg_{nullptr};
    std::mutex sim_out_msg_mutex_;

    rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);  // F9T: steady clock (system clock may be stepped)

    // Track and constants
    Track track_;
    VehicleConstants vehicle_;
    double control_rate_hz_{0.0};     // [Hz]
    double wheelbase_{0.0};           // [m]   model.wheelbase
    double wheel_radius_{0.0};        // [m]   model.wheel_radius
    std::vector<double> gear_ratios_; // [-]   model.gear_ratios, overall ratio engine/wheel per gear

    // Controller memory (one instance of the node, timer callbacks never overlap)
    std::size_t idx_pred_{0};         // closest index of the predicted pose (search hint)
    std::size_t idx_ego_{0};          // closest index of the actual pose (search hint)
    double steer_cmd_{0.0};           // [rad] last steering command (rate limit)
    double brake_cmd_{0.0};           // [bar] last total brake demand (slew limit)
    double abs_front_{1.0};           // [-]   F10 anti-lock pressure factor, front axle
    double abs_rear_{1.0};            // [-]   F10 anti-lock pressure factor, rear axle
    double throttle_cmd_{0.0};        // [0-1] last throttle command (gradual release)
    double traction_cap_{0.0};        // [0-1] traction-control pedal cap
    std::int64_t gear_cmd_{1};        // [#]   gear command
    double time_{0.0};                // [s]   controller time (ticks / rate)
    double t_last_shift_{-10.0};      // [s]
    std::uint64_t tick_{0};

    // Debug values, written by the compute functions, printed at 1 Hz
    double dbg_n_{0.0}, dbg_vref_{0.0}, dbg_areq_{0.0}, dbg_slip_{0.0};

    void TimerLoop();
    LateralCmd ComputeLateralCmd(const VehicleState &t_state);
    LongitudinalCmd ComputeLongitudinalCmd(const VehicleState &t_state);
    std::int64_t ComputeGear(const VehicleState &t_state);

public:
    explicit ControlNode(const rclcpp::NodeOptions &node_options);
    ~ControlNode() override;
};

} // namespace control
