// ########################### Header Includes ###########################
#include "control/control_node.hpp"
#include <cmath>
#include <stdexcept>

namespace control {

ControlNode::ControlNode(const rclcpp::NodeOptions &node_options)
    : rclcpp::Node("control_control", node_options) {

  declare_parameter<double>("lookahead_distance");
  declare_parameter<double>("steer_gain");
  declare_parameter<double>("steer_limit");

  declare_parameter<double>("throttle_gain");
  declare_parameter<double>("brake_gain");

  declare_parameter<double>("upshift_rpm");
  declare_parameter<double>("downshift_rpm");

  vehicle_.brake_bias_front   = declare_parameter<double>("vehicle.brake_bias_front");
  vehicle_.max_brake_pressure = declare_parameter<double>("vehicle.max_brake_pressure");
  vehicle_.min_gear           = declare_parameter<std::int64_t>("vehicle.min_gear");
  vehicle_.max_gear           = declare_parameter<std::int64_t>("vehicle.max_gear");
  control_rate_hz_            = declare_parameter<double>("control_rate_hz");

  auto qos_best_effort = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_best_effort.best_effort();

  rclcpp::SubscriptionOptions options;
  options.callback_group = sub_callback_group_;

  sub_sim_out_ = create_subscription<custom_msgs::msg::SimOut>(
      "/sim_out", qos_best_effort,
      std::bind(&ControlNode::SimOutCbk, this, std::placeholders::_1), options);

  auto qos_reliable = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_reliable.reliable();

  pub_command_ = create_publisher<custom_msgs::msg::SimIn>("/sim_in", qos_reliable);

  const double period = 1.0 / control_rate_hz_;
  const rclcpp::Duration node_period(floor(period), floor((period - floor(period)) * 1e9));
  timer_ = rclcpp::create_timer(
      this, clock_, node_period, std::bind(&ControlNode::TimerLoop, this), timer_callback_group_);

  const std::string reference_line_file = ExpandHome(declare_parameter<std::string>("reference_line_file"));
  std::ifstream infile(reference_line_file);
  if (!infile.is_open()) {
    throw std::runtime_error("Cannot open reference line file: " + reference_line_file);
  }

  track_.x  = ReadRow(infile);
  track_.y  = ReadRow(infile);
  track_.vx = ReadRow(infile);

  RCLCPP_INFO(get_logger(), "Reference line loaded: %zu points.", track_.x.size());
  RCLCPP_INFO(get_logger(), "%s node started!", get_name());
}

ControlNode::~ControlNode() {
  RCLCPP_INFO(get_logger(), "%s destructor!", get_name());
}

void ControlNode::SimOutCbk(const custom_msgs::msg::SimOut::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
  sim_out_msg_ = msg;
}

void ControlNode::TimerLoop() {
  custom_msgs::msg::SimOut::SharedPtr sim_out_msg;
  {
    std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
    sim_out_msg = sim_out_msg_;
  }

  if (!sim_out_msg) {
    return;
  }

  double x          = sim_out_msg->x;
  double y          = sim_out_msg->y;
  double heading    = sim_out_msg->heading;
  double vx         = sim_out_msg->vx;
  double engine_rpm = sim_out_msg->engine_rpm;
  std::int64_t gear = std::llround(sim_out_msg->gear_data);

  LateralCmd lateral_cmd           = ComputeLateralCmd(x, y, heading);
  LongitudinalCmd longitudinal_cmd = ComputeLongitudinalCmd(x, y, vx, engine_rpm, gear);

  custom_msgs::msg::SimIn command_msg{};
  command_msg.steering_cmd          = lateral_cmd.steer_angle;
  command_msg.gear_cmd              = static_cast<double>(longitudinal_cmd.gear);
  command_msg.accelerator_pedal_cmd = longitudinal_cmd.throttle;
  command_msg.brake_fl_cmd          = longitudinal_cmd.brake_pressure_fl;
  command_msg.brake_fr_cmd          = longitudinal_cmd.brake_pressure_fr;
  command_msg.brake_rl_cmd          = longitudinal_cmd.brake_pressure_rl;
  command_msg.brake_rr_cmd          = longitudinal_cmd.brake_pressure_rr;

  pub_command_->publish(command_msg);
}

// PD lateral controller with velocity-scaled lookahead: eliminates high-speed zig-zag
LateralCmd ControlNode::ComputeLateralCmd(double t_x, double t_y, double t_heading) {
  const double base_lookahead = get_parameter("lookahead_distance").as_double();
  const double base_gain      = get_parameter("steer_gain").as_double();
  const double steer_limit    = get_parameter("steer_limit").as_double();

  double vx = 0.0;
  {
    std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
    if (sim_out_msg_) {
      vx = sim_out_msg_->vx;
    }
  }

  const double lookahead_distance = std::max(base_lookahead, 0.45 * vx);

  const double lookahead_x = t_x + lookahead_distance * std::cos(t_heading);
  const double lookahead_y = t_y + lookahead_distance * std::sin(t_heading);

  const std::size_t closest_idx = track_.FindClosestPoint(lookahead_x, lookahead_y);

  const double lat_error =
      -(track_.x.at(closest_idx) - lookahead_x) * std::sin(t_heading) +
      (track_.y.at(closest_idx) - lookahead_y) * std::cos(t_heading);

  static double prev_lat_error = 0.0;
  static bool first_call       = true;
  const double dt              = 1.0 / control_rate_hz_;
  const double d_lat_error     = first_call ? 0.0 : (lat_error - prev_lat_error) / dt;
  prev_lat_error               = lat_error;
  first_call                   = false;

  const double kp = (vx > 20.0) ? (base_gain * 0.5) : base_gain;
  const double kd = (vx > 20.0) ? 0.15 : 0.0;

  const double effective_limit = (vx > 20.0) ? 0.05 : steer_limit;

  LateralCmd cmd{};
  cmd.steer_angle = std::clamp(kp * lat_error + kd * d_lat_error, -effective_limit, effective_limit);
  return cmd;
}

// Straight-line top speed test: triggers ONLY on the long back straight (offset 800)
LongitudinalCmd ControlNode::ComputeLongitudinalCmd(double t_x, double t_y, double t_vx, double t_engine_rpm,
                                                    std::int64_t t_gear) {
  const double throttle_gain = get_parameter("throttle_gain").as_double();
  const double brake_gain    = get_parameter("brake_gain").as_double();
  const double upshift_rpm   = get_parameter("upshift_rpm").as_double();
  const double downshift_rpm = get_parameter("downshift_rpm").as_double();

  LongitudinalCmd cmd{};

  // Automatic gearshift
  cmd.gear = t_gear;
  if (t_engine_rpm >= upshift_rpm) {
    cmd.gear = std::min(cmd.gear + 1, vehicle_.max_gear);
  } else if (t_engine_rpm <= downshift_rpm) {
    cmd.gear = std::max(cmd.gear - 1, vehicle_.min_gear);
  }

  // Track and log the maximum speed reached
  static double max_vx = 0.0;
  if (t_vx > max_vx) {
    max_vx = t_vx;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                         "New Top Speed: %.2f m/s (%.1f km/h) | Gear: %ld | RPM: %.0f",
                         max_vx, max_vx * 3.6, cmd.gear, t_engine_rpm);
  }

  const std::size_t closest_idx = track_.FindClosestPoint(t_x, t_y);
  const std::size_t n           = track_.x.size();

  // Require at least 800 straight points (~400m) so it ONLY triggers on the long back straight
  bool on_long_straight = false;
  if (n > 810) {
    auto segment_angle = [&](std::size_t idx) {
      std::size_t i0 = idx % n;
      std::size_t i1 = (idx + 10) % n;
      return std::atan2(track_.y.at(i1) - track_.y.at(i0), track_.x.at(i1) - track_.x.at(i0));
    };

    const double base_angle = segment_angle(closest_idx);
    on_long_straight = true;
    for (std::size_t offset = 200; offset <= 800; offset += 200) {
      const double a    = segment_angle(closest_idx + offset);
      const double diff = std::abs(std::atan2(std::sin(a - base_angle), std::cos(a - base_angle)));
      if (diff > 0.05) {
        on_long_straight = false;
        break;
      }
    }
  }

  // Once triggered on the long straight, latch full-throttle until speed exceeds 80 m/s or braking zone (offset 200)
  static bool test_active        = false;
  static double current_throttle = 0.3;

  if (on_long_straight && t_vx > 15.0) {
    test_active = true;
  }

  // Check if a corner is within 200 points (~100m) to stop the test
  bool corner_near = false;
  if (test_active && n > 210) {
    auto segment_angle = [&](std::size_t idx) {
      std::size_t i0 = idx % n;
      std::size_t i1 = (idx + 10) % n;
      return std::atan2(track_.y.at(i1) - track_.y.at(i0), track_.x.at(i1) - track_.x.at(i0));
    };
    const double a0   = segment_angle(closest_idx);
    const double a200 = segment_angle(closest_idx + 200);
    if (std::abs(std::atan2(std::sin(a200 - a0), std::cos(a200 - a0))) > 0.05) {
      corner_near = true;
      test_active = false;
    }
  }

  if (test_active && !corner_near) {
    RCLCPP_INFO_ONCE(get_logger(), "Long straight detected! Starting full-throttle top speed run...");
    current_throttle = std::min(1.0, current_throttle + 0.005);
    cmd.throttle     = current_throttle;
    return cmd;
  } else {
    current_throttle = 0.3;
  }

  // Normal baseline speed controller through corners and braking zones
  const double speed_error = track_.vx.at(closest_idx) - t_vx;

  if (speed_error >= 0.0) {
    cmd.throttle = std::clamp(throttle_gain * speed_error, 0.0, 1.0);
    return cmd;
  }

  const double brake_demand = std::clamp(-brake_gain * speed_error, 0.0, vehicle_.max_brake_pressure);
  cmd.brake_pressure_fl = vehicle_.brake_bias_front * brake_demand;
  cmd.brake_pressure_fr = vehicle_.brake_bias_front * brake_demand;
  cmd.brake_pressure_rl = (1.0 - vehicle_.brake_bias_front) * brake_demand;
  cmd.brake_pressure_rr = (1.0 - vehicle_.brake_bias_front) * brake_demand;

  return cmd;
}

} // namespace control