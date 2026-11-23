// ########################### Header Includes ###########################
#include "control/control_node.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace control {

namespace {
double g_last_steer_abs = 0.0;
std::size_t g_car_idx   = 0;
bool g_idx_initialized  = false;

std::size_t FindClosestLocal(const std::vector<double> &tx, const std::vector<double> &ty,
                             double x, double y, std::size_t center_idx, bool full_search) {
  const std::size_t n = tx.size();
  if (n == 0) return 0;

  if (full_search) {
    std::size_t best_idx = 0;
    double best_d2 = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < n; ++i) {
      const double dx = tx[i] - x;
      const double dy = ty[i] - y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2  = d2;
        best_idx = i;
      }
    }
    return best_idx;
  }

  // Finestra locale stretta (-30 punti indietro, +80 punti avanti ≈ +40m)
  // per evitare salti tra tratti vicini nella zona di Curva 20 / Start
  const int back_win  = 30;
  const int fwd_win   = 80;
  std::size_t best_idx = center_idx;
  double best_d2 = std::numeric_limits<double>::max();

  for (int offset = -back_win; offset <= fwd_win; ++offset) {
    int raw_i = static_cast<int>(center_idx) + offset;
    while (raw_i < 0) raw_i += static_cast<int>(n);
    const std::size_t idx = static_cast<std::size_t>(raw_i) % n;

    const double dx = tx[idx] - x;
    const double dy = ty[idx] - y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2  = d2;
      best_idx = idx;
    }
  }
  return best_idx;
}
}  // namespace

ControlNode::ControlNode(const rclcpp::NodeOptions &node_options)
    : rclcpp::Node("control_control", node_options) {

  // Lateral control parameters
  declare_parameter<double>("lookahead_distance");
  declare_parameter<double>("lookahead_vel_gain");
  declare_parameter<double>("steer_gain");
  declare_parameter<double>("steer_d_gain");
  declare_parameter<double>("steer_limit");

  // Longitudinal control parameters
  declare_parameter<double>("throttle_gain");
  declare_parameter<double>("throttle_rate_limit");
  declare_parameter<double>("brake_gain");
  declare_parameter<double>("max_brake_ratio");
  declare_parameter<double>("brake_rate_limit");

  // Gearshift parameters
  declare_parameter<double>("upshift_rpm");
  declare_parameter<double>("downshift_rpm");

  // Vehicle and node constants
  vehicle_.brake_bias_front   = declare_parameter<double>("vehicle.brake_bias_front");
  vehicle_.max_brake_pressure = declare_parameter<double>("vehicle.max_brake_pressure");
  vehicle_.min_gear           = declare_parameter<std::int64_t>("vehicle.min_gear");
  vehicle_.max_gear           = declare_parameter<std::int64_t>("vehicle.max_gear");
  control_rate_hz_            = declare_parameter<double>("control_rate_hz");

  // Subscribers
  auto qos_best_effort = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_best_effort.best_effort();

  rclcpp::SubscriptionOptions options;
  options.callback_group = sub_callback_group_;

  sub_sim_out_ = create_subscription<custom_msgs::msg::SimOut>(
      "/sim_out", qos_best_effort,
      std::bind(&ControlNode::SimOutCbk, this, std::placeholders::_1), options);

  // Publishers
  auto qos_reliable = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_reliable.reliable();

  pub_command_ = create_publisher<custom_msgs::msg::SimIn>("/sim_in", qos_reliable);

  // Timers
  const double period = 1.0 / control_rate_hz_;
  const rclcpp::Duration node_period(floor(period), floor((period - floor(period)) * 1e9));
  timer_ = rclcpp::create_timer(
      this, clock_, node_period, std::bind(&ControlNode::TimerLoop, this), timer_callback_group_);

  // Load reference line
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

  // Aggiorna l'indice locale dell'auto sulla pista
  g_car_idx = FindClosestLocal(track_.x, track_.y, x, y, g_car_idx, !g_idx_initialized);
  g_idx_initialized = true;

  LateralCmd lateral_cmd           = ComputeLateralCmd(x, y, heading);
  g_last_steer_abs                 = std::abs(lateral_cmd.steer_angle);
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

// Smooth Pure Pursuit lateral controller with local path tracking & steering rate limiter
LateralCmd ControlNode::ComputeLateralCmd(double t_x, double t_y, double t_heading) {
  const double steer_limit = get_parameter("steer_limit").as_double();
  const double dt          = 1.0 / control_rate_hz_;

  double vx = 0.0;
  {
    std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
    if (sim_out_msg_) {
      vx = sim_out_msg_->vx;
    }
  }

  // Distanza di lookahead Pure Pursuit proporzionale alla velocità
  const double lookahead_dist = std::clamp(7.5 + 0.35 * vx, 7.5, 30.0);

  // Avanza lungo la traiettoria partendo da g_car_idx finché non raggiunge lookahead_dist
  const std::size_t n_pts = track_.x.size();
  std::size_t target_idx  = g_car_idx;
  double accum_dist       = 0.0;

  for (std::size_t step = 0; step < 300; ++step) {
    const std::size_t idx_curr = (g_car_idx + step) % n_pts;
    const std::size_t idx_next = (g_car_idx + step + 1) % n_pts;
    accum_dist += std::hypot(track_.x[idx_next] - track_.x[idx_curr],
                             track_.y[idx_next] - track_.y[idx_curr]);
    target_idx = idx_next;
    if (accum_dist >= lookahead_dist) {
      break;
    }
  }

  // Angolo verso il punto target (Pure Pursuit)
  const double dx_target = track_.x[target_idx] - t_x;
  const double dy_target = track_.y[target_idx] - t_y;
  const double actual_ld = std::max(std::hypot(dx_target, dy_target), 1.0);

  double alpha = std::atan2(dy_target, dx_target) - t_heading;
  while (alpha > M_PI)  alpha -= 2.0 * M_PI;
  while (alpha < -M_PI) alpha += 2.0 * M_PI;

  constexpr double kWheelbase = 2.9;
  const double raw_steer = 0.75 * std::atan2(2.0 * kWheelbase * std::sin(alpha), actual_ld);

  double dynamic_limit = steer_limit;
  if (vx < 10.0) {
    dynamic_limit = std::min(steer_limit, 0.14);
  } else if (vx > 20.0) {
    dynamic_limit = std::min(steer_limit, 1.5 / (vx + 4.0));
  }

  const double target_steer = std::clamp(raw_steer, -dynamic_limit, dynamic_limit);

  static double filtered_steer = 0.0;
  const double max_steer_rate  = (vx > 25.0) ? 0.45 : 0.90;
  const double max_delta       = max_steer_rate * dt;

  const double rate_limited = std::clamp(target_steer, filtered_steer - max_delta, filtered_steer + max_delta);
  filtered_steer            = 0.65 * filtered_steer + 0.35 * rate_limited;

  LateralCmd cmd{};
  cmd.steer_angle = filtered_steer;
  return cmd;
}

// Race-ready longitudinal controller with Launch/Traction Control & Lookahead Braking
LongitudinalCmd ControlNode::ComputeLongitudinalCmd(double t_x, double t_y, double t_vx, double t_engine_rpm,
                                                    std::int64_t t_gear) {
  (void)t_x;
  (void)t_y;

  const double throttle_gain       = get_parameter("throttle_gain").as_double();
  const double throttle_rate_limit = get_parameter("throttle_rate_limit").as_double();
  const double brake_gain          = get_parameter("brake_gain").as_double();
  const double max_brake_ratio     = get_parameter("max_brake_ratio").as_double();
  const double brake_rate_limit    = get_parameter("brake_rate_limit").as_double();
  const double upshift_rpm         = get_parameter("upshift_rpm").as_double();
  const double downshift_rpm       = get_parameter("downshift_rpm").as_double();

  const double dt = 1.0 / control_rate_hz_;

  LongitudinalCmd cmd{};

  // Automatic gearshift
  cmd.gear = t_gear;
  if (t_engine_rpm >= upshift_rpm) {
    cmd.gear = std::min(cmd.gear + 1, vehicle_.max_gear);
  } else if (t_engine_rpm <= downshift_rpm) {
    cmd.gear = std::max(cmd.gear - 1, vehicle_.min_gear);
  }

  // Lookahead sulla velocità target partendo da g_car_idx
  const std::size_t n_pts       = track_.x.size();
  const std::size_t horizon_pts = static_cast<std::size_t>(std::clamp(t_vx * 0.9, 8.0, 55.0));
  constexpr double kSpeedScale = 0.85;
double target_vx = track_.vx[g_car_idx] * kSpeedScale;
for (std::size_t k = 1; k <= horizon_pts; ++k) {
const double v_ahead = track_.vx[(g_car_idx + k) % n_pts] * kSpeedScale;
if (v_ahead < target_vx) {
target_vx = v_ahead;
}
}
const double speed_error = target_vx - t_vx;
static double current_throttle = 0.0;
static double current_brake    = 0.0;
if (speed_error >= 0.0) {
const double speed_traction_cap   = std::clamp(0.40 + 0.025 * t_vx, 0.40, 1.0);
const double steer_traction_cap   = std::clamp(1.0 - 2.6 * g_last_steer_abs, 0.30, 1.0);
const double max_allowed_throttle = std::min(speed_traction_cap, steer_traction_cap);
const double raw_throttle   = std::clamp(throttle_gain * speed_error, 0.0, max_allowed_throttle);
const double effective_rate = (t_vx < 15.0) ? std::min(throttle_rate_limit, 0.32) : throttle_rate_limit;
current_throttle = std::clamp(raw_throttle, 0.0, current_throttle + effective_rate * dt);
current_brake    = 0.0;
cmd.throttle     = current_throttle;
return cmd;
}
// Modulated braking
current_throttle              = 0.0;
const double max_safe_brake   = max_brake_ratio * vehicle_.max_brake_pressure;
const double raw_brake_demand = std::clamp(-brake_gain * speed_error, 0.0, max_safe_brake);
current_brake                 = std::clamp(raw_brake_demand, 0.0, current_brake + brake_rate_limit * dt);
cmd.brake_pressure_fl = vehicle_.brake_bias_front * current_brake;
cmd.brake_pressure_fr = vehicle_.brake_bias_front * current_brake;
cmd.brake_pressure_rl = (1.0 - vehicle_.brake_bias_front) * current_brake;
cmd.brake_pressure_rr = (1.0 - vehicle_.brake_bias_front) * current_brake;
return cmd;
}
}  // namespace control