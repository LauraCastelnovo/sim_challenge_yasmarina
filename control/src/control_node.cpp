// ########################### Header Includes ###########################
#include "control/control_node.hpp"
#include <stdexcept>

namespace control {

/**********************************************************************************************************************
 *                                                   CONSTRUCTOR
 *********************************************************************************************************************/
// Sets up parameters, topics, timer and track. Callbacks only start once an executor spins the node.
ControlNode::ControlNode(const rclcpp::NodeOptions &node_options)
    : rclcpp::Node("control_control", node_options) {

  /******************************************************************************************************************
   *                                                  PARAMETERS
   *****************************************************************************************************************/
  // No defaults: every value must come from the YAML file, or the node throws at startup.
  // Gains are re-read at every step, so they can be tuned live with `ros2 param set`.

  // Lateral control
  declare_parameter<double>("lookahead_distance");
  declare_parameter<double>("steer_gain");
  declare_parameter<double>("steer_limit");

  // Longitudinal control
  declare_parameter<double>("throttle_gain");
  declare_parameter<double>("brake_gain");

  // Gearshift control
  declare_parameter<double>("upshift_rpm");
  declare_parameter<double>("downshift_rpm");

  // Vehicle and node constants. These are read once at startup.
  vehicle_.brake_bias_front   = declare_parameter<double>("vehicle.brake_bias_front");
  vehicle_.max_brake_pressure = declare_parameter<double>("vehicle.max_brake_pressure");
  vehicle_.min_gear           = declare_parameter<std::int64_t>("vehicle.min_gear");
  vehicle_.max_gear           = declare_parameter<std::int64_t>("vehicle.max_gear");
  control_rate_hz_            = declare_parameter<double>("control_rate_hz");

  /******************************************************************************************************************
   *                                                 SUBSCRIBERS
   *****************************************************************************************************************/
  // QoS: only the newest state matters, so a lost sample is replaced, not retransmitted
  auto qos_best_effort = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_best_effort.best_effort();

  // Callback group: separate from the timer's, so both can run in parallel (hence the mutex)
  rclcpp::SubscriptionOptions options;
  options.callback_group = sub_callback_group_;

  // Simulation output
  sub_sim_out_ = create_subscription<custom_msgs::msg::SimOut>(
      "/sim_out", qos_best_effort,
      std::bind(&ControlNode::SimOutCbk, this, std::placeholders::_1), options);

  /******************************************************************************************************************
   *                                                  PUBLISHERS
   *****************************************************************************************************************/
  // Reliable: commands must not be silently dropped
  auto qos_reliable = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_reliable.reliable();

  pub_command_ = create_publisher<custom_msgs::msg::SimIn>("/sim_in", qos_reliable);

  /******************************************************************************************************************
   *                                                    TIMERS
   *****************************************************************************************************************/
  // Period split into seconds and nanoseconds
  const double period = 1.0 / control_rate_hz_;
  const rclcpp::Duration node_period(floor(period), floor((period - floor(period)) * 1e9));

  // With use_sim_time:=true the timer follows simulation time
  timer_ = rclcpp::create_timer(
      this, clock_, node_period, std::bind(&ControlNode::TimerLoop, this), timer_callback_group_);

  /******************************************************************************************************************
   *                                                  ATTRIBUTES
   *****************************************************************************************************************/
  // Track: reference line csv, one row per field, comma separated, in the order X, Y, S, VX
  // A leading $HOME in the path is replaced with the user's home directory
  const std::string reference_line_file = ExpandHome(declare_parameter<std::string>("reference_line_file"));
  std::ifstream infile(reference_line_file);
  if (!infile.is_open()) {
    throw std::runtime_error("Cannot open reference line file: " + reference_line_file);
  }

  // Each call reads the next line of the file
  track_.x  = ReadRow(infile);
  track_.y  = ReadRow(infile);
  track_.vx = ReadRow(infile);

  RCLCPP_INFO(get_logger(), "Reference line loaded: %zu points.", track_.x.size());

  RCLCPP_INFO(get_logger(), "%s node started!", get_name());
}

/**********************************************************************************************************************
 *                                                    DESTRUCTOR
 *********************************************************************************************************************/
ControlNode::~ControlNode() {
  RCLCPP_INFO(get_logger(), "%s destructor!", get_name());
}

/**********************************************************************************************************************
 *                                                    CALLBACKS
 *********************************************************************************************************************/
// Simulation output: only stores the latest message, all the work happens in the timer
void ControlNode::SimOutCbk(const custom_msgs::msg::SimOut::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
  sim_out_msg_ = msg;
}

/**********************************************************************************************************************
 *                                                    MAIN LOOP
 *********************************************************************************************************************/
// Runs at control_rate_hz_: read state, compute commands, publish
void ControlNode::TimerLoop() {
  /******************************************************************************************************************
   *                                                  MESSAGES
   *****************************************************************************************************************/
  // Simulation output: copy the pointer under the lock, released at the closing brace
  custom_msgs::msg::SimOut::SharedPtr sim_out_msg;
  {
    std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
    sim_out_msg = sim_out_msg_;
  }

  // Do not send commands before the simulator has published its first state.
  if (!sim_out_msg) {
    return;
  }

  // Only the fields used by the two controllers are unpacked.
  double x          = sim_out_msg->x;          // [m]   CoG position, ENU frame
  double y          = sim_out_msg->y;          // [m]
  double heading    = sim_out_msg->heading;    // [rad] Heading, ENU frame
  double vx         = sim_out_msg->vx;         // [m/s] Longitudinal speed
  double engine_rpm = sim_out_msg->engine_rpm; // [rpm] Engine speed
  std::int64_t gear = std::llround(sim_out_msg->gear_data); // [#] Gear currently engaged

  /******************************************************************************************************************
   *                                                    COMPUTE
   *****************************************************************************************************************/
  // Lateral control
  LateralCmd lateral_cmd = ComputeLateralCmd(x, y, heading);

  // Longitudinal control
  LongitudinalCmd longitudinal_cmd = ComputeLongitudinalCmd(x, y, vx, engine_rpm, gear);

  /******************************************************************************************************************
   *                                                    PUBLISH
   *****************************************************************************************************************/
  custom_msgs::msg::SimIn command_msg{};

  // Lateral control
  command_msg.steering_cmd = lateral_cmd.steer_angle;

  // Longitudinal control
  command_msg.gear_cmd              = static_cast<double>(longitudinal_cmd.gear);
  command_msg.accelerator_pedal_cmd = longitudinal_cmd.throttle;
  command_msg.brake_fl_cmd          = longitudinal_cmd.brake_pressure_fl;
  command_msg.brake_fr_cmd          = longitudinal_cmd.brake_pressure_fr;
  command_msg.brake_rl_cmd          = longitudinal_cmd.brake_pressure_rl;
  command_msg.brake_rr_cmd          = longitudinal_cmd.brake_pressure_rr;

  // Publish
  pub_command_->publish(command_msg);
}

/**********************************************************************************************************************
 *                                                 PRIVATE METHODS
 *********************************************************************************************************************/
// Steering: proportional to the lateral offset of the reference line, measured ahead of the car
LateralCmd ControlNode::ComputeLateralCmd(double t_x, double t_y, double t_heading) {
  const double lookahead_distance = get_parameter("lookahead_distance").as_double();
  const double steer_gain         = get_parameter("steer_gain").as_double();
  const double steer_limit        = get_parameter("steer_limit").as_double();

  LateralCmd cmd{};

  // Lookahead point: the CoG projected forward along the heading
  const double lookahead_x = t_x + lookahead_distance * std::cos(t_heading);
  const double lookahead_y = t_y + lookahead_distance * std::sin(t_heading);

  const std::size_t closest_idx = track_.FindClosestPoint(lookahead_x, lookahead_y);

  // Lateral error: how far to the left of the lookahead point the reference line sits
  const double lat_error =
      -(track_.x.at(closest_idx) - lookahead_x) * std::sin(t_heading) +
      (track_.y.at(closest_idx) - lookahead_y) * std::cos(t_heading);

  // Proportional law: the line on the left (positive error) asks for a left (positive) steering angle
  cmd.steer_angle = std::clamp(steer_gain * lat_error, -steer_limit, steer_limit);

  return cmd;
}

// Experimental longitudinal control: full throttle, no braking, original automatic gearshift
LongitudinalCmd ControlNode::ComputeLongitudinalCmd(double t_x, double t_y, double t_vx, double t_engine_rpm,
                                                    std::int64_t t_gear) {
  const double upshift_rpm   = get_parameter("upshift_rpm").as_double();
  const double downshift_rpm = get_parameter("downshift_rpm").as_double();

  LongitudinalCmd cmd{};

  // Automatic gearshift: one step up over the engine speed, one step down under it
  cmd.gear = t_gear;

  if (t_engine_rpm >= upshift_rpm) {
    cmd.gear = std::min(cmd.gear + 1, vehicle_.max_gear);
  } else if (t_engine_rpm <= downshift_rpm) {
    cmd.gear = std::max(cmd.gear - 1, vehicle_.min_gear);
  }

  // Maximum acceleration test
  cmd.throttle = 1.0;

  // Brakes completely released
  cmd.brake_pressure_fl = 0.0;
  cmd.brake_pressure_fr = 0.0;
  cmd.brake_pressure_rl = 0.0;
  cmd.brake_pressure_rr = 0.0;

  return cmd;
}

} // namespace control
