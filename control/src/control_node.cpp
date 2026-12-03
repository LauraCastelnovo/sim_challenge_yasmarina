// ########################### Header Includes ###########################
#include "control/control_node.hpp"
#include <stdexcept>

namespace control {

namespace {
// Tunable parameters (parameters.param.yaml). No defaults: every value must come from the YAML file.
// They are re-read at every step, so they can be tuned live with `ros2 param set` during development.
const char *const kDoubleParams[] = {
    // lateral
    "lookahead_time", "lookahead_min", "lookahead_max", "steer_limit", "steer_rate_limit",
    "state_prediction_time", "yaw_damp_gain", "fb_accel_budget",
    // throttle and traction control
    "throttle_kp", "throttle_base", "throttle_base_slope", "beta_cap_start", "beta_cap_end", "beta_min_speed",
    "cap_min", "cap_rise_rate", "slip_limit", "slip_gain", "release_ay", "release_rate",
    // braking
    "preview_time", "preview_min", "preview_max", "brake_onset_decel", "brake_speed_tol", "brake_ff_gain",
    "brake_gain", "ellipse_mu", "ellipse_room_min", "brake_max_total", "brake_front_base", "brake_front_slope",
    "brake_slew_rate", "brake_lead_time", "preview_trigger_decel",
    // gearshift
    "upshift_rpm_low", "upshift_rpm", "downshift_target_rpm", "shift_min_interval"};
}  // namespace

/**********************************************************************************************************************
 *                                                   CONSTRUCTOR
 *********************************************************************************************************************/
ControlNode::ControlNode(const rclcpp::NodeOptions &node_options)
    : rclcpp::Node("control_control", node_options) {
  for (const char *name : kDoubleParams) {
    declare_parameter<double>(name);
  }
  // X1-X3 (11-29, race controller v2 = teammate v47 + these switches). Defaults = teammate behaviour (all off).
  declare_parameter<double>("lowgear_exit_enable", 0.0);  // X1 [0/1]
  declare_parameter<double>("lowgear_ay_start", 11.8);    // X1 [m/s^2] 1.2 g: limit starts
  declare_parameter<double>("lowgear_ay_full", 16.7);     // X1 [m/s^2] 1.7 g: cap reaches lowgear_cap_min
  declare_parameter<double>("lowgear_cap_min", 0.30);     // X1 [-]
  declare_parameter<double>("lowgear_rise_rate", 1.5);    // X1 [1/s] pedal rise rate limit above lowgear_ay_start
  declare_parameter<double>("full_throttle_enable", 0.0); // X2 [0/1]
  declare_parameter<double>("full_aprof_min", 1.0);       // X2 [m/s^2] profile acceleration ahead above this
  declare_parameter<double>("full_ay_max", 9.8);          // X2 [m/s^2] only below this lateral acceleration
  declare_parameter<double>("full_err_min", 0.0);         // X2 [m/s] only when the car is below the reference
  declare_parameter<double>("preview_err_max", 1.0e9);    // X3 [m/s] preview braking only if err_a < this
  declare_parameter<double>("thr_preview_time", 0.0);     // F4a [s] throttle P-term uses the reference v*this ahead (0 = at the car)
  declare_parameter<double>("thr_preview_min_gear", 1.0); // F4c [#] throttle preview only from this gear
  declare_parameter<double>("thr_preview_ay_max", 1.0e9); // F4c [m/s^2] throttle preview only below this |ay|
  declare_parameter<double>("ellipse_ref_time", -1.0);    // F5 [s] ellipse also on v^2*|kappa_ref| up to v*this ahead (<0 = off)
  declare_parameter<double>("brake_release_rate", 0.0);   // F4b [bar/s] brake demand decrease rate (0 = brake_slew_rate)
  declare_parameter<double>("full_lookahead_time", 0.0);  // F6 [s] X2 full pedal only if the profile still accelerates v*this ahead (0 = off)
  declare_parameter<double>("gear_hold_ay", 1.0e9);
  // F10 (FT22, C6 entry with braking 20: both front wheels locked at 153 km/h and stayed locked, no steering):
  // anti-lock per axle. Braking slip = (v - wheel speed * radius) / v; above abs_slip the axle pressure factor falls at
  // abs_release_rate (down to 0, so a locked wheel can spin up again), below it rises again at abs_recover_rate.
  declare_parameter<double>("abs_enable", 0.0);           // F10 [0/1]
  declare_parameter<double>("abs_slip", 0.10);            // F10 [-]   braking slip threshold
  declare_parameter<double>("abs_release_rate", 10.0);    // F10 [1/s] factor decrease rate above the threshold
  declare_parameter<double>("abs_recover_rate", 4.0);     // F10 [1/s] factor increase rate below the threshold
  declare_parameter<double>("abs_min_speed", 5.0);        // F10 [m/s] inactive below this speed       // F8 [m/s^2] no gear change while |ay| > this (upshift still at the limiter); 1e9 = off

  // Official vehicle and node constants (constants.param.yaml, values unchanged)
  vehicle_.brake_bias_front   = declare_parameter<double>("vehicle.brake_bias_front");
  vehicle_.max_brake_pressure = declare_parameter<double>("vehicle.max_brake_pressure");
  vehicle_.min_gear           = declare_parameter<std::int64_t>("vehicle.min_gear");
  vehicle_.max_gear           = declare_parameter<std::int64_t>("vehicle.max_gear");
  control_rate_hz_            = declare_parameter<double>("control_rate_hz");
  // Our additions to constants.param.yaml (model.*): measured / read from the simulator, fixed at startup
  wheelbase_    = declare_parameter<double>("model.wheelbase");
  wheel_radius_ = declare_parameter<double>("model.wheel_radius");
  gear_ratios_  = declare_parameter<std::vector<double>>("model.gear_ratios");
  const auto smooth_half = declare_parameter<std::int64_t>("model.curvature_smooth_half");
  if (static_cast<std::int64_t>(gear_ratios_.size()) < vehicle_.max_gear) {
    throw std::runtime_error("model.gear_ratios needs one ratio per gear");
  }

  auto qos_best_effort = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_best_effort.best_effort();
  rclcpp::SubscriptionOptions options;
  options.callback_group = sub_callback_group_;
  sub_sim_out_ = create_subscription<custom_msgs::msg::SimOut>(
      "/sim_out", qos_best_effort, std::bind(&ControlNode::SimOutCbk, this, std::placeholders::_1), options);

  auto qos_reliable = rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_LAST, 1));
  qos_reliable.reliable();
  pub_command_ = create_publisher<custom_msgs::msg::SimIn>("/sim_in", qos_reliable);

  const double period = 1.0 / control_rate_hz_;
  const rclcpp::Duration node_period(floor(period), floor((period - floor(period)) * 1e9));
  timer_ = rclcpp::create_timer(this, clock_, node_period, std::bind(&ControlNode::TimerLoop, this), timer_callback_group_);

  // Track: reference line csv, rows X, Y, VX
  const std::string reference_line_file = ExpandHome(declare_parameter<std::string>("reference_line_file"));
  std::ifstream infile(reference_line_file);
  if (!infile.is_open()) {
    throw std::runtime_error("Cannot open reference line file: " + reference_line_file);
  }
  track_.x  = ReadRow(infile);
  track_.y  = ReadRow(infile);
  track_.vx = ReadRow(infile);
  if (track_.x.size() < 10 || track_.x.size() != track_.y.size() || track_.x.size() != track_.vx.size()) {
    throw std::runtime_error("Reference line rows are missing or have different lengths");
  }
  track_.BuildGeometry(static_cast<std::size_t>(smooth_half));

  RCLCPP_INFO(get_logger(), "Reference line loaded: %zu points, %.1f m (%s)", track_.Size(), track_.length,
              reference_line_file.c_str());
  RCLCPP_INFO(get_logger(), "%s node started (race controller v1)", get_name());
}

ControlNode::~ControlNode() { RCLCPP_INFO(get_logger(), "%s destructor!", get_name()); }

void ControlNode::SimOutCbk(const custom_msgs::msg::SimOut::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
  sim_out_msg_ = msg;
}

/**********************************************************************************************************************
 *                                                    MAIN LOOP
 *********************************************************************************************************************/
void ControlNode::TimerLoop() {
  custom_msgs::msg::SimOut::SharedPtr m;
  {
    std::lock_guard<std::mutex> lock(sim_out_msg_mutex_);
    m = sim_out_msg_;
  }
  if (!m) {
    return;
  }
  const double dt = 1.0 / control_rate_hz_;
  time_ += dt;
  ++tick_;

  // NOTE: SimOut s, n, lap_time and engine_torque are always 0 with this simulator: only the ENU pose is used.
  VehicleState st;
  st.x = m->x; st.y = m->y; st.heading = m->heading; st.vx = m->vx; st.omegaz = m->omegaz;
  st.beta = m->beta; st.ay = m->ay; st.engine_rpm = m->engine_rpm; st.gear = std::llround(m->gear_data);
  st.wheel_fl = m->wheel_fl; st.wheel_fr = m->wheel_fr;
  st.wheel_rl = m->wheel_rl; st.wheel_rr = m->wheel_rr;

  const LateralCmd lat       = ComputeLateralCmd(st);
  LongitudinalCmd lon        = ComputeLongitudinalCmd(st);
  lon.gear                   = ComputeGear(st);

  custom_msgs::msg::SimIn cmd{};
  cmd.steering_cmd          = lat.steer_angle;
  cmd.gear_cmd              = static_cast<double>(lon.gear);
  cmd.accelerator_pedal_cmd = lon.throttle;
  cmd.brake_fl_cmd          = lon.brake_pressure_fl;
  cmd.brake_fr_cmd          = lon.brake_pressure_fr;
  cmd.brake_rl_cmd          = lon.brake_pressure_rl;
  cmd.brake_rr_cmd          = lon.brake_pressure_rr;
  pub_command_->publish(cmd);

  if (tick_ % static_cast<std::uint64_t>(control_rate_hz_) == 0) { // 1 Hz debug line
    RCLCPP_INFO(get_logger(),
                "s=%.0f v=%.1f vref=%.1f n=%.2f aprof=%.1f steer=%.3f thr=%.2f brk=%.0f g=%ld rpm=%.0f beta=%.3f slip=%.3f",
                track_.s[idx_ego_], st.vx * 3.6, dbg_vref_ * 3.6, dbg_n_, dbg_areq_, lat.steer_angle, lon.throttle,
                brake_cmd_, static_cast<long>(lon.gear), st.engine_rpm, st.beta, dbg_slip_);
  }
}

/**********************************************************************************************************************
 *                                                 LATERAL CONTROL
 *********************************************************************************************************************/
// Pure pursuit + curvature feedforward + yaw damping, the law of the vehicle test driver (02_tools/perf_driver.py)
// that drove every Yas test run up to 282 km/h within 0.81 m of the line.
LateralCmd ControlNode::ComputeLateralCmd(const VehicleState &t_state) {
  const double dt          = 1.0 / control_rate_hz_;
  const double pred        = get_parameter("state_prediction_time").as_double();
  const double steer_limit = get_parameter("steer_limit").as_double();
  const double v           = std::max(t_state.vx, 0.0);

  // Predicted pose: compensates the measured 0.05 s steering delay (S1_STEP80_003)
  const double hp = t_state.heading + t_state.omegaz * pred;
  const double xp = t_state.x + v * std::cos(t_state.heading) * pred;
  const double yp = t_state.y + v * std::sin(t_state.heading) * pred;
  idx_pred_       = track_.FindClosestPointNear(xp, yp, idx_pred_);
  const double k_here = track_.kappa[idx_pred_];

  // Pure pursuit target, lookahead proportional to speed
  const double ld = std::clamp(get_parameter("lookahead_time").as_double() * v,
                               get_parameter("lookahead_min").as_double(), get_parameter("lookahead_max").as_double());
  std::size_t j = idx_pred_;
  double acc    = 0.0;
  for (std::size_t k = 0; k < 2000 && acc < ld; ++k) {
    const std::size_t jn = track_.Next(j);
    acc += std::hypot(track_.x[jn] - track_.x[j], track_.y[jn] - track_.y[j]);
    j = jn;
  }
  const double alpha = WrapAngle(std::atan2(track_.y[j] - yp, track_.x[j] - xp) - hp);
  const double d_pp  = std::atan2(2.0 * wheelbase_ * std::sin(alpha), ld);
  const double d_ff  = std::atan(wheelbase_ * k_here);
  // Feedback = position correction of pure pursuit + yaw-rate damping, limited to the lateral acceleration
  // budget at the current speed (delta = a*L/v^2): at high speed a large feedback angle would ask for many g.
  const double d_yaw   = get_parameter("yaw_damp_gain").as_double() * (v * k_here - t_state.omegaz);
  const double d_pp_fb = d_pp - d_ff;
  const double budget  = std::min(steer_limit, get_parameter("fb_accel_budget").as_double() * wheelbase_ / std::max(v * v, 1.0));
  const double d_fb    = std::clamp(d_pp_fb, -budget, budget) + std::clamp(d_yaw, -0.08, 0.08);
  const double delta   = std::clamp(d_ff + d_fb, -steer_limit, steer_limit);

  const double rate = get_parameter("steer_rate_limit").as_double() * dt;
  steer_cmd_ += std::clamp(delta - steer_cmd_, -rate, rate);

  LateralCmd cmd{};
  cmd.steer_angle = steer_cmd_;
  return cmd;
}

/**********************************************************************************************************************
 *                                              LONGITUDINAL CONTROL
 *********************************************************************************************************************/
LongitudinalCmd ControlNode::ComputeLongitudinalCmd(const VehicleState &t_state) {
  const double dt = 1.0 / control_rate_hz_;
  const double v  = std::max(t_state.vx, 0.0);
  auto P          = [this](const char *n) { return get_parameter(n).as_double(); };

  idx_ego_                   = track_.FindClosestPointNear(t_state.x, t_state.y, idx_ego_);
  const TrackProjection ego  = track_.Project(t_state.x, t_state.y, idx_ego_);
  const double speed_error   = ego.vx - v;
  dbg_n_    = ego.n;
  dbg_vref_ = ego.vx;

  // ---- profile braking curve just ahead (B2) ----
  // RC1_V06_1124_2327: braking on the 2 s preview alone made the car brake gently or coast long before the
  // profile's braking point (56.7 s of the lap braking while already > 3 km/h below the reference). Now the car
  // follows the profile's own deceleration from the point v*brake_lead_time ahead (brake build-up lag), and only
  // once it has reached the braking curve. The long preview stays as a safety net for a car ABOVE the curve.
  const double spacing = track_.length / static_cast<double>(track_.Size());
  const double lead    = v * P("brake_lead_time") + 1.0;
  const std::size_t ia = track_.Next(idx_ego_, static_cast<std::size_t>(lead / spacing));
  const std::size_t ib = track_.Next(ia, static_cast<std::size_t>(10.0 / spacing));
  const double vref_a  = track_.vx[ia];
  const double a_prof  = (track_.vx[ib] * track_.vx[ib] - vref_a * vref_a) / (2.0 * 10.0);  // profile decel ahead
  const double err_a   = vref_a - v;                                                       // > 0: car below the curve
  const double tol     = P("brake_speed_tol");
  const bool in_brake_zone = a_prof < -P("brake_onset_decel") && err_a < tol;

  // safety preview: the deceleration needed now to reach every upcoming reference speed in time
  const double horizon = std::clamp(v * P("preview_time"), P("preview_min"), P("preview_max"));
  double a_req         = 0.0;
  for (double d = 2.0; d <= horizon; d += 2.0) {
    const double vj   = track_.vx[track_.Next(idx_ego_, static_cast<std::size_t>(d / spacing))];
    a_req             = std::min(a_req, (vj * vj - v * v) / (2.0 * d));
  }
  dbg_areq_ = a_prof;

  // ---- braking ----
  double brake_target = 0.0;
  // X3: the preview is a safety net for a car ABOVE the curve; FT1 (C12): it kept braking 122 bar with the car
  // already 12 km/h below the reference. preview_err_max = 1e9 -> teammate behaviour.
  const bool preview_brake = a_req < -P("preview_trigger_decel") && err_a < P("preview_err_max");
  if (in_brake_zone || err_a < -tol || preview_brake) {
    const double on_curve = std::clamp(1.0 - err_a / tol, 0.0, 1.0);      // 1 on/above the curve, 0 at tol below
    brake_target = P("brake_ff_gain") * std::max(0.0, -a_prof) * on_curve + P("brake_gain") * std::max(0.0, -err_a);
    if (preview_brake) {
      brake_target = std::max(brake_target, P("brake_ff_gain") * (-a_req));
    }
    // friction ellipse: braking and cornering share the tyre (Monza: braking in the corner stole lateral grip)
    // F5 (FT11, C12): braking into the turn-in kept the car from turning, so the MEASURED |ay| stayed ~0 and the
    // ellipse did not reduce the brake. Use also the lateral acceleration the reference asks for: v^2*|kappa| up to
    // v*ellipse_ref_time ahead. ellipse_ref_time < 0 -> teammate behaviour (measured |ay| only).
    double ay_ell = std::abs(t_state.ay);
    if (P("ellipse_ref_time") >= 0.0) {
      const std::size_t steps = static_cast<std::size_t>(v * P("ellipse_ref_time") / spacing) + 1;
      double kmax = 0.0;
      for (std::size_t q = 0; q <= steps; ++q) {
        kmax = std::max(kmax, std::abs(track_.kappa[track_.Next(idx_ego_, q)]));
      }
      ay_ell = std::max(ay_ell, v * v * kmax);
    }
    const double ratio = std::clamp(ay_ell / (P("ellipse_mu") * kGravity), 0.0, 1.0);
    brake_target *= std::max(P("ellipse_room_min"), std::sqrt(1.0 - ratio * ratio));
    // speed-dependent limit: front pressure per wheel <= base + slope*v[km/h] avoids front wheel lock
    // (60 bar locks < 50 km/h, 72 bar < 100 km/h, 90 bar < 150 km/h; 51 bar never: S4_B120, S4_B150, B1, B2)
    const double cap = std::min(P("brake_max_total"),
                                (P("brake_front_base") + P("brake_front_slope") * v * 3.6) / vehicle_.brake_bias_front);
    brake_target = std::clamp(brake_target, 0.0, cap);
  }
  // F4b: release faster than build-up (measured FT6: wheel pressure follows a release in ~0.07 s; at 600 bar/s
  // our own slew took ~0.2 s to release 115 bar). brake_release_rate = 0 -> teammate behaviour.
  const double slew = P("brake_slew_rate") * dt;
  const double rel  = (P("brake_release_rate") > 0.0 ? P("brake_release_rate") : P("brake_slew_rate")) * dt;
  brake_cmd_ += std::clamp(brake_target - brake_cmd_, -rel, slew);
  brake_cmd_ = std::max(brake_cmd_, 0.0);

  LongitudinalCmd cmd{};
  if (brake_cmd_ > 0.5) {
    throttle_cmd_  = 0.0;
    traction_cap_  = std::min(traction_cap_, 0.90);  // TC handles slip/beta in real time
    const double b = std::min(brake_cmd_, vehicle_.max_brake_pressure);
    cmd.brake_pressure_fl = cmd.brake_pressure_fr = vehicle_.brake_bias_front * b;   // [bar]
    cmd.brake_pressure_rl = cmd.brake_pressure_rr = (1.0 - vehicle_.brake_bias_front) * b;
    // F10 anti-lock (off by default)
    const double vabs = std::max(t_state.vx, 0.0);
    if (P("abs_enable") > 0.5 && vabs > P("abs_min_speed")) {
      const double sf = (vabs - 0.5 * (t_state.wheel_fl + t_state.wheel_fr) * wheel_radius_) / vabs;
      const double sr = (vabs - 0.5 * (t_state.wheel_rl + t_state.wheel_rr) * wheel_radius_) / vabs;
      abs_front_ = std::clamp(abs_front_ + (sf > P("abs_slip") ? -P("abs_release_rate") : P("abs_recover_rate")) * dt, 0.0, 1.0);
      abs_rear_  = std::clamp(abs_rear_  + (sr > P("abs_slip") ? -P("abs_release_rate") : P("abs_recover_rate")) * dt, 0.0, 1.0);
      // F10b (FT31: releasing only the front axle at the C6 entry left the rear braking alone, side slip 0.10):
      // one factor for both axles, so the front/rear brake balance stays as set
      const double f = std::min(abs_front_, abs_rear_);
      cmd.brake_pressure_fl *= f; cmd.brake_pressure_fr *= f;
      cmd.brake_pressure_rl *= f; cmd.brake_pressure_rr *= f;
    } else {
      abs_front_ = abs_rear_ = 1.0;
    }
    return cmd;
  }
  abs_front_ = abs_rear_ = 1.0;

  // ---- throttle: speed-dependent base pedal + proportional term ----
  const double a_ff = std::max(0.0, a_prof) * 0.040;
  // F4a: pedal -> acceleration delay measured 0.23 s median (FT6, actuator_delay.py; Monza 0.2 s): the P-term
  // uses the reference speed v*thr_preview_time ahead. thr_preview_time = 0 -> teammate behaviour.
  double speed_error_thr = speed_error;
  // F4c (after FT7, spin at the C5 exit in 1st gear at 1.5 g): preview only in higher gears and at low lateral load
  if (P("thr_preview_time") > 0.0 && static_cast<double>(t_state.gear) >= P("thr_preview_min_gear") &&
      std::abs(t_state.ay) < P("thr_preview_ay_max")) {
    const std::size_t ip = track_.Next(idx_ego_, static_cast<std::size_t>(v * P("thr_preview_time") / spacing));
    speed_error_thr      = track_.vx[ip] - v;
  }
  double thr = std::clamp(P("throttle_base") + P("throttle_base_slope") * v + a_ff + P("throttle_kp") * speed_error_thr, 0.0, 1.0);
  if (in_brake_zone) {
    thr = std::min(thr, P("throttle_base") + P("throttle_base_slope") * v);  // no acceleration inside a braking zone
  }
  // X2: full pedal where the profile accelerates, the car is below it and the car is calm (FT2: 65 s per lap
  // below the reference with partial pedal). Traction control and X1 below still limit the pedal.
  // F6 (FT13R1, C3 entry): with brake_lead_time 0.10 s the X2 test above looks only ~0.1 s ahead, while the pedal
  // acts 0.23 s late (FT6): full pedal lasted into the braking zone and the car reached C3 17 km/h above the
  // reference. full_lookahead_time > 0: full pedal also requires the profile to accelerate v*full_lookahead_time ahead.
  bool full_ahead_ok = true;
  if (P("full_lookahead_time") > 0.0) {
    const std::size_t ja = track_.Next(idx_ego_, static_cast<std::size_t>((v * P("full_lookahead_time") + 1.0) / spacing));
    const std::size_t jb = track_.Next(ja, static_cast<std::size_t>(10.0 / spacing));
    const double a_far   = (track_.vx[jb] * track_.vx[jb] - track_.vx[ja] * track_.vx[ja]) / (2.0 * 10.0);
    full_ahead_ok        = a_far > P("full_aprof_min");
  }
  if (P("full_throttle_enable") > 0.5 && !in_brake_zone && v > P("beta_min_speed") && a_prof > P("full_aprof_min") &&
      full_ahead_ok && speed_error > P("full_err_min") && std::abs(t_state.ay) < P("full_ay_max") &&
      std::abs(t_state.beta) < P("beta_cap_start")) {
    thr = 1.0;
  }

  // ---- traction control (test driver law, K04 + S4_ACC_U7800_B120: rear slip 0.06) ----
  double target = 1.0;
  if (v > P("beta_min_speed")) {
    const double w = std::clamp((std::abs(t_state.beta) - P("beta_cap_start")) / (P("beta_cap_end") - P("beta_cap_start")), 0.0, 1.0);
    target = 1.0 - (1.0 - P("cap_min")) * w;
  }
  const double slip = ((t_state.wheel_rl + t_state.wheel_rr) * 0.5 * wheel_radius_ - v) / std::max(v, 3.0);
  dbg_slip_ = slip;
  if (slip > P("slip_limit")) {
    target = std::min(target, std::max(P("cap_min"), 1.0 - P("slip_gain") * (slip - P("slip_limit"))));
  }
  traction_cap_ = (target < traction_cap_) ? target : std::min(target, traction_cap_ + P("cap_rise_rate") * dt);
  thr           = std::min(thr, traction_cap_);

  // X1: gears 1-2 at high lateral acceleration: pedal cap falling with |ay| and limited pedal rise rate
  // (FT1, C12 exit: 1st gear, 1.6 g, pedal 0.16 -> 0.56 in 0.25 s, rear wheel spin, spin).
  if (P("lowgear_exit_enable") > 0.5 && t_state.gear <= 2) {
    const double ay = std::abs(t_state.ay);
    const double w  = std::clamp((ay - P("lowgear_ay_start")) / (P("lowgear_ay_full") - P("lowgear_ay_start")), 0.0, 1.0);
    thr = std::min(thr, 1.0 - (1.0 - P("lowgear_cap_min")) * w);
    if (ay > P("lowgear_ay_start")) {
      thr = std::min(thr, throttle_cmd_ + P("lowgear_rise_rate") * dt);
    }
  }

  // ---- gradual throttle release in fast corners (lift-off oversteer, CIRCLE_R100_START_1122_0051) ----
  if (std::abs(t_state.ay) > P("release_ay") && thr < throttle_cmd_) {
    thr = std::max(thr, throttle_cmd_ - P("release_rate") * dt);
  }
  throttle_cmd_ = thr;
  cmd.throttle  = thr;
  return cmd;
}

/**********************************************************************************************************************
 *                                                    GEARSHIFT
 *********************************************************************************************************************/
// Gears 1-2 are grip limited: upshift at upshift_rpm_low; gears 3+: upshift close to the limiter (later is faster,
// S4_ACC_U7800hi_B120). Downshift when the lower gear would land at or below downshift_target_rpm. One change per
// shift_min_interval and only once the previous change is engaged (a command every cycle cascaded to 6th gear).
std::int64_t ControlNode::ComputeGear(const VehicleState &t_state) {
  if (t_state.gear < vehicle_.min_gear) {
    gear_cmd_ = vehicle_.min_gear;
    return gear_cmd_;
  }
  if (time_ - t_last_shift_ < get_parameter("shift_min_interval").as_double() || t_state.gear != gear_cmd_) {
    return gear_cmd_;
  }
  const double up = (gear_cmd_ <= 2) ? get_parameter("upshift_rpm_low").as_double() : get_parameter("upshift_rpm").as_double();
  // F8 (FT16, C9): a downshift 3 -> 2 in the middle of C9 at 1.7 g (107 km/h, FT13 stayed in 3rd at 108 km/h) and an
  // upshift 2 -> 3 at 1.97 g turned into a spin; FT13R1: upshift 3 -> 4 at the limiter during the C3 turn-in.
  // gear_hold_ay < 1e9: while |ay| > gear_hold_ay keep the gear (upshift only at the limiter, 7990 rpm).
  // F8b (FT18, C2 entry): holding the gear also while braking into a corner kept 4th gear at 4500 rpm through C2.
  // Downshifts are held only while the throttle is on (mid-corner, the FT16 case); braking/coasting downshifts stay.
  const bool high_ay = std::abs(t_state.ay) > get_parameter("gear_hold_ay").as_double();
  if (high_ay && t_state.engine_rpm < 7990.0 && t_state.engine_rpm >= up) {
    return gear_cmd_;                                   // no upshift at high |ay| below the limiter
  }
  const bool hold_down = high_ay && throttle_cmd_ > 0.1;
  if (t_state.engine_rpm >= up && gear_cmd_ < vehicle_.max_gear) {
    ++gear_cmd_;
    t_last_shift_ = time_;
  } else if (gear_cmd_ > vehicle_.min_gear && !hold_down) {
    const double rpm_lower = t_state.engine_rpm * gear_ratios_[gear_cmd_ - 2] / gear_ratios_[gear_cmd_ - 1];
    if (rpm_lower <= get_parameter("downshift_target_rpm").as_double()) {
      --gear_cmd_;
      t_last_shift_ = time_;
    }
  }
  return gear_cmd_;
}

} // namespace control
