#pragma once

// ######################### Standard Libraries ###########################
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace control {

// Output of the lateral controller.
struct LateralCmd {
  double steer_angle = 0.0; // [rad] Front wheel steering angle command
};

// Output of the longitudinal controller. Throttle and brakes are never both non zero.
struct LongitudinalCmd {
  double throttle          = 0.0; // [0-1] Accelerator pedal command
  double brake_pressure_fl = 0.0; // [bar] Front left brake pressure command (the simulator reads bar)
  double brake_pressure_fr = 0.0; // [bar] Front right brake pressure command
  double brake_pressure_rl = 0.0; // [bar] Rear left brake pressure command
  double brake_pressure_rr = 0.0; // [bar] Rear right brake pressure command
  std::int64_t gear        = 0;   // [#]   Gear command
};

// Vehicle data that never changes at run time, loaded once from constants.param.yaml.
struct VehicleConstants {
  double brake_bias_front   = 0.0; // [-]  Share of the braking demand sent to the front axle
  double max_brake_pressure = 0.0; // [Pa] Maximum pressure command
  int64_t min_gear     = 0;   // [#]  Lowest selectable gear
  int64_t max_gear     = 0;   // [#]  Highest selectable gear
};

// Reads one line of the csv and returns its comma separated values.
///        Each call consumes the next line, so the caller decides which field each row holds.
inline std::vector<double> ReadRow(std::ifstream &t_infile) {
  std::vector<double> values;
  std::string line;
  std::getline(t_infile, line);

  std::istringstream iss(line);
  std::string cell;
  while (std::getline(iss, cell, ',')) {
    values.push_back(std::stod(cell));
  }

  return values;
}

// Replaces a leading "$HOME" in the path with the HOME environment variable.
///        ROS 2 parameter files do not expand environment variables on their own.
inline std::string ExpandHome(const std::string &t_path) {
  const std::string prefix = "$HOME";
  const char *home         = std::getenv("HOME");
  if (home == nullptr || t_path.rfind(prefix, 0) != 0) {
    return t_path;
  }

  return std::string(home) + t_path.substr(prefix.size());
}

inline constexpr double kPi      = 3.14159265358979323846;
inline constexpr double kGravity = 9.81; // [m/s^2]

// Wraps an angle to [-pi, pi].
inline double WrapAngle(double t_angle) {
  return std::remainder(t_angle, 2.0 * kPi);
}

// Point of the reference line closest to a position, interpolated inside the segment.
struct TrackProjection {
  std::size_t idx = 0;   // [#]    index of the segment start
  double x       = 0.0;  // [m]    projected point
  double y       = 0.0;  // [m]
  double heading = 0.0;  // [rad]  tangent direction
  double kappa   = 0.0;  // [1/m]  signed curvature, positive = left turn
  double vx      = 0.0;  // [m/s]  reference speed at the projection
  double n       = 0.0;  // [m]    signed lateral offset, positive = the line is to the LEFT of the point
  double s       = 0.0;  // [m]    arc length from the first point
};

// Reference line to follow (closed loop). The vectors are parallel: index i describes the same point.
// x, y, vx come from the csv; s, heading and kappa are computed once by BuildGeometry().
struct Track {
  std::vector<double> x;       // [m]   x coordinate (ENU frame)
  std::vector<double> y;       // [m]   y coordinate (ENU frame)
  std::vector<double> vx;      // [m/s] Reference longitudinal speed
  std::vector<double> s;       // [m]   arc length
  std::vector<double> heading; // [rad] tangent angle
  std::vector<double> kappa;   // [1/m] signed curvature (smoothed), positive = left turn
  double length = 0.0;         // [m]   lap length (closed loop)

  std::size_t Size() const { return x.size(); }
  std::size_t Next(std::size_t i, std::size_t k = 1) const { return (i + k) % x.size(); }

  /// @brief Index of the reference point closest to (t_x, t_y). Full scan (used once at start or when lost).
  std::size_t FindClosestPoint(double t_x, double t_y) const {
    std::size_t closest_idx = 0;
    double min_dist_sq      = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < x.size(); i++) {
      const double dist_sq = (x[i] - t_x) * (x[i] - t_x) + (y[i] - t_y) * (y[i] - t_y);
      if (dist_sq < min_dist_sq) {
        min_dist_sq = dist_sq;
        closest_idx = i;
      }
    }
    return closest_idx;
  }

  /// @brief Closest point searched only around the previous index (bounded cost inside the 10 ms loop).
  ///        Falls back to the full scan when the result is more than 10 m away (first call or car lost).
  std::size_t FindClosestPointNear(double t_x, double t_y, std::size_t t_hint) const {
    const std::size_t n = x.size();
    constexpr std::size_t kBack = 50, kFwd = 400; // [points] 25 m back, 200 m ahead at 0.5 m spacing
    std::size_t best = t_hint % n;
    double best_d2   = std::numeric_limits<double>::max();
    for (std::size_t k = 0; k < kBack + kFwd; ++k) {
      const std::size_t i = (t_hint + n - kBack + k) % n;
      const double d2     = (x[i] - t_x) * (x[i] - t_x) + (y[i] - t_y) * (y[i] - t_y);
      if (d2 < best_d2) {
        best_d2 = d2;
        best    = i;
      }
    }
    return (best_d2 > 100.0) ? FindClosestPoint(t_x, t_y) : best;
  }

  /// @brief Arc length, tangent heading and smoothed signed curvature. Called once after loading the csv.
  void BuildGeometry(std::size_t t_smooth_half) {
    const std::size_t n = x.size();
    s.assign(n, 0.0);
    heading.assign(n, 0.0);
    kappa.assign(n, 0.0);
    if (n < 3) {
      return;
    }
    for (std::size_t i = 1; i < n; ++i) {
      s[i] = s[i - 1] + std::hypot(x[i] - x[i - 1], y[i] - y[i - 1]);
    }
    length = s[n - 1] + std::hypot(x[0] - x[n - 1], y[0] - y[n - 1]);
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t ip = Next(i), im = (i + n - 1) % n;
      heading[i] = std::atan2(y[ip] - y[im], x[ip] - x[im]);
    }
    // curvature = d(heading)/ds with central differences, then a moving average over 2*half+1 points
    std::vector<double> raw(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t ip = Next(i), im = (i + n - 1) % n;
      const double ds      = std::hypot(x[ip] - x[i], y[ip] - y[i]) + std::hypot(x[i] - x[im], y[i] - y[im]);
      raw[i]               = (ds > 1e-6) ? WrapAngle(heading[ip] - heading[im]) / ds : 0.0;
    }
    for (std::size_t i = 0; i < n; ++i) {
      double acc = 0.0;
      for (std::size_t k = 0; k < 2 * t_smooth_half + 1; ++k) {
        acc += raw[(i + n - t_smooth_half + k) % n];
      }
      kappa[i] = acc / static_cast<double>(2 * t_smooth_half + 1);
    }
  }

  /// @brief Projection of (t_x, t_y) on the two segments around t_idx, with linear interpolation.
  TrackProjection Project(double t_x, double t_y, std::size_t t_idx) const {
    const std::size_t n = x.size();
    TrackProjection best;
    double best_d2 = std::numeric_limits<double>::max();
    for (std::size_t k = 0; k < 2; ++k) {
      const std::size_t i = (t_idx + n - 1 + k) % n, j = Next(i);
      const double sx = x[j] - x[i], sy = y[j] - y[i];
      const double len2 = sx * sx + sy * sy;
      if (len2 < 1e-12) {
        continue;
      }
      const double t  = std::clamp(((t_x - x[i]) * sx + (t_y - y[i]) * sy) / len2, 0.0, 1.0);
      const double px = x[i] + t * sx, py = y[i] + t * sy;
      const double d2 = (px - t_x) * (px - t_x) + (py - t_y) * (py - t_y);
      if (d2 < best_d2) {
        best_d2      = d2;
        best.idx     = i;
        best.x       = px;
        best.y       = py;
        best.heading = heading[i] + t * WrapAngle(heading[j] - heading[i]);
        best.kappa   = kappa[i] + t * (kappa[j] - kappa[i]);
        best.vx      = vx[i] + t * (vx[j] - vx[i]);
        best.s       = s[i] + t * std::sqrt(len2);
        const double len = std::sqrt(len2);
        best.n       = (px - t_x) * (-sy / len) + (py - t_y) * (sx / len);
      }
    }
    return best;
  }
};

} // namespace control
