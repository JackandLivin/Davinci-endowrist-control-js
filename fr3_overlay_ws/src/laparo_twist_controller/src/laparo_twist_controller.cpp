#include <laparo_twist_controller/laparo_twist_controller.hpp>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>

#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <franka_msgs/srv/set_tcp_frame.hpp>

namespace {

constexpr auto k_service_timeout = std::chrono::seconds(5);
constexpr double k_control_period = 0.001;  // ros2_control update period

/// FR3 joint limits, from franka_description/robots/fr3/joint_limits.yaml.
constexpr std::array<double, 7> k_joint_lower{-2.9007, -1.8361, -2.9007, -3.0770,
                                              -2.8763, 0.4398, -3.0508};
constexpr std::array<double, 7> k_joint_upper{2.9007, 1.8361, 2.9007, -0.1169,
                                              2.8763, 4.6216, 3.0508};

/// Reproduces franka_semantic_components' trick for pulling a pointer back out
/// of a double-valued state interface.
template <class To, class From>
To bitCast(const From& src) noexcept {
  static_assert(sizeof(To) == sizeof(From), "size mismatch");
  To dst;
  std::memcpy(&dst, &src, sizeof(To));
  return dst;
}

/// Move `current` toward `target` by at most `max_step`, keeping the step's direction.
void slewToward(Eigen::Vector3d& current, const Eigen::Vector3d& target, double max_step) {
  const Eigen::Vector3d delta = target - current;
  const double norm = delta.norm();
  if (norm <= max_step || norm < 1e-12) {
    current = target;
  } else {
    current += delta * (max_step / norm);
  }
}

/// The default collision thresholds used by the franka_ros2 example controllers.
franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr defaultCollisionRequest() {
  auto request = std::make_shared<franka_msgs::srv::SetFullCollisionBehavior::Request>();
  request->lower_torque_thresholds_nominal = {25.0, 25.0, 22.0, 20.0, 19.0, 17.0, 14.0};
  request->upper_torque_thresholds_nominal = {35.0, 35.0, 32.0, 30.0, 29.0, 27.0, 24.0};
  request->lower_torque_thresholds_acceleration = {25.0, 25.0, 22.0, 20.0, 19.0, 17.0, 14.0};
  request->upper_torque_thresholds_acceleration = {35.0, 35.0, 32.0, 30.0, 29.0, 27.0, 24.0};
  request->lower_force_thresholds_nominal = {30.0, 30.0, 30.0, 25.0, 25.0, 25.0};
  request->upper_force_thresholds_nominal = {40.0, 40.0, 40.0, 35.0, 35.0, 35.0};
  request->lower_force_thresholds_acceleration = {30.0, 30.0, 30.0, 25.0, 25.0, 25.0};
  request->upper_force_thresholds_acceleration = {40.0, 40.0, 40.0, 35.0, 35.0, 35.0};
  return request;
}

}  // namespace

namespace laparo_twist_controller {

Eigen::Matrix3d toolFrame(const Eigen::Vector3d& shaft) {
  const Eigen::Vector3d world_up(0.0, 0.0, 1.0);
  const Eigen::Vector3d z = -shaft.normalized();
  Eigen::Vector3d y = world_up - z * world_up.dot(z);
  if (y.norm() < 1e-6) {  // shaft ~vertical: fall back to world +y
    const Eigen::Vector3d alt(0.0, 1.0, 0.0);
    y = alt - z * alt.dot(z);
  }
  y.normalize();
  Eigen::Matrix3d frame;
  frame.col(0) = y.cross(z);
  frame.col(1) = y;
  frame.col(2) = z;
  return frame;
}

double LaparoTwistController::rollCorrection(const Eigen::Isometry3d& base_T_tip,
                                             const Eigen::Vector3d& shaft) {
  const RollCommand roll = *roll_buffer_.readFromRT();
  // The tool's own x-axis, projected perpendicular to the shaft: the material
  // direction whose turn about the shaft IS the roll.
  Eigen::Vector3d actual = base_T_tip.linear().col(0);
  actual -= actual.dot(shaft) * shaft;
  if (actual.norm() < 1e-6) {
    return 0.0;
  }
  actual.normalize();

  // Re-anchor whenever the clutch is not held, so a release drops any roll debt
  // and the next press starts from where the shaft actually is.
  if (!roll.clutch || !roll_anchored_) {
    roll_reference_ = actual;
    roll_twist_prev_ = roll.twist;
    roll_anchored_ = true;
    roll_rate_ff_ = 0.0;
    return 0.0;
  }

  // Parallel transport: follow the shaft without adding spin about it. A
  // world-up reference (toolFrame) would instead rotate about the shaft as the
  // tool pivots -- measured at nearly 1:1, so a 30 deg pivot commanded 33 deg
  // of roll with the pen held perfectly still.
  roll_reference_ -= roll_reference_.dot(shaft) * shaft;
  if (roll_reference_.norm() < 1e-6) {
    roll_reference_ = actual;
    return 0.0;
  }
  roll_reference_.normalize();

  // Then apply the pen twist since the last tick.
  const double increment = roll.twist - roll_twist_prev_;
  roll_twist_prev_ = roll.twist;
  // Feedforward the operator's own twist rate, so the P term only has to clean
  // up what is left rather than drive the whole rotation.
  const double alpha = std::min(1.0, k_control_period / std::max(feedforward_filter_, 1e-6));
  roll_rate_ff_ += alpha * (increment / k_control_period - roll_rate_ff_);
  roll_reference_ = Eigen::AngleAxisd(increment, shaft) * roll_reference_;
  roll_reference_ -= roll_reference_.dot(shaft) * shaft;
  roll_reference_.normalize();

  return std::atan2(actual.cross(roll_reference_).dot(shaft), actual.dot(roll_reference_));
}

double LaparoTwistController::jointLimitScale(const Eigen::Matrix<double, 6, 1>& twist) {
  if (!joint_limit_governor_ || franka_model_ == nullptr || franka_state_ == nullptr) {
    return 1.0;
  }
  const std::array<double, 7> q = franka_state_->q;
  const auto jacobian = franka_model_->zeroJacobian(franka::Frame::kEndEffector, q,
                                                    franka_state_->F_T_EE, franka_state_->EE_T_K);
  const Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(jacobian.data());

  // Damped least squares rather than a plain pseudo-inverse: near a singular
  // configuration the plain one blows up and would slam the governor shut.
  constexpr double kDamping = 1e-4;
  const Eigen::Matrix<double, 6, 6> JJt =
      J * J.transpose() + kDamping * Eigen::Matrix<double, 6, 6>::Identity();
  const Eigen::Matrix<double, 7, 1> joint_velocity = J.transpose() * JJt.ldlt().solve(twist);

  double scale = 1.0;
  for (std::size_t i = 0; i < 7; ++i) {
    // Only the stop this joint is actually heading for matters. Motion that
    // moves it AWAY stays unrestricted, so the operator can always back out of
    // a corner rather than being locked in it.
    double margin;
    if (joint_velocity(static_cast<int>(i)) > 1e-9) {
      margin = k_joint_upper[i] - q[i];
    } else if (joint_velocity(static_cast<int>(i)) < -1e-9) {
      margin = q[i] - k_joint_lower[i];
    } else {
      continue;
    }
    if (margin < governor_activation_) {
      scale = std::min(scale, std::clamp(margin / governor_activation_, 0.0, 1.0));
    }
  }
  return scale;
}

Eigen::Matrix<double, 6, 1> LaparoTwistController::rcmServo(
    const Eigen::Isometry3d& base_T_tip, const PoseCommand& target) {
  const Eigen::Vector3d p_tip = base_T_tip.translation();
  const Eigen::Vector3d p_rcm = base_T_trocar_.translation();

  const Eigen::Vector3d r = p_tip - p_rcm;
  const double depth = r.norm();
  if (depth < 1e-3) {
    return Eigen::Matrix<double, 6, 1>::Zero();  // degenerate: tip on the trocar
  }
  const Eigen::Vector3d u = r / depth;              // where the shaft SHOULD point
  const Eigen::Vector3d shaft = -base_T_tip.linear().col(2);  // where it does point

  // Depth-clamp the target radially about the trocar. The tip's distance from
  // the trocar IS the insertion depth once the shaft is pinned through it, so
  // this bounds how far in or out the operator can drive the tool. Direction is
  // preserved -- EXCEPT when the target has crossed to the far side of the
  // trocar. Rescaling that to min_depth keeps its sign and so asks the shaft to
  // be driven straight through the port and out the other side; the target is
  // pinned to the current shaft direction instead.
  Eigen::Vector3d to_target = target.position - p_rcm;
  double target_depth = to_target.norm();
  if (target_depth < 1e-6 || to_target.dot(u) <= 0.0) {
    to_target = u;
    target_depth = min_depth_;
  }
  const Eigen::Vector3d p_target =
      p_rcm + to_target.normalized() * std::clamp(target_depth, min_depth_, max_depth_);

  // 1. Position task -- the 3 commanded translational DoF.
  //
  //    Feedforward + P, not P alone. The command smoothing filter sits inside
  //    this loop, so with pure feedback a saturated move keeps the filter's
  //    stored velocity running for one time constant after the error is gone
  //    and the tip sails past the target -- 0.05 m/s x 0.1 s = 5 mm, and for
  //    the roll 3.0 rad/s x 0.1 s = 17 deg, which is why the roll overshot
  //    worst. Letting the target's own velocity carry the motion keeps the P
  //    term (and the lag it drags in) small without slowing the response.
  const double alpha = std::min(1.0, k_control_period / std::max(feedforward_filter_, 1e-6));
  if (target_history_valid_) {
    const Eigen::Vector3d raw = (p_target - target_prev_) / k_control_period;
    target_velocity_ += alpha * (raw - target_velocity_);
  } else {
    target_velocity_.setZero();
    target_history_valid_ = true;
  }
  target_prev_ = p_target;
  Eigen::Vector3d v =
      feedforward_gain_ * target_velocity_ + position_gain_ * (p_target - p_tip);
  // Braking constraint. The acceleration cap needs v^2/(2a) of travel to bleed
  // a velocity off, so a command that ignores it overshoots by exactly that.
  // Clamping the command to what can still be stopped in the distance that is
  // left costs nothing when far from the target -- full speed is still allowed
  // -- and removes the overshoot when close.
  // Two ways the command can outrun what is left of the distance: the
  // acceleration cap needs v^2/(2a) to bleed the speed off, and the smoothing
  // filter keeps feeding the last velocity for one time constant after the
  // command drops. Respect whichever bites first.
  // Stopping distance is NOT v^2/(2a): the smoothing filter keeps feeding the
  // last velocity for one time constant on top of the ramp-down, so it is
  // v^2/(2a) + v*tau. Solving that for v is what actually removes the
  // overshoot -- ignoring the tau term left 6.8 deg of roll overshoot.
  const double error_norm = (p_target - p_tip).norm();
  // command_smoothing_time_ is only OUR lag. franka's Cartesian motion
  // generator adds its own tracking lag on top, and leaving it out of the
  // stopping distance is what left the tip overshooting: modelling a 30 ms
  // plant lag nearly doubled the overshoot (0.88 -> 1.66 mm). This margin
  // covers it.
  const double lag = std::max(command_smoothing_time_, 0.0) + std::max(brake_lag_margin_, 0.0);
  const double brake_speed =
      -max_linear_acceleration_ * lag +
      std::sqrt(std::pow(max_linear_acceleration_ * lag, 2.0) +
                2.0 * max_linear_acceleration_ * error_norm);
  if (v.norm() > brake_speed && v.norm() > 1e-12) {
    v *= brake_speed / v.norm();
  }

  // 2. RCM feedforward. Moving the tip while the shaft stays pinned on the
  //    trocar *requires* this angular velocity; supplying it up front is what
  //    keeps the RCM error from growing with the tracking lag. Without it the
  //    only thing holding the shaft on the port is the correction term below,
  //    which then needs a high gain -- and that is where teleop rigs start to
  //    buzz.
  const Eigen::Vector3d w_ff = u.cross(v) / depth;

  // 3. Residual RCM correction: rotate the actual shaft onto the ideal one.
  const Eigen::Vector3d w_rcm = rcm_gain_ * shaft.cross(u);

  // 4. Roll task -- the 1 remaining commanded DoF, about a parallel-transported
  //    reference so that pivoting the tool induces no roll of its own.
  //
  //    Clamped on its OWN limit before it joins the sum. Rolling is a large
  //    angle at a small radius (the tip sits on the shaft axis, so it does not
  //    move at all), while the RCM terms are small angles that carry the tip;
  //    letting them share one ceiling meant a 15 deg pen twist asked for
  //    1.57 rad/s, hit the 0.5 rad/s cap, and the uniform scale-down then
  //    dragged the position and RCM terms down with it. That reads as heavy
  //    damping on the roll and as sluggish tracking everywhere else.
  // Roll is rate-limited, brake-limited and slew-limited HERE, on its own
  // budget, and update() then adds it after the shared smoothing. Sharing the
  // pivot terms' acceleration cap was costing it badly: a 90 deg twist could
  // only be braked from 1.77 rad/s at 1.0 rad/s^2, which capped the roll at
  // little more than it had before. Roll rides almost entirely on joint 7
  // (0.96 rad/s per rad/s of roll, against 2.16 for the pivot terms), so the
  // same jerk budget buys it a much larger acceleration.
  const double roll_error = rollCorrection(base_T_tip, shaft);
  double roll_rate = roll_gain_ * roll_error + feedforward_gain_ * roll_rate_ff_;
  const double roll_lag = std::max(command_smoothing_time_, 0.0);
  const double roll_brake =
      -max_roll_acceleration_ * roll_lag +
      std::sqrt(std::pow(max_roll_acceleration_ * roll_lag, 2.0) +
                2.0 * max_roll_acceleration_ * std::abs(roll_error));
  roll_rate = std::clamp(roll_rate, -roll_brake, roll_brake);
  roll_rate = std::clamp(roll_rate, -max_roll_velocity_, max_roll_velocity_);
  // Smooth THEN cap, exactly as the shared path does. Skipping the first-order
  // filter here and relying on the slew alone was a regression: the slew bounds
  // acceleration but lets it step from 0 to the cap in one 1 ms tick, which is
  // unbounded jerk and brought franka's
  // cartesian_motion_generator_joint_acceleration_discontinuity reflex straight
  // back -- on an arm that had barely moved.
  const double roll_alpha =
      command_smoothing_time_ > 0.0
          ? std::min(1.0, k_control_period / command_smoothing_time_)
          : 1.0;
  const double roll_smoothed =
      roll_rate_applied_ + roll_alpha * (roll_rate - roll_rate_applied_);
  const double roll_step = max_roll_acceleration_ * k_control_period;
  roll_rate_applied_ +=
      std::clamp(roll_smoothed - roll_rate_applied_, -roll_step, roll_step);
  const Eigen::Vector3d w_roll = Eigen::Vector3d::Zero();

  Eigen::Matrix<double, 6, 1> twist;
  twist << v, w_ff + w_rcm + w_roll;
  return twist;
}

Eigen::Matrix<double, 6, 1> LaparoTwistController::homingTwist(
    const Eigen::Isometry3d& base_T_tip, bool& arrived) {
  arrived = false;
  const Eigen::Vector3d p_tip = base_T_tip.translation();
  const Eigen::Vector3d p_rcm = base_T_trocar_.translation();
  const Eigen::Vector3d r = p_tip - p_rcm;
  const double depth = r.norm();
  if (depth < 1e-3) {
    arrived = true;                      // degenerate; refuse to servo through the port
    return Eigen::Matrix<double, 6, 1>::Zero();
  }
  const Eigen::Vector3d u = r / depth;
  const Eigen::Vector3d shaft = -base_T_tip.linear().col(2);

  // 1. Position, on a slow speed cap of its own. Same braking constraint as the
  //    teleop servo -- the arm has to be able to stop in the distance that is
  //    left, or the return overshoots the pose it is supposed to be restoring.
  const Eigen::Vector3d error = home_tip_position_ - p_tip;
  const double error_norm = error.norm();
  Eigen::Vector3d v = homing_gain_ * error;
  const double lag = std::max(command_smoothing_time_, 0.0) + std::max(brake_lag_margin_, 0.0);
  const double brake_speed =
      -max_linear_acceleration_ * lag +
      std::sqrt(std::pow(max_linear_acceleration_ * lag, 2.0) +
                2.0 * max_linear_acceleration_ * error_norm);
  const double speed_cap = std::min(homing_speed_, brake_speed);
  if (v.norm() > speed_cap && v.norm() > 1e-12) {
    v *= speed_cap / v.norm();
  }

  // 2. The RCM terms are unchanged: this is the same constraint the teleop runs
  //    under, so the tool comes home along the same kind of path it flew out on
  //    rather than swinging the shaft through the port wall.
  const Eigen::Vector3d w_ff = u.cross(v) / depth;
  const Eigen::Vector3d w_rcm = rcm_gain_ * shaft.cross(u);

  // 3. Roll back onto the tool axis recorded at activation.
  //
  //    Only the roll needs restoring, because with the RCM held the shaft
  //    DIRECTION is not free: it is (p_tip - p_trocar) normalised. Get the tip
  //    home and the shaft is home with it. So the stored x-axis is projected
  //    onto the plane of the CURRENT shaft, and that projection walks onto the
  //    real target as the position error closes.
  Eigen::Vector3d target = home_tool_x_ - home_tool_x_.dot(shaft) * shaft;
  Eigen::Vector3d actual = base_T_tip.linear().col(0);
  actual -= actual.dot(shaft) * shaft;
  double roll_error = 0.0;
  if (target.norm() > 1e-6 && actual.norm() > 1e-6) {
    target.normalize();
    actual.normalize();
    roll_error = std::atan2(actual.cross(target).dot(shaft), actual.dot(target));
  }
  double roll_rate = roll_gain_ * roll_error;
  const double roll_lag = std::max(command_smoothing_time_, 0.0);
  const double roll_brake =
      -max_roll_acceleration_ * roll_lag +
      std::sqrt(std::pow(max_roll_acceleration_ * roll_lag, 2.0) +
                2.0 * max_roll_acceleration_ * std::abs(roll_error));
  roll_rate = std::clamp(roll_rate, -roll_brake, roll_brake);
  roll_rate = std::clamp(roll_rate, -max_roll_velocity_, max_roll_velocity_);
  const double roll_alpha = command_smoothing_time_ > 0.0
                                ? std::min(1.0, k_control_period / command_smoothing_time_)
                                : 1.0;
  const double roll_smoothed = roll_rate_applied_ + roll_alpha * (roll_rate - roll_rate_applied_);
  const double roll_step = max_roll_acceleration_ * k_control_period;
  roll_rate_applied_ += std::clamp(roll_smoothed - roll_rate_applied_, -roll_step, roll_step);

  arrived = error_norm <= homing_position_tolerance_ &&
            std::abs(roll_error) <= homing_roll_tolerance_;

  Eigen::Matrix<double, 6, 1> twist;
  twist << v, w_ff + w_rcm;
  return twist;
}

controller_interface::InterfaceConfiguration
LaparoTwistController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = franka_cartesian_velocity_->get_command_interface_names();
  return config;
}

controller_interface::InterfaceConfiguration
LaparoTwistController::state_interface_configuration() const {
  // O_T_EE, column-major, exported by franka_hardware as <prefix><i>/cartesian_pose_state.
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(k_pose_elements);
  for (std::size_t i = 0; i < k_pose_elements; ++i) {
    config.names.push_back(arm_prefix_ + std::to_string(i) + "/cartesian_pose_state");
  }
  if (joint_limit_governor_) {
    // franka_hardware hands the Model and RobotState pointers out through these.
    config.names.push_back(arm_prefix_ + robot_type_ + "/robot_model");
    config.names.push_back(arm_prefix_ + robot_type_ + "/robot_state");
  }
  return config;
}

CallbackReturn LaparoTwistController::on_init() {
  auto_declare<std::string>("arm_prefix", "");
  auto_declare<std::string>("base_frame", "fr3_link0");
  auto_declare<std::string>("trocar_frame", "trocar");
  auto_declare<std::string>("tip_frame", "tool_tip");
  auto_declare<double>("trocar_depth", 0.10);
  auto_declare<double>("ne_t_ee_z", -0.317);
  auto_declare<bool>("set_tcp_frame", true);
  auto_declare<bool>("set_default_collision_behavior", true);
  auto_declare<double>("command_timeout", 0.3);
  auto_declare<double>("max_linear_velocity", 0.05);
  auto_declare<double>("max_angular_velocity", 4.5);
  auto_declare<double>("max_linear_acceleration", 0.25);
  auto_declare<double>("max_angular_acceleration", 1.0);
  auto_declare<double>("command_smoothing_time", 0.1);
  auto_declare<std::string>("twist_reference_point", "trocar");
  auto_declare<std::string>("input_mode", "twist");
  auto_declare<double>("position_gain", 6.0);
  auto_declare<double>("rcm_gain", 8.0);
  auto_declare<double>("roll_gain", 6.0);
  auto_declare<double>("max_roll_velocity", 3.0);
  auto_declare<double>("feedforward_gain", 0.0);
  auto_declare<double>("brake_lag_margin", 0.10);
  auto_declare<double>("max_total_angular_acceleration", 1.5);
  auto_declare<double>("max_total_angular_velocity", 2.0);
  auto_declare<double>("homing_speed", 0.02);
  auto_declare<double>("homing_gain", 2.0);
  auto_declare<double>("homing_timeout", 30.0);
  auto_declare<double>("homing_position_tolerance", 0.002);
  auto_declare<double>("homing_roll_tolerance", 0.035);
  auto_declare<bool>("joint_limit_governor", true);
  auto_declare<double>("governor_activation", 0.35);
  auto_declare<std::string>("robot_type", "fr3");
  auto_declare<double>("feedforward_filter", 0.02);
  auto_declare<double>("max_roll_acceleration", 3.5);
  auto_declare<double>("min_depth", 0.01);
  auto_declare<double>("max_depth", 0.30);
  auto_declare<bool>("publish_tf", true);
  auto_declare<double>("publish_rate", 100.0);
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaparoTwistController::on_configure(const rclcpp_lifecycle::State& /*previous*/) {
  auto node = get_node();

  const std::string raw_prefix = node->get_parameter("arm_prefix").as_string();
  arm_prefix_ = raw_prefix.empty() ? "" : raw_prefix + "_";

  // The robot's parameter services are reached through the RELATIVE names
  // `service_server/...`, which resolve inside THIS node's namespace, while
  // franka_hardware puts that server in a namespace named after the arm prefix.
  // So the two have to agree. Checked here because the failure otherwise shows
  // up as a five-second timeout on a service that does exist -- one namespace
  // over -- which reads like a dead robot rather than a config mistake.
  const std::string ns = node->get_namespace();
  const std::string expected = raw_prefix.empty() ? "/" : "/" + raw_prefix;
  if (ns != expected) {
    RCLCPP_FATAL(node->get_logger(),
                 "arm_prefix ('%s') and this controller's namespace ('%s') disagree; they must "
                 "match, because franka_hardware namespaces its parameter services by the arm "
                 "prefix. Expected namespace '%s'. Launch this arm with namespace:=%s "
                 "arm_prefix:=%s.",
                 raw_prefix.c_str(), ns.c_str(), expected.c_str(),
                 raw_prefix.empty() ? "''" : raw_prefix.c_str(),
                 raw_prefix.empty() ? "''" : raw_prefix.c_str());
    return CallbackReturn::ERROR;
  }
  base_frame_ = node->get_parameter("base_frame").as_string();
  trocar_frame_ = node->get_parameter("trocar_frame").as_string();
  tip_frame_ = node->get_parameter("tip_frame").as_string();
  trocar_depth_ = node->get_parameter("trocar_depth").as_double();
  ne_t_ee_z_ = node->get_parameter("ne_t_ee_z").as_double();
  set_tcp_frame_ = node->get_parameter("set_tcp_frame").as_bool();
  set_default_collision_behavior_ = node->get_parameter("set_default_collision_behavior").as_bool();
  command_timeout_ = node->get_parameter("command_timeout").as_double();
  max_linear_velocity_ = node->get_parameter("max_linear_velocity").as_double();
  max_angular_velocity_ = node->get_parameter("max_angular_velocity").as_double();
  max_linear_acceleration_ = node->get_parameter("max_linear_acceleration").as_double();
  max_angular_acceleration_ = node->get_parameter("max_angular_acceleration").as_double();
  command_smoothing_time_ = node->get_parameter("command_smoothing_time").as_double();
  position_gain_ = node->get_parameter("position_gain").as_double();
  rcm_gain_ = node->get_parameter("rcm_gain").as_double();
  roll_gain_ = node->get_parameter("roll_gain").as_double();
  max_roll_velocity_ = node->get_parameter("max_roll_velocity").as_double();
  feedforward_gain_ = node->get_parameter("feedforward_gain").as_double();
  brake_lag_margin_ = node->get_parameter("brake_lag_margin").as_double();
  max_total_angular_acceleration_ =
      node->get_parameter("max_total_angular_acceleration").as_double();
  max_total_angular_velocity_ = node->get_parameter("max_total_angular_velocity").as_double();
  homing_speed_ = node->get_parameter("homing_speed").as_double();
  homing_gain_ = node->get_parameter("homing_gain").as_double();
  homing_timeout_ = node->get_parameter("homing_timeout").as_double();
  homing_position_tolerance_ = node->get_parameter("homing_position_tolerance").as_double();
  homing_roll_tolerance_ = node->get_parameter("homing_roll_tolerance").as_double();
  joint_limit_governor_ = node->get_parameter("joint_limit_governor").as_bool();
  governor_activation_ = node->get_parameter("governor_activation").as_double();
  robot_type_ = node->get_parameter("robot_type").as_string();
  feedforward_filter_ = node->get_parameter("feedforward_filter").as_double();
  max_roll_acceleration_ = node->get_parameter("max_roll_acceleration").as_double();
  min_depth_ = node->get_parameter("min_depth").as_double();
  max_depth_ = node->get_parameter("max_depth").as_double();

  const std::string input_mode = node->get_parameter("input_mode").as_string();
  if (input_mode == "twist") {
    pose_input_mode_ = false;
  } else if (input_mode == "pose") {
    pose_input_mode_ = true;
  } else {
    RCLCPP_FATAL(node->get_logger(), "input_mode must be 'twist' or 'pose', got '%s'.",
                 input_mode.c_str());
    return CallbackReturn::ERROR;
  }
  if (min_depth_ <= 0.0 || max_depth_ <= min_depth_) {
    RCLCPP_FATAL(node->get_logger(), "Require 0 < min_depth < max_depth.");
    return CallbackReturn::ERROR;
  }
  publish_tf_ = node->get_parameter("publish_tf").as_bool();
  publish_rate_ = node->get_parameter("publish_rate").as_double();

  const std::string reference_point = node->get_parameter("twist_reference_point").as_string();
  if (reference_point == "tip") {
    reference_point_is_trocar_ = false;
  } else if (reference_point == "trocar") {
    reference_point_is_trocar_ = true;
  } else {
    RCLCPP_FATAL(node->get_logger(),
                 "twist_reference_point must be 'tip' or 'trocar', got '%s'.",
                 reference_point.c_str());
    return CallbackReturn::ERROR;
  }

  if (command_timeout_ <= 0.0 || max_linear_velocity_ <= 0.0 || max_angular_velocity_ <= 0.0 ||
      max_linear_acceleration_ <= 0.0 || max_angular_acceleration_ <= 0.0 ||
      max_total_angular_velocity_ <= 0.0) {
    RCLCPP_FATAL(node->get_logger(), "Timeout and all velocity/acceleration limits must be > 0.");
    return CallbackReturn::ERROR;
  }
  // franka::kMaxRotationalVelocity. Checked here rather than trusted, because
  // libfranka's rate limiter is OFF by default in franka_hardware, so nothing
  // downstream will clamp an over-large value -- the firmware just aborts the
  // motion, and it does so only once the operator rolls fast enough to reach it.
  constexpr double kFrankaMaxRotationalVelocity = 2.5;
  if (max_total_angular_velocity_ >= kFrankaMaxRotationalVelocity) {
    RCLCPP_FATAL(node->get_logger(),
                 "max_total_angular_velocity (%.2f rad/s) is at or above franka's own "
                 "kMaxRotationalVelocity (%.2f rad/s). The firmware aborts the motion above "
                 "that, and franka_hardware leaves libfranka's rate limiter off, so nothing "
                 "else would catch it. Leave some margin (2.0 is the tuned value).",
                 max_total_angular_velocity_, kFrankaMaxRotationalVelocity);
    return CallbackReturn::ERROR;
  }
  if (max_roll_velocity_ > max_total_angular_velocity_) {
    RCLCPP_WARN(node->get_logger(),
                "max_roll_velocity (%.2f) is above max_total_angular_velocity (%.2f), so the "
                "roll will be clipped by the total gate before it ever reaches its own cap.",
                max_roll_velocity_, max_total_angular_velocity_);
  }

  franka_cartesian_velocity_ =
      std::make_unique<franka_semantic_components::FrankaCartesianVelocityInterface>(
          arm_prefix_, k_elbow_activated);

  if (set_default_collision_behavior_ && !applyDefaultCollisionBehavior()) {
    return CallbackReturn::ERROR;
  }
  if (set_tcp_frame_ && !applyTcpFrame()) {
    return CallbackReturn::ERROR;
  }

  twist_subscription_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "~/twist_cmd", rclcpp::SystemDefaultsQoS(),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        TwistCommand command;
        command.twist << msg->linear.x, msg->linear.y, msg->linear.z, msg->angular.x,
            msg->angular.y, msg->angular.z;
        if (!command.twist.allFinite()) {
          RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                               "Ignoring non-finite twist command.");
          return;
        }
        command.stamp_sec = get_node()->now().seconds();
        command_buffer_.writeFromNonRT(command);
      });

  pose_subscription_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/target_pose", rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        PoseCommand target;
        target.position << msg->pose.position.x, msg->pose.position.y, msg->pose.position.z;
        target.orientation = Eigen::Quaterniond(msg->pose.orientation.w, msg->pose.orientation.x,
                                                msg->pose.orientation.y, msg->pose.orientation.z);
        if (!target.position.allFinite() || target.orientation.norm() < 1e-6) {
          RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                               "Ignoring malformed target pose.");
          return;
        }
        target.orientation.normalize();
        // The SEND time, not the time this callback happened to run. Timing it
        // on arrival makes a busy controller-manager executor look like a dead
        // publisher, which stalls the arm mid-stroke for no reason.
        const double sent = rclcpp::Time(msg->header.stamp).seconds();
        target.stamp_sec = sent > 0.0 ? sent : get_node()->now().seconds();
        pose_buffer_.writeFromNonRT(target);
      });

  roll_subscription_ = node->create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "~/roll_command", rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
        RollCommand roll;
        roll.twist = msg->vector.x;              // radians accumulated since press
        roll.clutch = msg->vector.y > 0.5;
        if (!std::isfinite(roll.twist)) {
          return;
        }
        roll.stamp_sec = get_node()->now().seconds();
        roll_buffer_.writeFromNonRT(roll);
      });

  return_home_service_ = node->create_service<std_srvs::srv::Trigger>(
      "~/return_home",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr /*request*/,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        // Returns as soon as the move is ARMED, not when it finishes. Blocking
        // here would hold the controller manager's executor thread for the
        // several seconds the return takes, and that thread also serves the
        // other arm's callbacks. Watch ~/homing_active for completion.
        if (get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
          response->success = false;
          response->message = "controller is not active";
          return;
        }
        homing_request_.store(true);
        homing_active_.store(true);
        response->success = true;
        response->message = "returning to the activation pose; watch ~/homing_active";
      });

  homing_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>>(
      node->create_publisher<std_msgs::msg::Bool>("~/homing_active",
                                                  rclcpp::QoS(1).transient_local()));

  tip_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>(
          node->create_publisher<geometry_msgs::msg::PoseStamped>("~/tip_pose",
                                                                  rclcpp::SensorDataQoS()));
  tip_publisher_->msg_.header.frame_id = base_frame_;

  tf_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
      node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::SystemDefaultsQoS()));
  trocar_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>(
          node->create_publisher<geometry_msgs::msg::PoseStamped>(
              "~/trocar_pose", rclcpp::QoS(1).transient_local()));

  // Pre-size once, so the RT loop never allocates.
  tf_publisher_->msg_.transforms.resize(2);
  tf_publisher_->msg_.transforms[0].header.frame_id = base_frame_;
  tf_publisher_->msg_.transforms[0].child_frame_id = trocar_frame_;
  tf_publisher_->msg_.transforms[1].header.frame_id = base_frame_;
  tf_publisher_->msg_.transforms[1].child_frame_id = tip_frame_;
  trocar_publisher_->msg_.header.frame_id = base_frame_;

  RCLCPP_INFO(node->get_logger(),
              "Configured. Listening on '%s', twist expressed in frame '%s' (reference point: %s), "
              "trocar depth %.3f m.",
              node->get_node_topics_interface()->resolve_topic_name("~/twist_cmd").c_str(),
              trocar_frame_.c_str(), reference_point.c_str(), trocar_depth_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaparoTwistController::on_activate(const rclcpp_lifecycle::State& /*previous*/) {
  franka_cartesian_velocity_->assign_loaned_command_interfaces(command_interfaces_);

  if (!resolvePoseStateIndices()) {
    franka_cartesian_velocity_->release_interfaces();
    return CallbackReturn::ERROR;
  }

  if (joint_limit_governor_ && !resolveFrankaModel()) {
    franka_cartesian_velocity_->release_interfaces();
    return CallbackReturn::ERROR;
  }

  const Eigen::Isometry3d base_T_tip = readTipPose();
  if (!isSaneTransform(base_T_tip)) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "O_T_EE read from the hardware is not a valid pose. Is the robot connected?");
    franka_cartesian_velocity_->release_interfaces();
    return CallbackReturn::ERROR;
  }

  // Freeze the trocar frame: same orientation as the tip, translated along the
  // tip's own +z (which points back at the flange) by trocar_depth.
  base_T_trocar_ = base_T_tip * Eigen::Translation3d(0.0, 0.0, trocar_depth_);

  // The pose the arm comes back to on shutdown, frozen at the same instant as
  // the trocar so the two are consistent.
  home_tip_position_ = base_T_tip.translation();
  home_tool_x_ = base_T_tip.linear().col(0);
  home_q_valid_ = franka_state_ != nullptr;
  if (home_q_valid_) {
    home_q_ = franka_state_->q;
  }
  homing_ = false;
  homing_elapsed_ = 0.0;
  homing_request_.store(false);
  homing_active_.store(false);

  applied_twist_.setZero();
  command_buffer_.writeFromNonRT(TwistCommand{});
  pose_buffer_.writeFromNonRT(PoseCommand{});
  roll_buffer_.writeFromNonRT(RollCommand{});
  roll_anchored_ = false;
  target_history_valid_ = false;
  target_velocity_.setZero();
  roll_rate_ff_ = 0.0;
  command_is_fresh_ = false;
  publish_accumulator_ = 0.0;

  const Eigen::Vector3d tip_position = base_T_tip.translation();
  const Eigen::Vector3d trocar_position = base_T_trocar_.translation();
  RCLCPP_INFO(get_node()->get_logger(),
              "Trocar frame captured in '%s'.\n"
              "  tip    xyz = [% .4f, % .4f, % .4f]\n"
              "  trocar xyz = [% .4f, % .4f, % .4f]  (tip + %.3f m along tip +z)",
              base_frame_.c_str(), tip_position.x(), tip_position.y(), tip_position.z(),
              trocar_position.x(), trocar_position.y(), trocar_position.z(), trocar_depth_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaparoTwistController::on_deactivate(const rclcpp_lifecycle::State& /*previous*/) {
  applied_twist_.setZero();
  franka_cartesian_velocity_->setCommand(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  franka_cartesian_velocity_->release_interfaces();
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type LaparoTwistController::update(const rclcpp::Time& time,
                                                                const rclcpp::Duration& period) {
  const double dt = period.seconds();
  if (dt <= 0.0) {
    return controller_interface::return_type::OK;
  }

  const Eigen::Isometry3d base_T_tip = readTipPose();
  Eigen::Vector3d linear = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular = Eigen::Vector3d::Zero();

  // 0. Return-to-home takes precedence over every input. Once it is running the
  //    operator's stream is ignored outright rather than blended with: a teleop
  //    that is still publishing (or a VLA that has not noticed the shutdown)
  //    would otherwise fight the return the whole way back.
  if (homing_request_.exchange(false)) {
    if (!homing_) {
      homing_ = true;
      homing_elapsed_ = 0.0;
      RCLCPP_INFO(get_node()->get_logger(),
                  "Returning to the activation pose: tip [% .4f, % .4f, % .4f], %.1f mm away. "
                  "Input is ignored until this finishes.",
                  home_tip_position_.x(), home_tip_position_.y(), home_tip_position_.z(),
                  (home_tip_position_ - base_T_tip.translation()).norm() * 1e3);
    }
  }
  if (homing_) {
    homing_elapsed_ += dt;
    bool arrived = false;
    const Eigen::Matrix<double, 6, 1> twist = homingTwist(base_T_tip, arrived);
    linear = twist.head<3>();
    angular = twist.tail<3>();
    const bool timed_out = homing_elapsed_ > homing_timeout_;
    if (arrived || timed_out) {
      const double remaining = (home_tip_position_ - base_T_tip.translation()).norm();
      if (timed_out && !arrived) {
        RCLCPP_WARN(get_node()->get_logger(),
                    "Return-to-home gave up after %.1f s, still %.1f mm out. Stopping here.",
                    homing_elapsed_, remaining * 1e3);
      } else {
        RCLCPP_INFO(get_node()->get_logger(),
                    "Back at the activation pose after %.1f s (%.2f mm out).", homing_elapsed_,
                    remaining * 1e3);
      }
      // The posture is a REPORT, not a target. With only a Cartesian velocity
      // interface the redundant DoF cannot be commanded, so the arm comes back
      // to the same tip pose but not necessarily the same elbow. Printing the
      // per-joint difference is the honest way to say how close it got.
      if (home_q_valid_ && franka_state_ != nullptr) {
        double worst = 0.0;
        std::size_t worst_joint = 0;
        for (std::size_t i = 0; i < 7; ++i) {
          const double difference = std::abs(franka_state_->q[i] - home_q_[i]);
          if (difference > worst) {
            worst = difference;
            worst_joint = i;
          }
        }
        RCLCPP_INFO(get_node()->get_logger(),
                    "Posture: worst joint difference %.1f mrad on joint %zu. The tip pose is "
                    "restored exactly; the elbow is not commandable in this mode.",
                    worst * 1e3, worst_joint + 1);
      }
      homing_ = false;
      linear.setZero();
      angular.setZero();
    }
    homing_active_.store(homing_);
  } else if (pose_input_mode_) {
    // 1. Latest command, gated by the watchdog. Stale or missing -> zero, so the
    //    arm coasts to a stop as soon as the publisher stops.
    const PoseCommand target = *pose_buffer_.readFromRT();
    const double age = time.seconds() - target.stamp_sec;
    const bool fresh = target.stamp_sec > 0.0 && age >= 0.0 && age <= command_timeout_;
    if (fresh != command_is_fresh_) {
      RCLCPP_INFO(get_node()->get_logger(), fresh ? "Target pose stream active."
                                                  : "Target pose stream stale - holding still.");
      command_is_fresh_ = fresh;
    }
    if (fresh) {
      const Eigen::Matrix<double, 6, 1> twist = rcmServo(base_T_tip, target);
      linear = twist.head<3>();
      angular = twist.tail<3>();
    } else {
      // rcmServo is what maintains the roll component, so a stale stream would
      // otherwise leave it frozen at its last value and keep rolling forever.
      // Bleed it off on the same filter and cap instead.
      const double alpha = command_smoothing_time_ > 0.0
                               ? std::min(1.0, k_control_period / command_smoothing_time_)
                               : 1.0;
      const double step = max_roll_acceleration_ * k_control_period;
      const double decayed = roll_rate_applied_ * (1.0 - alpha);
      roll_rate_applied_ += std::clamp(decayed - roll_rate_applied_, -step, step);
      target_history_valid_ = false;
      roll_rate_ff_ = 0.0;
    }
  } else {
    const TwistCommand command = *command_buffer_.readFromRT();
    const double age = time.seconds() - command.stamp_sec;
    const bool fresh = command.stamp_sec > 0.0 && age >= 0.0 && age <= command_timeout_;
    if (fresh != command_is_fresh_) {
      RCLCPP_INFO(get_node()->get_logger(), fresh ? "Twist command stream active."
                                                  : "Twist command stream stale - holding still.");
      command_is_fresh_ = fresh;
    }
    const Eigen::Matrix<double, 6, 1> requested =
        fresh ? command.twist : Eigen::Matrix<double, 6, 1>::Zero();

    // 2. Rotate the trocar-frame twist into the base frame. The trocar
    //    orientation was frozen at activation, so this matrix is constant.
    const Eigen::Matrix3d base_R_trocar = base_T_trocar_.linear();
    linear = base_R_trocar * requested.head<3>();
    angular = base_R_trocar * requested.tail<3>();
    if (reference_point_is_trocar_) {
      // Re-reference the spatial twist from the trocar origin to the tip origin.
      linear += angular.cross(base_T_tip.translation() - base_T_trocar_.translation());
    }
  }

  // 2b. Joint-limit governor. Fade the whole command out as a joint runs out of
  //     room, so the arm goes heavy and stops instead of being driven into a
  //     stop and aborted. Applied before the smoothing filter, which then makes
  //     the fade continuous.
  {
    Eigen::Matrix<double, 6, 1> commanded;
    commanded << linear, angular;
    governor_scale_ = jointLimitScale(commanded);
    if (governor_scale_ < 1.0) {
      linear *= governor_scale_;
      angular *= governor_scale_;
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                           "Joint-limit governor active: command scaled to %.2f.",
                           governor_scale_);
    }
  }

  // 3. Scale the whole twist down uniformly if either limit is exceeded, so the
  //    commanded motion keeps its shape.
  const double linear_norm = linear.norm();
  const double angular_norm = angular.norm();
  double scale = 1.0;
  if (linear_norm > max_linear_velocity_) {
    scale = std::min(scale, max_linear_velocity_ / linear_norm);
  }
  if (angular_norm > max_angular_velocity_) {
    scale = std::min(scale, max_angular_velocity_ / angular_norm);
  }
  linear *= scale;
  angular *= scale;

  // 4. Smooth the transition, then cap the acceleration.
  //
  //    The first-order filter is what keeps franka's
  //    `cartesian_motion_generator_joint_acceleration_discontinuity` reflex
  //    quiet. A bare acceleration clamp steps the acceleration from 0 to the
  //    cap within one 1 ms cycle, i.e. unbounded jerk, and it does so no matter
  //    how small the command is -- a 0.005 rad/s request would slam into the
  //    full cap just as hard as a 0.05 rad/s one. Measured against FR3's
  //    5000 rad/s^3 joint jerk limit that reached 108% on joint 4 for some
  //    rotation directions. Filtering first makes the initial acceleration
  //    proportional to the size of the command, so small commands stay gentle.
  //    The clamp then remains as a hard ceiling for large ones.
  Eigen::Vector3d applied_linear = applied_twist_.head<3>();
  Eigen::Vector3d applied_angular = applied_twist_.tail<3>();
  const double alpha =
      command_smoothing_time_ > 0.0 ? std::min(1.0, dt / command_smoothing_time_) : 1.0;
  const Eigen::Vector3d smoothed_linear = applied_linear + alpha * (linear - applied_linear);
  const Eigen::Vector3d smoothed_angular = applied_angular + alpha * (angular - applied_angular);
  slewToward(applied_linear, smoothed_linear, max_linear_acceleration_ * dt);
  slewToward(applied_angular, smoothed_angular, max_angular_acceleration_ * dt);
  applied_twist_.head<3>() = applied_linear;
  applied_twist_.tail<3>() = applied_angular;


  // Final guard on the COMBINED angular command. The per-term caps bound each
  // term's magnitude, but the roll term is roll_rate * shaft and the shaft
  // SWINGS while pivoting: that rotates the angular vector at roll_rate *
  // pivot_rate with nothing limiting it. Measured against FR3's 5000 rad/s^3
  // joint jerk limit, pivoting at 1.0 rad/s while rolling at 3.0 reaches 130%,
  // and at 1.5 rad/s it reaches 194% -- which is the intermittent
  // velocity+acceleration discontinuity reflex, and why it only ever showed up
  // when rolling and pivoting at the same time.
  //
  //    Split by direction, because the two halves cost very different amounts
  //    of jerk. A change ALONG the shaft is roll and rides joint 7 (0.96 rad/s
  //    per rad/s); a change PERPENDICULAR to it is pivot, and the shaft-swing
  //    coupling this guard exists for, and rides joint 4 (2.16). One scalar cap
  //    had to be set for the expensive half, which then throttled pure roll for
  //    no reason.
  // Roll joins here, after the shared smoothing and acceleration cap, having had
  // its own applied in rcmServo. Passing it through the shared filter as well
  // would put the pivot terms' much tighter acceleration budget back on it.
  // `|| homing_` because the return-to-home runs in twist mode too.
  //
  // The VELOCITY gate is folded into the same step. franka's own limit is
  // kMaxRotationalVelocity = 2.5 rad/s and the firmware aborts above it;
  // libfranka's rate limiter that would clamp it is OFF by default in
  // franka_hardware (robot.hpp: cartesian_velocity_command_rate_limit_active_
  // {false}), so this is the only thing standing in front of it. Before it
  // existed the roll was added after the shared cap and nothing bounded the sum:
  // max_angular_velocity 4.5 plus max_roll_velocity 3.0 could reach 7.5 rad/s,
  // and even a pure fast roll at 3.0 was already 120% of franka's limit.
  //
  // ROLL YIELDS, THE RCM DOES NOT. The pivot part is w_ff + w_rcm, the angular
  // velocity that holding the shaft on the trocar physically requires while the
  // tip moves; throttling it would walk the shaft off the port. The roll is a
  // commanded DoF, so it takes whatever budget is left.
  //
  // The pivot and the roll are kept SEPARATE here rather than decomposed out of
  // their sum along the shaft. The first version of this gate did decompose, and
  // wrote the whole shaft component back into roll_rate_applied_ as anti-windup.
  // That was wrong twice over: the pivot has a small shaft component of its own
  // (the smoothed w lags while the shaft swings, so w_smoothed is not
  // perpendicular to the CURRENT shaft), and the writeback ran every tick rather
  // than only when the clamp bit. The result was an accumulator: with the
  // operator commanding no roll at all, circling the tip wound roll_rate_applied_
  // up to the full 1.9 rad/s cap in a couple of seconds and then reversed it --
  // an invented roll, which is the high-frequency whine and the
  // cartesian_motion_generator_joint_acceleration_discontinuity that followed.
  {
    const Eigen::Vector3d shaft_dir = (-base_T_tip.linear().col(2)).normalized();
    const bool roll_active = pose_input_mode_ || homing_;
    double roll = roll_active ? roll_rate_applied_ : 0.0;
    const double pivot_norm = applied_angular.norm();
    if (pivot_norm > max_total_angular_velocity_) {
      // The RCM terms alone are over budget -- nothing for the roll to give
      // back. Only reachable at very shallow insertion, where w_ff = |v|/L
      // blows up; the linear cap upstream is what normally keeps this away.
      applied_angular *= max_total_angular_velocity_ / pivot_norm;
      roll = 0.0;
    } else {
      const double budget = std::sqrt(std::max(
          0.0, max_total_angular_velocity_ * max_total_angular_velocity_ -
                   pivot_norm * pivot_norm));
      roll = std::clamp(roll, -budget, budget);
    }
    if (roll_active) {
      // Anti-windup, and ONLY that: rcmServo integrates roll_rate_applied_
      // across ticks, so leaving it above what actually went out would make the
      // roll keep winding while clipped and then lag when the budget frees
      // again. When nothing was clipped this assignment is a no-op by
      // construction -- it can only ever write back the roll, never the pivot.
      roll_rate_applied_ = roll;
      applied_angular += roll * shaft_dir;
    }
  }

  {
    const Eigen::Vector3d shaft_dir = (-base_T_tip.linear().col(2)).normalized();
    Eigen::Vector3d delta = applied_angular - last_command_angular_;
    double along = delta.dot(shaft_dir);
    Eigen::Vector3d perpendicular = delta - along * shaft_dir;
    along = std::clamp(along, -max_roll_acceleration_ * dt, max_roll_acceleration_ * dt);
    const double perpendicular_step = max_total_angular_acceleration_ * dt;
    if (perpendicular.norm() > perpendicular_step) {
      perpendicular *= perpendicular_step / perpendicular.norm();
    }
    applied_angular = last_command_angular_ + along * shaft_dir + perpendicular;
    last_command_angular_ = applied_angular;
  }

  if (!franka_cartesian_velocity_->setCommand(applied_linear, applied_angular)) {
    RCLCPP_FATAL(get_node()->get_logger(), "Failed to write the Cartesian velocity command.");
    return controller_interface::return_type::ERROR;
  }

  publish_accumulator_ += dt;
  if (publish_tf_ && publish_rate_ > 0.0 && publish_accumulator_ >= 1.0 / publish_rate_) {
    publish_accumulator_ = 0.0;
    publishFrames(time, base_T_tip);
  }
  return controller_interface::return_type::OK;
}

bool LaparoTwistController::resolveFrankaModel() {
  const std::string model_name = arm_prefix_ + robot_type_ + "/robot_model";
  const std::string state_name = arm_prefix_ + robot_type_ + "/robot_state";
  franka_model_ = nullptr;
  franka_state_ = nullptr;
  for (const auto& interface : state_interfaces_) {
    if (interface.get_name() == model_name) {
      franka_model_ = bitCast<franka_hardware::Model*>(interface.get_value());
    } else if (interface.get_name() == state_name) {
      franka_state_ = bitCast<franka::RobotState*>(interface.get_value());
    }
  }
  if (franka_model_ == nullptr || franka_state_ == nullptr) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "Could not claim '%s' / '%s'. Is robot_type ('%s') right, and is this real "
                 "hardware? Mock hardware does not export them.",
                 model_name.c_str(), state_name.c_str(), robot_type_.c_str());
    return false;
  }
  if (joint_limit_governor_) {
    RCLCPP_INFO(get_node()->get_logger(),
                "Joint-limit governor on: the command fades out over the last %.2f rad before "
                "any stop.", governor_activation_);
  }
  return true;
}

bool LaparoTwistController::resolvePoseStateIndices() {
  for (std::size_t i = 0; i < k_pose_elements; ++i) {
    const std::string name = arm_prefix_ + std::to_string(i) + "/cartesian_pose_state";
    const auto match = std::find_if(
        state_interfaces_.begin(), state_interfaces_.end(),
        [&name](const auto& interface) { return interface.get_name() == name; });
    if (match == state_interfaces_.end()) {
      RCLCPP_FATAL(get_node()->get_logger(), "State interface '%s' was not claimed.", name.c_str());
      return false;
    }
    pose_state_index_[i] = static_cast<std::size_t>(std::distance(state_interfaces_.begin(), match));
  }
  return true;
}

Eigen::Isometry3d LaparoTwistController::readTipPose() const {
  // O_T_EE arrives column-major: element (row, col) lives at index 4 * col + row.
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  for (int col = 0; col < 3; ++col) {
    for (int row = 0; row < 3; ++row) {
      pose.linear()(row, col) = state_interfaces_[pose_state_index_[4 * col + row]].get_value();
    }
  }
  for (int row = 0; row < 3; ++row) {
    pose.translation()(row) = state_interfaces_[pose_state_index_[12 + row]].get_value();
  }
  return pose;
}

bool LaparoTwistController::isSaneTransform(const Eigen::Isometry3d& transform) {
  if (!transform.matrix().allFinite()) {
    return false;
  }
  const Eigen::Matrix3d rotation = transform.linear();
  const bool orthonormal =
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() < 1e-3;
  // The tip sits ~0.5 m past the flange, so a plausible pose is never at the origin.
  return orthonormal && transform.translation().norm() > 0.05;
}

void LaparoTwistController::publishFrames(const rclcpp::Time& time,
                                          const Eigen::Isometry3d& base_T_tip) {
  const auto fill = [&time](geometry_msgs::msg::TransformStamped& out,
                            const Eigen::Isometry3d& pose) {
    out.header.stamp = time;
    out.transform.translation.x = pose.translation().x();
    out.transform.translation.y = pose.translation().y();
    out.transform.translation.z = pose.translation().z();
    const Eigen::Quaterniond orientation(pose.linear());
    out.transform.rotation.x = orientation.x();
    out.transform.rotation.y = orientation.y();
    out.transform.rotation.z = orientation.z();
    out.transform.rotation.w = orientation.w();
  };

  if (tf_publisher_ && tf_publisher_->trylock()) {
    fill(tf_publisher_->msg_.transforms[0], base_T_trocar_);
    fill(tf_publisher_->msg_.transforms[1], base_T_tip);
    tf_publisher_->unlockAndPublish();
  }
  // The teleop anchors its clutch on this: it needs the shaft axis at press and
  // the measured tip at release.
  if (tip_publisher_ && tip_publisher_->trylock()) {
    auto& message = tip_publisher_->msg_;
    message.header.stamp = time;
    message.pose.position.x = base_T_tip.translation().x();
    message.pose.position.y = base_T_tip.translation().y();
    message.pose.position.z = base_T_tip.translation().z();
    const Eigen::Quaterniond orientation(base_T_tip.linear());
    message.pose.orientation.x = orientation.x();
    message.pose.orientation.y = orientation.y();
    message.pose.orientation.z = orientation.z();
    message.pose.orientation.w = orientation.w();
    tip_publisher_->unlockAndPublish();
  }
  if (homing_publisher_ && homing_publisher_->trylock()) {
    homing_publisher_->msg_.data = homing_active_.load();
    homing_publisher_->unlockAndPublish();
  }
  if (trocar_publisher_ && trocar_publisher_->trylock()) {
    auto& message = trocar_publisher_->msg_;
    message.header.stamp = time;
    message.pose.position.x = base_T_trocar_.translation().x();
    message.pose.position.y = base_T_trocar_.translation().y();
    message.pose.position.z = base_T_trocar_.translation().z();
    const Eigen::Quaterniond orientation(base_T_trocar_.linear());
    message.pose.orientation.x = orientation.x();
    message.pose.orientation.y = orientation.y();
    message.pose.orientation.z = orientation.z();
    message.pose.orientation.w = orientation.w();
    trocar_publisher_->unlockAndPublish();
  }
}

bool LaparoTwistController::applyTcpFrame() {
  // Desk only holds F_T_NE (z = 0.2 m, rpy 180/0/135). The remaining 317 mm
  // out to the real tip go in here, negative because NE is flipped by roll 180.
  // The result, F_T_EE, is exactly the URDF `tool_tip` frame.
  auto client = get_node()->create_client<franka_msgs::srv::SetTCPFrame>(
      "service_server/set_tcp_frame");
  if (!client->wait_for_service(k_service_timeout)) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "Service 'service_server/set_tcp_frame' is unavailable. Is franka.launch.py up?");
    return false;
  }

  auto request = std::make_shared<franka_msgs::srv::SetTCPFrame::Request>();
  request->transformation = {1.0, 0.0, 0.0, 0.0, 0.0, 1.0,        0.0, 0.0,
                             0.0, 0.0, 1.0, 0.0, 0.0, 0.0, ne_t_ee_z_, 1.0};

  auto future = client->async_send_request(request);
  if (future.wait_for(k_service_timeout) != std::future_status::ready) {
    RCLCPP_FATAL(get_node()->get_logger(), "Timed out waiting for set_tcp_frame.");
    return false;
  }
  const auto response = future.get();
  if (!response->success) {
    RCLCPP_FATAL(get_node()->get_logger(), "set_tcp_frame failed: %s", response->error.c_str());
    return false;
  }
  RCLCPP_INFO(get_node()->get_logger(),
              "NE_T_EE set to z = %.6f m; the robot's EE frame is now the tool tip.", ne_t_ee_z_);
  return true;
}

bool LaparoTwistController::applyDefaultCollisionBehavior() {
  auto client = get_node()->create_client<franka_msgs::srv::SetFullCollisionBehavior>(
      "service_server/set_full_collision_behavior");
  if (!client->wait_for_service(k_service_timeout)) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "Service 'service_server/set_full_collision_behavior' is unavailable.");
    return false;
  }

  auto future = client->async_send_request(defaultCollisionRequest());
  if (future.wait_for(k_service_timeout) != std::future_status::ready) {
    RCLCPP_FATAL(get_node()->get_logger(), "Timed out waiting for set_full_collision_behavior.");
    return false;
  }
  const auto response = future.get();
  if (!response->success) {
    RCLCPP_FATAL(get_node()->get_logger(), "set_full_collision_behavior failed: %s",
                 response->error.c_str());
    return false;
  }
  RCLCPP_INFO(get_node()->get_logger(), "Default collision behavior set.");
  return true;
}

}  // namespace laparo_twist_controller

#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(laparo_twist_controller::LaparoTwistController,
                       controller_interface::ControllerInterface)
