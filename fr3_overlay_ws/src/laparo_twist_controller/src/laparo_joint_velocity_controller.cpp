#include <laparo_twist_controller/laparo_joint_velocity_controller.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <franka_msgs/srv/set_tcp_frame.hpp>

namespace {

constexpr auto k_service_timeout = std::chrono::seconds(5);
/// The ros2_control update period. Also the period libfranka's own rate limiter
/// assumes, so the reproduction of it below uses this rather than the measured
/// `dt`: the firmware checks against ITS 1 ms cycle, and a jittered dt would
/// hand out a step the firmware will not accept.
constexpr double k_control_period = 0.001;

/// FR3 joint limits, from franka_description/robots/fr3/joint_limits.yaml.
constexpr std::array<double, 7> k_joint_lower{-2.9007, -1.8361, -2.9007, -3.0770,
                                              -2.8763, 0.4398, -3.0508};
constexpr std::array<double, 7> k_joint_upper{2.9007, 1.8361, 2.9007, -0.1169,
                                              2.8763, 4.6216, 3.0508};

/// Same file, `limit/velocity` and the `position_based_velocity_limits` block.
/// FR3's velocity ceiling is not a constant: it tapers to zero as a joint nears
/// a stop, so that the joint can always be braked inside the room it has left.
constexpr std::array<double, 7> k_joint_velocity_max{2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};
constexpr std::array<double, 7> k_joint_velocity_offset{0.6520, 0.2500, 0.2005, 0.3542,
                                                        0.5738, 0.4885, 0.4592};
constexpr std::array<double, 7> k_joint_deceleration{6.0, 2.585, 3.5, 4.0, 17.0, 5.5, 17.0};
/// franka::kJointVelocityLimitsTolerance with kTolNumberPacketsLost == 0.
constexpr double k_velocity_limit_tolerance = 1e-3;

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

namespace {

std::array<double, 7> toArray(const Eigen::Matrix<double, 7, 1>& q) {
  std::array<double, 7> out{};
  Eigen::Map<Eigen::Matrix<double, 7, 1>>(out.data()) = q;
  return out;
}

}  // namespace

// ===========================================================================
// Task layer. Everything down to update()'s IK call is transcribed from
// LaparoTwistController; see the header for why it is a transcription and not a
// refactor. Comments there explain each layer's history and are not repeated.
// ===========================================================================

double LaparoJointVelocityController::rollCorrection(const Eigen::Isometry3d& base_T_tip,
                                                     const Eigen::Vector3d& shaft) {
  const RollCommand roll = *roll_buffer_.readFromRT();
  Eigen::Vector3d actual = base_T_tip.linear().col(0);
  actual -= actual.dot(shaft) * shaft;
  if (actual.norm() < 1e-6) {
    return 0.0;
  }
  actual.normalize();

  if (!roll.clutch || !roll_anchored_) {
    roll_reference_ = actual;
    roll_twist_prev_ = roll.twist;
    roll_anchored_ = true;
    roll_rate_ff_ = 0.0;
    return 0.0;
  }

  roll_reference_ -= roll_reference_.dot(shaft) * shaft;
  if (roll_reference_.norm() < 1e-6) {
    roll_reference_ = actual;
    return 0.0;
  }
  roll_reference_.normalize();

  const double increment = roll.twist - roll_twist_prev_;
  roll_twist_prev_ = roll.twist;
  const double alpha = std::min(1.0, k_control_period / std::max(feedforward_filter_, 1e-6));
  roll_rate_ff_ += alpha * (increment / k_control_period - roll_rate_ff_);
  roll_reference_ = Eigen::AngleAxisd(increment, shaft) * roll_reference_;
  roll_reference_ -= roll_reference_.dot(shaft) * shaft;
  roll_reference_.normalize();

  return std::atan2(actual.cross(roll_reference_).dot(shaft), actual.dot(roll_reference_));
}

LaparoJointVelocityController::Matrix57d LaparoJointVelocityController::rollFreeJacobian(
    const Matrix67d& jacobian, const Eigen::Vector3d& shaft, Eigen::Vector3d& e1,
    Eigen::Vector3d& e2) {
  // Any pair spanning the plane across the shaft will do: the row space of the
  // result, and with it the solve and the nullspace, does not depend on which.
  const Eigen::Vector3d seed =
      std::abs(shaft.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
  e1 = shaft.cross(seed).normalized();
  e2 = shaft.cross(e1);
  Matrix57d task;
  task.topRows<3>() = jacobian.topRows<3>();
  task.row(3) = e1.transpose() * jacobian.bottomRows<3>();
  task.row(4) = e2.transpose() * jacobian.bottomRows<3>();
  return task;
}

double LaparoJointVelocityController::shaftRoll(const Eigen::Matrix3d& base_R_tip) const {
  const Eigen::Vector3d shaft = -base_R_tip.col(2);
  Eigen::Vector3d reference = home_tool_x_ - home_tool_x_.dot(shaft) * shaft;
  if (reference.norm() < 1e-6) {
    return 0.0;
  }
  reference.normalize();
  const Eigen::Vector3d actual = base_R_tip.col(0);
  return std::atan2(reference.cross(actual).dot(shaft), reference.dot(actual));
}

double LaparoJointVelocityController::jointLimitScale(const Eigen::Matrix<double, 6, 1>& twist,
                                                      const Matrix67d& jacobian) const {
  if (!joint_limit_governor_ || franka_state_ == nullptr) {
    return 1.0;
  }
  const std::array<double, 7> q = franka_state_->q;

  // Damped least squares rather than a plain pseudo-inverse: near a singular
  // configuration the plain one blows up and would slam the governor shut.
  constexpr double kDamping = 1e-4;
  Vector7d joint_velocity;
  if (free_roll_now_) {
    // The same question asked of the task that is actually solved: with the roll
    // free the arm does not turn about the shaft to follow this twist.
    Eigen::Vector3d e1;
    Eigen::Vector3d e2;
    const Matrix57d task = rollFreeJacobian(jacobian, shaft_now_, e1, e2);
    Eigen::Matrix<double, 5, 1> rate;
    rate << twist.head<3>(), e1.dot(twist.tail<3>()), e2.dot(twist.tail<3>());
    const Eigen::Matrix<double, 5, 5> TTt =
        task * task.transpose() + kDamping * Eigen::Matrix<double, 5, 5>::Identity();
    joint_velocity = task.transpose() * TTt.ldlt().solve(rate);
  } else {
    const Eigen::Matrix<double, 6, 6> JJt =
        jacobian * jacobian.transpose() + kDamping * Eigen::Matrix<double, 6, 6>::Identity();
    joint_velocity = jacobian.transpose() * JJt.ldlt().solve(twist);
  }

  double scale = 1.0;
  for (std::size_t i = 0; i < k_joints; ++i) {
    // Only the stop this joint is actually heading for matters. Motion that
    // moves it AWAY stays unrestricted, so the operator can always back out of
    // a corner rather than being locked in it.
    double margin = 0.0;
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

Eigen::Matrix<double, 6, 1> LaparoJointVelocityController::rcmServo(
    const Eigen::Isometry3d& base_T_tip, const PoseCommand& target) {
  const Eigen::Vector3d p_tip = base_T_tip.translation();
  const Eigen::Vector3d p_rcm = base_T_trocar_.translation();

  const Eigen::Vector3d r = p_tip - p_rcm;
  const double depth = r.norm();
  if (depth < 1e-3) {
    return Eigen::Matrix<double, 6, 1>::Zero();
  }
  const Eigen::Vector3d u = r / depth;
  const Eigen::Vector3d shaft = -base_T_tip.linear().col(2);

  Eigen::Vector3d to_target = target.position - p_rcm;
  double target_depth = to_target.norm();
  if (target_depth < 1e-6 || to_target.dot(u) <= 0.0) {
    to_target = u;
    target_depth = min_depth_;
  }
  const Eigen::Vector3d p_target =
      p_rcm + to_target.normalized() * std::clamp(target_depth, min_depth_, max_depth_);

  const double alpha = std::min(1.0, k_control_period / std::max(feedforward_filter_, 1e-6));
  if (target_history_valid_) {
    const Eigen::Vector3d raw = (p_target - target_prev_) / k_control_period;
    target_velocity_ += alpha * (raw - target_velocity_);
  } else {
    target_velocity_.setZero();
    target_history_valid_ = true;
  }
  target_prev_ = p_target;
  Eigen::Vector3d v = feedforward_gain_ * target_velocity_ + position_gain_ * (p_target - p_tip);

  const double error_norm = (p_target - p_tip).norm();
  const double lag = std::max(command_smoothing_time_, 0.0) + std::max(brake_lag_margin_, 0.0);
  const double brake_speed =
      -max_linear_acceleration_ * lag +
      std::sqrt(std::pow(max_linear_acceleration_ * lag, 2.0) +
                2.0 * max_linear_acceleration_ * error_norm);
  if (v.norm() > brake_speed && v.norm() > 1e-12) {
    v *= brake_speed / v.norm();
  }

  const Eigen::Vector3d w_ff = u.cross(v) / depth;
  const Eigen::Vector3d w_rcm = rcm_gain_ * shaft.cross(u);

  const double roll_error = rollCorrection(base_T_tip, shaft);
  double roll_rate = roll_gain_ * roll_error + feedforward_gain_ * roll_rate_ff_;
  const double roll_lag = std::max(command_smoothing_time_, 0.0);
  const double roll_brake =
      -max_roll_acceleration_ * roll_lag +
      std::sqrt(std::pow(max_roll_acceleration_ * roll_lag, 2.0) +
                2.0 * max_roll_acceleration_ * std::abs(roll_error));
  roll_rate = std::clamp(roll_rate, -roll_brake, roll_brake);
  roll_rate = std::clamp(roll_rate, -max_roll_velocity_, max_roll_velocity_);
  const double roll_alpha =
      command_smoothing_time_ > 0.0 ? std::min(1.0, k_control_period / command_smoothing_time_)
                                    : 1.0;
  const double roll_smoothed = roll_rate_applied_ + roll_alpha * (roll_rate - roll_rate_applied_);
  const double roll_step = max_roll_acceleration_ * k_control_period;
  roll_rate_applied_ += std::clamp(roll_smoothed - roll_rate_applied_, -roll_step, roll_step);

  Eigen::Matrix<double, 6, 1> twist;
  twist << v, w_ff + w_rcm;
  return twist;
}

Eigen::Matrix<double, 6, 1> LaparoJointVelocityController::homingTwist(
    const Eigen::Isometry3d& base_T_tip, bool& arrived) {
  arrived = false;
  const Eigen::Vector3d p_tip = base_T_tip.translation();
  const Eigen::Vector3d p_rcm = base_T_trocar_.translation();
  const Eigen::Vector3d r = p_tip - p_rcm;
  const double depth = r.norm();
  if (depth < 1e-3) {
    arrived = true;
    return Eigen::Matrix<double, 6, 1>::Zero();
  }
  const Eigen::Vector3d u = r / depth;
  const Eigen::Vector3d shaft = -base_T_tip.linear().col(2);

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

  const Eigen::Vector3d w_ff = u.cross(v) / depth;
  const Eigen::Vector3d w_rcm = rcm_gain_ * shaft.cross(u);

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

  // The posture check joins the arrival test only when we are actually steering
  // the posture. Leaving it in unconditionally would hang the return whenever
  // homing_restore_posture is off, because nothing would be closing that error.
  bool posture_home = true;
  if (homing_restore_posture_ && home_q_valid_ && franka_state_ != nullptr) {
    posture_home = (jointPositions() - home_q_).cwiseAbs().maxCoeff() <= homing_posture_tolerance_;
  }
  arrived = error_norm <= homing_position_tolerance_ &&
            std::abs(roll_error) <= homing_roll_tolerance_ && posture_home;

  Eigen::Matrix<double, 6, 1> twist;
  twist << v, w_ff + w_rcm;
  return twist;
}

// ===========================================================================
// IK layer -- this is what the controller adds over the Cartesian one.
// ===========================================================================

LaparoJointVelocityController::Vector7d LaparoJointVelocityController::jointPositions() const {
  return Eigen::Map<const Vector7d>(franka_state_->q.data());
}

LaparoJointVelocityController::Matrix67d LaparoJointVelocityController::tipJacobian(
    const Vector7d& q) const {
  const auto jacobian = franka_model_->zeroJacobian(franka::Frame::kEndEffector, toArray(q),
                                                    franka_state_->F_T_EE, franka_state_->EE_T_K);
  return Eigen::Map<const Matrix67d>(jacobian.data());
}

double LaparoJointVelocityController::elbowUp(const Vector7d& q) const {
  const std::array<double, 7> q_array = toArray(q);
  const auto position = [&](franka::Frame frame) {
    const auto pose =
        franka_model_->pose(frame, q_array, franka_state_->F_T_EE, franka_state_->EE_T_K);
    return Eigen::Vector3d(pose[12], pose[13], pose[14]);  // column-major 4x4
  };
  const Eigen::Vector3d shoulder = position(franka::Frame::kJoint2);
  const Eigen::Vector3d elbow = position(franka::Frame::kJoint4);
  const Eigen::Vector3d wrist = position(franka::Frame::kJoint6);

  const Eigen::Vector3d arm = elbow - shoulder;
  const double reach = arm.norm();
  Eigen::Vector3d chord = wrist - shoulder;
  const double chord_norm = chord.norm();
  if (reach < 1e-9 || chord_norm < 1e-9) {
    return 0.0;
  }
  chord /= chord_norm;
  // The component of shoulder->elbow that is perpendicular to shoulder->wrist IS
  // the swivel: it is the only part of the elbow's position the redundant DoF
  // can move. Dividing by `reach` (never near zero on an FR3, ~0.36 m in every
  // pose) makes this a cosine rather than a length, so one gain works everywhere.
  const Eigen::Vector3d perpendicular = arm - arm.dot(chord) * chord;
  return perpendicular.dot(elbow_up_axis_) / reach;
}

double LaparoJointVelocityController::postureCost(const Vector7d& q) const {
  const Matrix67d jacobian = tipJacobian(q);

  // log sqrt(det(J J^T)) = 0.5 log det(J J^T). The log is what makes this behave
  // like a barrier against singularities instead of a mild preference.
  double squared_volume = 0.0;
  double roll_cost = 0.0;
  if (free_roll_now_) {
    // The volume of the task that is solved (5 rows), at THIS q: one more model
    // call for the shaft direction, so that the gradient sees the plane turn.
    const auto pose = franka_model_->pose(franka::Frame::kEndEffector, toArray(q),
                                          franka_state_->F_T_EE, franka_state_->EE_T_K);
    const Eigen::Matrix3d base_R_tip =
        Eigen::Map<const Eigen::Matrix4d>(pose.data()).topLeftCorner<3, 3>();
    Eigen::Vector3d e1;
    Eigen::Vector3d e2;
    const Matrix57d task = rollFreeJacobian(jacobian, -base_R_tip.col(2), e1, e2);
    squared_volume = (task * task.transpose()).determinant();
    // The wrist takes the arm's roll out again, but only over its own travel.
    const double room = free_roll_range_ - std::abs(shaftRoll(base_R_tip));
    if (room < free_roll_activation_) {
      const double deficit = (free_roll_activation_ - room) / free_roll_activation_;
      roll_cost = joint_limit_gain_ * deficit * deficit;
    }
  } else {
    squared_volume = (jacobian * jacobian.transpose()).determinant();
  }
  double cost =
      -manipulability_gain_ * 0.5 * std::log(std::max(squared_volume, 1e-24)) + roll_cost;

  // Joint-limit barrier. DORMANT until a joint is within posture_limit_activation
  // of a stop -- an always-on centering term measurably pulls the posture the
  // wrong way, against manipulability (LAPARO_CONTROL_HANDOFF.md 6b).
  for (std::size_t i = 0; i < k_joints; ++i) {
    const int index = static_cast<int>(i);
    const double margin = std::min(q(index) - k_joint_lower[i], k_joint_upper[i] - q(index));
    if (margin < posture_limit_activation_) {
      const double deficit = (posture_limit_activation_ - margin) / posture_limit_activation_;
      cost += joint_limit_gain_ * deficit * deficit;
    }
  }

  // Guarded, not just multiplied by zero: elbowUp() costs three model calls and
  // postureCost runs 14 times per gradient. With the term off (the default) that
  // is 42 calls per gradient tick bought for nothing.
  if (elbow_up_gain_ != 0.0) {
    cost -= elbow_up_gain_ * elbowUp(q);
  }
  return cost;
}

LaparoJointVelocityController::Vector7d LaparoJointVelocityController::postureGradient(
    const Vector7d& q) const {
  Vector7d gradient = Vector7d::Zero();
  for (int i = 0; i < static_cast<int>(k_joints); ++i) {
    Vector7d step = Vector7d::Zero();
    step(i) = gradient_step_;
    gradient(i) = (postureCost(q + step) - postureCost(q - step)) / (2.0 * gradient_step_);
  }
  return gradient;
}

void LaparoJointVelocityController::velocityEnvelope(const Vector7d& q, Vector7d& lower,
                                                     Vector7d& upper) const {
  for (std::size_t i = 0; i < k_joints; ++i) {
    const int index = static_cast<int>(i);
    const double room_up = std::max(0.0, k_joint_upper[i] - q(index));
    const double room_down = std::max(0.0, q(index) - k_joint_lower[i]);
    upper(index) = std::min(k_joint_velocity_max[i],
                            std::max(0.0, -k_joint_velocity_offset[i] +
                                              std::sqrt(2.0 * k_joint_deceleration[i] * room_up))) -
                   k_velocity_limit_tolerance;
    lower(index) = std::max(-k_joint_velocity_max[i],
                            std::min(0.0, k_joint_velocity_offset[i] -
                                              std::sqrt(2.0 * k_joint_deceleration[i] * room_down))) +
                   k_velocity_limit_tolerance;
    // Shave a margin off, but only where the bound is actually PERMITTING
    // motion. Past a stop the bound has crossed zero and become a mandatory
    // retreat; scaling that down would slow the escape instead of adding safety.
    if (upper(index) > 0.0) {
      upper(index) *= velocity_envelope_scale_;
    }
    if (lower(index) < 0.0) {
      lower(index) *= velocity_envelope_scale_;
    }
  }
}

LaparoJointVelocityController::Vector7d LaparoJointVelocityController::limitRate(
    const Vector7d& commanded, const Vector7d& lower, const Vector7d& upper) const {
  // franka::limitRate for joint velocities, reproduced verbatim. It has to live
  // here because franka_hardware constructs Robot with
  // velocity_command_rate_limit_active_{false} and exposes no way to turn it on,
  // so nothing between this line and the firmware bounds anything.
  Vector7d out;
  for (int i = 0; i < static_cast<int>(k_joints); ++i) {
    const double jerk =
        ((commanded(i) - dq_command_(i)) / k_control_period - ddq_command_(i)) / k_control_period;
    const double acceleration =
        ddq_command_(i) + std::clamp(jerk, -max_joint_jerk_, max_joint_jerk_) * k_control_period;
    const double safe_max =
        std::min((max_joint_jerk_ / max_joint_acceleration_) * (upper(i) - dq_command_(i)),
                 max_joint_acceleration_);
    const double safe_min =
        std::max((max_joint_jerk_ / max_joint_acceleration_) * (lower(i) - dq_command_(i)),
                 -max_joint_acceleration_);
    // max(min(a, hi), lo), NOT std::clamp: once a joint is outside its envelope
    // safe_min can exceed safe_max, and std::clamp with lo > hi is undefined
    // behaviour. This nesting is also exactly what libfranka writes, and in that
    // crossed case it yields safe_min -- the mandatory retreat.
    out(i) = dq_command_(i) +
             std::max(std::min(acceleration, safe_max), safe_min) * k_control_period;
  }
  return out;
}

double LaparoJointVelocityController::measuredTipSpeed(const Matrix67d& jacobian) const {
  const Eigen::Map<const Vector7d> dq(franka_state_->dq.data());
  return (jacobian.topRows<3>() * dq).norm();
}

void LaparoJointVelocityController::beginSpeedStop(const Vector7d& q) {
  speed_stop_.store(true);
  speed_guard_.beginStop(dq_command_);

  // Nothing upstream of the joints may carry on or come back by itself.
  homing_ = false;
  operator_engaged_ = false;
  command_is_fresh_ = false;
  applied_twist_.setZero();
  last_command_angular_.setZero();
  roll_rate_applied_ = 0.0;
  roll_rate_ff_ = 0.0;
  roll_anchored_ = false;
  target_history_valid_ = false;
  dq_nullspace_.setZero();
  nullspace_gradient_.setZero();
  posture_countdown_ = 0;
  // "Nothing of the command gets through" -- which is also what makes an upper
  // controller that does not know the latch flag stop on its governor check.
  governor_scale_ = 0.0;

  const double margin = (q - Eigen::Map<const Vector7d>(k_joint_lower.data()))
                            .cwiseMin(Eigen::Map<const Vector7d>(k_joint_upper.data()) - q)
                            .minCoeff();
  RCLCPP_ERROR(get_node()->get_logger(),
               "TIP SPEED STOP: measured %.0f mm/s, limit %.0f mm/s (joint margin %.3f rad). Tip and "
               "posture motion are both off and stay off, return-to-home included. Re-park the arm "
               "and restart this controller to release it.",
               speed_guard_.speed() * 1e3, speed_guard_config_.limit * 1e3, margin);
}

void LaparoJointVelocityController::writeSpeedStop(const Vector7d& q, const Matrix67d& jacobian) {
  homing_request_.store(false);
  homing_active_.store(false);

  // One tick of the limiter's clock, not the measured period: the limiter below
  // works in k_control_period, and a late tick must not turn into a step.
  Vector7d dq = speed_guard_.stopCommand(k_control_period);
  Vector7d lower;
  Vector7d upper;
  velocityEnvelope(q, lower, upper);
  // The envelope closes as a joint nears its stop. Scale the vector, as the
  // normal path does, so that the joints keep their proportions.
  double scale = 1.0;
  for (int i = 0; i < static_cast<int>(k_joints); ++i) {
    const double allowed = dq(i) > 0.0 ? std::max(upper(i), 0.0) : std::max(-lower(i), 0.0);
    if (std::abs(dq(i)) > allowed) {
      scale = std::min(scale, allowed / std::abs(dq(i)));
    }
  }
  dq *= scale;

  const Vector7d dq_next = limitRate(dq, lower, upper);
  ddq_command_ = (dq_next - dq_command_) / k_control_period;
  dq_command_ = dq_next;
  for (std::size_t i = 0; i < k_joints; ++i) {
    command_interfaces_[velocity_command_index_[i]].set_value(dq_command_(static_cast<int>(i)));
  }

  // Keep ~/posture truthful: the log of a stop is what the stop is judged by.
  svd_.compute(jacobian);
  diag_sigma_min_ = svd_.singularValues()(5);
  diag_manipulability_ = svd_.singularValues().prod();
  diag_min_margin_ = (q - Eigen::Map<const Vector7d>(k_joint_lower.data()))
                         .cwiseMin(Eigen::Map<const Vector7d>(k_joint_upper.data()) - q)
                         .minCoeff();
  diag_envelope_use_ = 0.0;
}

bool LaparoJointVelocityController::writeJointVelocities(
    const Eigen::Matrix<double, 6, 1>& twist, const Vector7d& q, const Matrix67d& jacobian,
    double dt) {
  // One SVD buys three things: a damped pseudo-inverse, an EXACT nullspace basis
  // (V's last column, since a 6x7 of rank 6 has a one-dimensional nullspace), and
  // sigma_min for the diagnostics. The exactness matters -- with a damped
  // projector the posture motion leaks into the task, and at sigma = 0.1 that
  // leak is ~1% of the posture velocity, which is millimetres per second of tip
  // drift on a tool that is inside a patient.
  //
  // With the shaft roll free (see `free_shaft_roll_`) the same is done on the
  // 5-row task, and the nullspace is V's last TWO columns.
  Vector7d dq_task = Vector7d::Zero();
  double manipulability = 1.0;
  Eigen::Matrix<double, 7, 2> null_plane = Eigen::Matrix<double, 7, 2>::Zero();
  Vector7d null_basis = Vector7d::Zero();
  const bool roll_free = free_roll_now_;
  if (roll_free) {
    Eigen::Vector3d e1;
    Eigen::Vector3d e2;
    const Matrix57d task = rollFreeJacobian(jacobian, shaft_now_, e1, e2);
    Eigen::Matrix<double, 5, 1> rate;
    rate << twist.head<3>(), e1.dot(twist.tail<3>()), e2.dot(twist.tail<3>());
    svd5_.compute(task);
    const auto& sigma = svd5_.singularValues();
    diag_sigma_min_ = sigma(sigma.size() - 1);
    for (int i = 0; i < sigma.size(); ++i) {
      const double weight = sigma(i) / (sigma(i) * sigma(i) + task_damping_);
      dq_task += weight * svd5_.matrixV().col(i) * (svd5_.matrixU().col(i).dot(rate));
      manipulability *= sigma(i);
    }
    null_plane = svd5_.matrixV().rightCols<2>();
  } else {
    svd_.compute(jacobian);
    const auto& sigma = svd_.singularValues();
    diag_sigma_min_ = sigma(sigma.size() - 1);
    for (int i = 0; i < sigma.size(); ++i) {
      // sigma/(sigma^2 + lambda^2): the same damped least squares the governor
      // uses, written through the SVD so the projector below can be exact.
      const double weight = sigma(i) / (sigma(i) * sigma(i) + task_damping_);
      dq_task += weight * svd_.matrixV().col(i) * (svd_.matrixU().col(i).dot(twist));
      manipulability *= sigma(i);
    }
    null_basis = svd_.matrixV().col(6);
  }
  // (n . x) n for one direction, N (N^T x) for the plane: both are invariant to
  // the sign (and, for the plane, to the choice) of the basis the SVD returns.
  const auto into_nullspace = [&](const Vector7d& x) -> Vector7d {
    if (roll_free) {
      return null_plane * (null_plane.transpose() * x);
    }
    return null_basis * null_basis.dot(x);
  };

  // ---- posture, in the nullspace of the task ----------------------------
  // `operator_engaged_`, not `command_is_fresh_`: the teleop publishes a target
  // for as long as it runs, clutch held or not, so freshness alone keeps this
  // term on with nobody holding the pen (see `posture_requires_clutch_`).
  const bool posture_active =
      posture_optimization_ && (homing_ || operator_engaged_ || posture_when_idle_);
  Vector7d desired_nullspace = Vector7d::Zero();
  if (!posture_active) {
    // So the first tick of the next press works from a gradient taken at the
    // posture the arm is in then, not from one left over from the last press.
    posture_countdown_ = 0;
  }
  if (posture_active) {
    if (homing_ && homing_restore_posture_ && home_q_valid_) {
      // Return-to-home can restore the ELBOW too, which the Cartesian controller
      // structurally cannot (HANDOFF 12: "the tip pose is restored exactly; the
      // elbow is not commandable in this mode"). Here it is.
      desired_nullspace = -homing_gain_ * (q - home_q_);
    } else {
      if (--posture_countdown_ <= 0) {
        nullspace_gradient_ = postureGradient(q);
        posture_countdown_ = std::max(1, posture_update_divisor_);
      }
      desired_nullspace = -nullspace_gain_ * nullspace_gradient_;
    }
  }
  // The projection (n . x) n is invariant to the sign of n, which is the whole
  // answer to the SVD sign-flip hazard: an undefined sign cannot reach the
  // command because it appears twice.
  Vector7d dq_null = into_nullspace(desired_nullspace);
  if (dq_null.norm() > max_nullspace_velocity_) {
    dq_null *= max_nullspace_velocity_ / dq_null.norm();
  }
  // Filtered so that gating the posture term on and off, and refreshing the
  // gradient only every posture_update_divisor ticks, cannot step the command.
  const double beta = nullspace_smoothing_time_ > 0.0
                          ? std::min(1.0, dt / nullspace_smoothing_time_)
                          : 1.0;
  dq_nullspace_ += beta * (dq_null - dq_nullspace_);

  // Projected AGAIN, after the filter. The filter state is a blend of the last
  // ~0.2 s of null directions, and the null direction turns as the posture
  // moves, so the blend lags it and is no longer inside the nullspace of THIS
  // tick's Jacobian. Sent as it was, about 3% of a 0.3 rad/s posture motion
  // landed in the task: 8 mm/s at the tip. While the clutch is held the position
  // loop hides that as a standing error of a millimetre or two; released, the
  // target followed the tip and nothing opposed it -- 32 mm in 6 s on the right
  // arm (2026-11-19, HISTORY 23). Same (n . x) n form as above, so the sign of n
  // still cancels.
  const Vector7d dq_posture = into_nullspace(dq_nullspace_);

  Vector7d dq_desired = dq_task + dq_posture;
  if (!dq_desired.allFinite()) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "Joint velocity solve produced a non-finite command; stopping.");
    for (std::size_t i = 0; i < k_joints; ++i) {
      command_interfaces_[velocity_command_index_[i]].set_value(0.0);
    }
    return false;
  }

  // ---- FR3's velocity envelope ------------------------------------------
  Vector7d lower;
  Vector7d upper;
  velocityEnvelope(q, lower, upper);

  // Scale the whole vector down rather than clipping one joint, so the Cartesian
  // direction of the motion survives. Clipping a single joint would keep the arm
  // moving while quietly changing where the tip goes.
  double scale = 1.0;
  double envelope_use = 0.0;
  for (int i = 0; i < static_cast<int>(k_joints); ++i) {
    // Capped at 10 only so the diagnostic stays readable: `allowed` goes to zero
    // exactly at a stop, and an unbounded ratio there prints as noise rather
    // than as "there is no room left", which is what it means.
    constexpr double kEnvelopeReportCap = 10.0;
    if (dq_desired(i) > 1e-12) {
      const double allowed = std::max(upper(i), 0.0);
      envelope_use = std::max(envelope_use,
                              std::min(dq_desired(i) / std::max(allowed, 1e-9), kEnvelopeReportCap));
      if (dq_desired(i) > allowed) {
        scale = std::min(scale, allowed / dq_desired(i));
      }
    } else if (dq_desired(i) < -1e-12) {
      const double allowed = std::min(lower(i), 0.0);
      envelope_use = std::max(
          envelope_use, std::min(dq_desired(i) / std::min(allowed, -1e-9), kEnvelopeReportCap));
      if (dq_desired(i) < allowed) {
        scale = std::min(scale, allowed / dq_desired(i));
      }
    }
  }
  diag_envelope_use_ = envelope_use;
  if (scale < 1.0) {
    dq_desired *= std::max(scale, 0.0);
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                         "Joint velocity envelope active: command scaled to %.2f.", scale);
  }

  // ---- acceleration and jerk, then out ----------------------------------
  const Vector7d dq_next = limitRate(dq_desired, lower, upper);
  ddq_command_ = (dq_next - dq_command_) / k_control_period;
  dq_command_ = dq_next;

  for (std::size_t i = 0; i < k_joints; ++i) {
    command_interfaces_[velocity_command_index_[i]].set_value(dq_command_(static_cast<int>(i)));
  }

  // ---- diagnostics -------------------------------------------------------
  // prod(sigma) == sqrt(det(J J^T)), i.e. the same manipulability the posture
  // cost uses, for free from the SVD we already have.
  diag_manipulability_ = manipulability;
  // elbow_up is NOT computed here: it costs three model calls and is only ever
  // read at publish_rate, so publishFrames() works it out when it needs it.
  diag_min_margin_ = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < k_joints; ++i) {
    const int index = static_cast<int>(i);
    diag_min_margin_ = std::min(
        diag_min_margin_, std::min(q(index) - k_joint_lower[i], k_joint_upper[i] - q(index)));
  }
  return true;
}

// ===========================================================================
// Interfaces and lifecycle
// ===========================================================================

controller_interface::InterfaceConfiguration
LaparoJointVelocityController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(k_joints);
  for (std::size_t i = 1; i <= k_joints; ++i) {
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return config;
}

controller_interface::InterfaceConfiguration
LaparoJointVelocityController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(k_pose_elements + 2);
  for (std::size_t i = 0; i < k_pose_elements; ++i) {
    config.names.push_back(arm_prefix_ + std::to_string(i) + "/cartesian_pose_state");
  }
  // Not optional here, unlike in the Cartesian controller: without the model
  // there is no Jacobian, and without a Jacobian there is no controller.
  config.names.push_back(arm_prefix_ + robot_type_ + "/robot_model");
  config.names.push_back(arm_prefix_ + robot_type_ + "/robot_state");
  return config;
}

CallbackReturn LaparoJointVelocityController::on_init() {
  auto_declare<std::string>("arm_prefix", "");
  auto_declare<std::string>("base_frame", "fr3_link0");
  auto_declare<std::string>("trocar_frame", "trocar");
  auto_declare<std::string>("tip_frame", "tool_tip");
  auto_declare<std::string>("robot_type", "fr3");
  auto_declare<double>("trocar_depth", 0.10);
  auto_declare<double>("ne_t_ee_z", -0.317);
  auto_declare<bool>("set_tcp_frame", true);
  auto_declare<bool>("set_default_collision_behavior", true);
  auto_declare<double>("command_timeout", 0.3);
  auto_declare<double>("max_linear_velocity", 0.05);
  auto_declare<double>("max_angular_velocity", 2.0);
  auto_declare<double>("max_linear_acceleration", 0.25);
  auto_declare<double>("max_angular_acceleration", 1.0);
  auto_declare<double>("command_smoothing_time", 0.1);
  auto_declare<std::string>("twist_reference_point", "trocar");
  auto_declare<std::string>("input_mode", "pose");
  auto_declare<double>("position_gain", 6.0);
  auto_declare<double>("rcm_gain", 8.0);
  auto_declare<double>("roll_gain", 6.0);
  auto_declare<double>("max_roll_velocity", 1.8);
  auto_declare<double>("max_roll_acceleration", 3.5);
  auto_declare<double>("feedforward_gain", 0.0);
  auto_declare<double>("feedforward_filter", 0.02);
  auto_declare<double>("max_measured_tip_speed", TipSpeedGuard::Config{}.limit);
  auto_declare<double>("tip_speed_filter_time", TipSpeedGuard::Config{}.filter_time);
  auto_declare<double>("tip_speed_hold_time", TipSpeedGuard::Config{}.hold_time);
  auto_declare<double>("brake_lag_margin", 0.10);
  auto_declare<double>("max_total_angular_acceleration", 1.5);
  auto_declare<double>("max_total_angular_velocity", 2.0);
  auto_declare<double>("min_depth", 0.01);
  auto_declare<double>("max_depth", 0.30);
  auto_declare<bool>("publish_tf", true);
  auto_declare<double>("publish_rate", 100.0);
  auto_declare<bool>("joint_limit_governor", true);
  auto_declare<double>("governor_activation", 0.35);

  auto_declare<double>("homing_speed", 0.02);
  auto_declare<double>("homing_gain", 2.0);
  auto_declare<double>("homing_timeout", 30.0);
  auto_declare<double>("homing_position_tolerance", 0.002);
  auto_declare<double>("homing_roll_tolerance", 0.035);
  auto_declare<double>("homing_posture_tolerance", 0.05);
  auto_declare<bool>("homing_restore_posture", true);

  auto_declare<double>("task_damping", 1e-4);
  auto_declare<bool>("posture_optimization", true);
  auto_declare<double>("nullspace_gain", 5.0);
  auto_declare<double>("manipulability_gain", 1.0);
  auto_declare<double>("joint_limit_gain", 5.0);
  auto_declare<double>("elbow_up_gain", 1.0);
  auto_declare<double>("posture_limit_activation", 0.35);
  auto_declare<double>("max_nullspace_velocity", 0.3);
  auto_declare<double>("nullspace_smoothing_time", 0.2);
  auto_declare<int>("posture_update_divisor", 10);
  auto_declare<double>("gradient_step", 1e-4);
  auto_declare<std::vector<double>>("elbow_up_axis", {0.0, 0.0, 1.0});
  auto_declare<bool>("posture_when_idle", false);
  auto_declare<bool>("posture_requires_clutch", true);
  auto_declare<bool>("free_shaft_roll", false);
  auto_declare<double>("free_roll_range", 1.0);
  auto_declare<double>("free_roll_activation", 0.35);
  auto_declare<double>("max_joint_acceleration", 8.0);
  auto_declare<double>("max_joint_jerk", 4000.0);
  auto_declare<double>("velocity_envelope_scale", 0.95);
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaparoJointVelocityController::on_configure(
    const rclcpp_lifecycle::State& /*previous*/) {
  auto node = get_node();

  const std::string raw_prefix = node->get_parameter("arm_prefix").as_string();
  arm_prefix_ = raw_prefix.empty() ? "" : raw_prefix + "_";

  // Same invariant as the Cartesian controller: franka_hardware namespaces its
  // parameter services by the arm prefix, and we reach them by a RELATIVE name.
  const std::string ns = node->get_namespace();
  const std::string expected = raw_prefix.empty() ? "/" : "/" + raw_prefix;
  if (ns != expected) {
    RCLCPP_FATAL(node->get_logger(),
                 "arm_prefix ('%s') and this controller's namespace ('%s') disagree; they must "
                 "match. Launch this arm with namespace:=%s arm_prefix:=%s.",
                 raw_prefix.c_str(), ns.c_str(), raw_prefix.empty() ? "''" : raw_prefix.c_str(),
                 raw_prefix.empty() ? "''" : raw_prefix.c_str());
    return CallbackReturn::ERROR;
  }

  base_frame_ = node->get_parameter("base_frame").as_string();
  trocar_frame_ = node->get_parameter("trocar_frame").as_string();
  tip_frame_ = node->get_parameter("tip_frame").as_string();
  robot_type_ = node->get_parameter("robot_type").as_string();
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
  max_roll_acceleration_ = node->get_parameter("max_roll_acceleration").as_double();
  feedforward_gain_ = node->get_parameter("feedforward_gain").as_double();
  feedforward_filter_ = node->get_parameter("feedforward_filter").as_double();
  brake_lag_margin_ = node->get_parameter("brake_lag_margin").as_double();
  max_total_angular_acceleration_ =
      node->get_parameter("max_total_angular_acceleration").as_double();
  max_total_angular_velocity_ = node->get_parameter("max_total_angular_velocity").as_double();
  min_depth_ = node->get_parameter("min_depth").as_double();
  max_depth_ = node->get_parameter("max_depth").as_double();
  publish_tf_ = node->get_parameter("publish_tf").as_bool();
  publish_rate_ = node->get_parameter("publish_rate").as_double();
  joint_limit_governor_ = node->get_parameter("joint_limit_governor").as_bool();
  governor_activation_ = node->get_parameter("governor_activation").as_double();

  homing_speed_ = node->get_parameter("homing_speed").as_double();
  homing_gain_ = node->get_parameter("homing_gain").as_double();
  homing_timeout_ = node->get_parameter("homing_timeout").as_double();
  homing_position_tolerance_ = node->get_parameter("homing_position_tolerance").as_double();
  homing_roll_tolerance_ = node->get_parameter("homing_roll_tolerance").as_double();
  homing_posture_tolerance_ = node->get_parameter("homing_posture_tolerance").as_double();
  homing_restore_posture_ = node->get_parameter("homing_restore_posture").as_bool();

  task_damping_ = node->get_parameter("task_damping").as_double();
  posture_optimization_ = node->get_parameter("posture_optimization").as_bool();
  nullspace_gain_ = node->get_parameter("nullspace_gain").as_double();
  manipulability_gain_ = node->get_parameter("manipulability_gain").as_double();
  joint_limit_gain_ = node->get_parameter("joint_limit_gain").as_double();
  elbow_up_gain_ = node->get_parameter("elbow_up_gain").as_double();
  posture_limit_activation_ = node->get_parameter("posture_limit_activation").as_double();
  max_nullspace_velocity_ = node->get_parameter("max_nullspace_velocity").as_double();
  nullspace_smoothing_time_ = node->get_parameter("nullspace_smoothing_time").as_double();
  posture_update_divisor_ = static_cast<int>(node->get_parameter("posture_update_divisor").as_int());
  gradient_step_ = node->get_parameter("gradient_step").as_double();
  posture_when_idle_ = node->get_parameter("posture_when_idle").as_bool();
  posture_requires_clutch_ = node->get_parameter("posture_requires_clutch").as_bool();
  free_shaft_roll_ = node->get_parameter("free_shaft_roll").as_bool();
  free_roll_range_ = node->get_parameter("free_roll_range").as_double();
  free_roll_activation_ = node->get_parameter("free_roll_activation").as_double();
  if (free_shaft_roll_ && !(free_roll_range_ > 0.0 && free_roll_activation_ > 0.0)) {
    RCLCPP_FATAL(node->get_logger(), "free_roll_range and free_roll_activation must be > 0.");
    return CallbackReturn::ERROR;
  }
  if (free_shaft_roll_) {
    RCLCPP_INFO(node->get_logger(),
                "Shaft roll is FREE (5-row task, 2-D nullspace): the arm may turn up to %.0f deg "
                "about the shaft from its activation roll; ~/roll_command twist is ignored.",
                free_roll_range_ * 180.0 / M_PI);
  }
  max_joint_acceleration_ = node->get_parameter("max_joint_acceleration").as_double();
  max_joint_jerk_ = node->get_parameter("max_joint_jerk").as_double();
  velocity_envelope_scale_ = node->get_parameter("velocity_envelope_scale").as_double();

  const auto axis = node->get_parameter("elbow_up_axis").as_double_array();
  if (axis.size() != 3) {
    RCLCPP_FATAL(node->get_logger(), "elbow_up_axis must have 3 elements, got %zu.", axis.size());
    return CallbackReturn::ERROR;
  }
  elbow_up_axis_ = Eigen::Vector3d(axis[0], axis[1], axis[2]);
  if (elbow_up_axis_.norm() < 1e-6) {
    RCLCPP_FATAL(node->get_logger(), "elbow_up_axis is degenerate.");
    return CallbackReturn::ERROR;
  }
  elbow_up_axis_.normalize();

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

  const std::string reference_point = node->get_parameter("twist_reference_point").as_string();
  if (reference_point == "tip") {
    reference_point_is_trocar_ = false;
  } else if (reference_point == "trocar") {
    reference_point_is_trocar_ = true;
  } else {
    RCLCPP_FATAL(node->get_logger(), "twist_reference_point must be 'tip' or 'trocar', got '%s'.",
                 reference_point.c_str());
    return CallbackReturn::ERROR;
  }

  if (min_depth_ <= 0.0 || max_depth_ <= min_depth_) {
    RCLCPP_FATAL(node->get_logger(), "Require 0 < min_depth < max_depth.");
    return CallbackReturn::ERROR;
  }
  if (command_timeout_ <= 0.0 || max_linear_velocity_ <= 0.0 || max_angular_velocity_ <= 0.0 ||
      max_linear_acceleration_ <= 0.0 || max_angular_acceleration_ <= 0.0 ||
      max_total_angular_velocity_ <= 0.0) {
    RCLCPP_FATAL(node->get_logger(), "Timeout and all velocity/acceleration limits must be > 0.");
    return CallbackReturn::ERROR;
  }
  if (task_damping_ <= 0.0) {
    RCLCPP_FATAL(node->get_logger(),
                 "task_damping must be > 0; it is the only thing keeping the pseudo-inverse "
                 "finite at a singularity.");
    return CallbackReturn::ERROR;
  }
  if (posture_update_divisor_ < 1) {
    RCLCPP_FATAL(node->get_logger(), "posture_update_divisor must be >= 1.");
    return CallbackReturn::ERROR;
  }
  if (velocity_envelope_scale_ <= 0.0 || velocity_envelope_scale_ > 1.0) {
    RCLCPP_FATAL(node->get_logger(), "velocity_envelope_scale must be in (0, 1].");
    return CallbackReturn::ERROR;
  }
  // FR3's own ceilings, from libfranka's rate_limiting.h. Checked rather than
  // trusted, because nothing downstream will catch an over-large value: the
  // firmware simply aborts the motion.
  if (max_joint_acceleration_ <= 0.0 || max_joint_acceleration_ >= 10.0) {
    RCLCPP_FATAL(node->get_logger(),
                 "max_joint_acceleration (%.2f) must be in (0, 10) -- FR3's own limit is "
                 "10 rad/s^2 and the firmware aborts above it.",
                 max_joint_acceleration_);
    return CallbackReturn::ERROR;
  }
  if (max_joint_jerk_ <= 0.0 || max_joint_jerk_ >= 5000.0) {
    RCLCPP_FATAL(node->get_logger(),
                 "max_joint_jerk (%.1f) must be in (0, 5000) -- FR3's own limit is "
                 "5000 rad/s^3 and the firmware aborts above it.",
                 max_joint_jerk_);
    return CallbackReturn::ERROR;
  }
  speed_guard_config_.limit = node->get_parameter("max_measured_tip_speed").as_double();
  speed_guard_config_.filter_time = node->get_parameter("tip_speed_filter_time").as_double();
  speed_guard_config_.hold_time = node->get_parameter("tip_speed_hold_time").as_double();
  speed_guard_config_.max_acceleration = max_joint_acceleration_;
  speed_guard_config_.max_jerk = max_joint_jerk_;
  if (!TipSpeedGuard::valid(speed_guard_config_, std::max(max_linear_velocity_, homing_speed_))) {
    RCLCPP_FATAL(node->get_logger(),
                 "max_measured_tip_speed (%.3f) must be above max_linear_velocity (%.3f) and "
                 "homing_speed (%.3f) and at most %.2f m/s, tip_speed_filter_time (%.3f) in "
                 "[0, 0.02] s, tip_speed_hold_time (%.3f) in [0, 0.05] s. The guard cannot be "
                 "switched off.",
                 speed_guard_config_.limit, max_linear_velocity_, homing_speed_,
                 TipSpeedGuard::k_limit_ceiling, speed_guard_config_.filter_time,
                 speed_guard_config_.hold_time);
    return CallbackReturn::ERROR;
  }
  speed_guard_.configure(speed_guard_config_);
  constexpr double kFrankaMaxRotationalVelocity = 2.5;
  if (max_total_angular_velocity_ >= kFrankaMaxRotationalVelocity) {
    RCLCPP_FATAL(node->get_logger(),
                 "max_total_angular_velocity (%.2f rad/s) is at or above franka's "
                 "kMaxRotationalVelocity (%.2f rad/s).",
                 max_total_angular_velocity_, kFrankaMaxRotationalVelocity);
    return CallbackReturn::ERROR;
  }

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
        const double sent = rclcpp::Time(msg->header.stamp).seconds();
        target.stamp_sec = sent > 0.0 ? sent : get_node()->now().seconds();
        pose_buffer_.writeFromNonRT(target);
      });

  roll_subscription_ = node->create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "~/roll_command", rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
        RollCommand roll;
        roll.twist = msg->vector.x;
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
        if (get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
          response->success = false;
          response->message = "controller is not active";
          return;
        }
        if (speed_stop_.load()) {
          response->success = false;
          response->message = "latched by the tip speed guard; re-park and restart the controller";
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
          node->create_publisher<geometry_msgs::msg::PoseStamped>("~/trocar_pose",
                                                                  rclcpp::QoS(1).transient_local()));
  posture_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
          node->create_publisher<std_msgs::msg::Float64MultiArray>("~/posture",
                                                                   rclcpp::SensorDataQoS()));

  tf_publisher_->msg_.transforms.resize(2);
  tf_publisher_->msg_.transforms[0].header.frame_id = base_frame_;
  tf_publisher_->msg_.transforms[0].child_frame_id = trocar_frame_;
  tf_publisher_->msg_.transforms[1].header.frame_id = base_frame_;
  tf_publisher_->msg_.transforms[1].child_frame_id = tip_frame_;
  trocar_publisher_->msg_.header.frame_id = base_frame_;
  posture_publisher_->msg_.data.resize(16);  // see publishFrames for the layout

  RCLCPP_INFO(node->get_logger(),
              "Configured (joint velocity mode). Posture optimisation %s: manipulability %.2f, "
              "elbow-up %.2f, limit barrier %.2f active under %.2f rad. It runs %s.",
              posture_optimization_ ? "on" : "off", manipulability_gain_, elbow_up_gain_,
              joint_limit_gain_, posture_limit_activation_,
              posture_when_idle_ ? "all the time (posture_when_idle)"
                                 : posture_requires_clutch_
                                       ? "while the clutch is held, and during return-to-home"
                                       : "while a command stream is live, and during return-to-home");
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaparoJointVelocityController::on_activate(
    const rclcpp_lifecycle::State& /*previous*/) {
  if (!resolvePoseStateIndices() || !resolveFrankaModel()) {
    return CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < k_joints; ++i) {
    const std::string name =
        arm_prefix_ + robot_type_ + "_joint" + std::to_string(i + 1) + "/velocity";
    const auto match = std::find_if(
        command_interfaces_.begin(), command_interfaces_.end(),
        [&name](const auto& interface) { return interface.get_name() == name; });
    if (match == command_interfaces_.end()) {
      RCLCPP_FATAL(get_node()->get_logger(), "Command interface '%s' was not claimed.",
                   name.c_str());
      return CallbackReturn::ERROR;
    }
    velocity_command_index_[i] =
        static_cast<std::size_t>(std::distance(command_interfaces_.begin(), match));
  }

  const Eigen::Isometry3d base_T_tip = readTipPose();
  if (!isSaneTransform(base_T_tip)) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "O_T_EE read from the hardware is not a valid pose. Is the robot connected?");
    return CallbackReturn::ERROR;
  }

  base_T_trocar_ = base_T_tip * Eigen::Translation3d(0.0, 0.0, trocar_depth_);
  home_tip_position_ = base_T_tip.translation();
  home_tool_x_ = base_T_tip.linear().col(0);
  home_q_ = jointPositions();
  home_q_valid_ = true;

  homing_ = false;
  homing_elapsed_ = 0.0;
  homing_request_.store(false);
  homing_active_.store(false);
  speed_guard_.reset();
  speed_stop_.store(false);
  governor_scale_ = 1.0;

  applied_twist_.setZero();
  last_command_angular_.setZero();
  command_buffer_.writeFromNonRT(TwistCommand{});
  pose_buffer_.writeFromNonRT(PoseCommand{});
  roll_buffer_.writeFromNonRT(RollCommand{});
  roll_anchored_ = false;
  target_history_valid_ = false;
  target_velocity_.setZero();
  roll_rate_ff_ = 0.0;
  roll_rate_applied_ = 0.0;
  command_is_fresh_ = false;
  operator_engaged_ = false;
  free_roll_now_ = false;
  publish_accumulator_ = 0.0;

  // The rate limiter integrates from these, so a stale value would step the very
  // first command. franka_hardware has just zeroed its own command buffer for
  // this mode, so zero is also what the robot currently believes.
  dq_command_.setZero();
  ddq_command_.setZero();
  dq_nullspace_.setZero();
  nullspace_gradient_.setZero();
  posture_countdown_ = 0;
  for (std::size_t i = 0; i < k_joints; ++i) {
    command_interfaces_[velocity_command_index_[i]].set_value(0.0);
  }

  const Matrix67d jacobian = tipJacobian(home_q_);
  const Eigen::JacobiSVD<Matrix67d> svd(jacobian);
  Eigen::Index tightest = 0;
  const double min_margin = (home_q_ - Eigen::Map<const Vector7d>(k_joint_lower.data()))
                                .cwiseMin(Eigen::Map<const Vector7d>(k_joint_upper.data()) - home_q_)
                                .minCoeff(&tightest);
  RCLCPP_INFO(get_node()->get_logger(),
              "Trocar frame captured in '%s'.\n"
              "  tip    xyz = [% .4f, % .4f, % .4f]\n"
              "  trocar xyz = [% .4f, % .4f, % .4f]  (tip + %.3f m along tip +z)\n"
              "  posture    : sigma_min %.4f, elbow_up %+.3f, min joint margin %.3f rad "
              "(joint %ld)",
              base_frame_.c_str(), home_tip_position_.x(), home_tip_position_.y(),
              home_tip_position_.z(), base_T_trocar_.translation().x(),
              base_T_trocar_.translation().y(), base_T_trocar_.translation().z(), trocar_depth_,
              svd.singularValues()(5), elbowUp(home_q_), min_margin,
              static_cast<long>(tightest) + 1);

  // The posture optimiser slides along the self-motion manifold; it cannot JUMP
  // to a different IK branch, because that manifold is one-dimensional and
  // connected. So an arm parked in a cramped branch stays in it -- the nullspace
  // simply has no authority to carry the elbow across. That is not a tuning
  // problem and no parameter fixes it: the arm has to be re-parked.
  //
  // This bit the right arm of the bimanual rig. Both FR3 bases share the same
  // yaw, so the two arms are PARALLEL rather than mirrored, while their trocars
  // sit at mirrored base-frame y. Parking the right arm like the left puts it in
  // the wrong branch: joint 6 lands near its lower stop (and joint 6 is the one
  // joint whose range never crosses zero, 0.4398 .. 4.6216, so it cannot simply
  // pass through), joint 7 pins, and the elbow leans toward the other arm.
  if (min_margin < posture_limit_activation_) {
    RCLCPP_WARN(get_node()->get_logger(),
                "Activated in a CRAMPED posture: joint %ld has only %.3f rad of room, inside the "
                "%.2f rad barrier. The posture term can improve a posture but cannot change IK "
                "branch, so this will not open up on its own. Park the arm better and re-activate. "
                "On the bimanual rig the right arm's good branch is the LEFT arm's posture with "
                "joint 1 and joint 7 NEGATED (joints 2-6 identical).",
                static_cast<long>(tightest) + 1, min_margin, posture_limit_activation_);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn LaparoJointVelocityController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous*/) {
  applied_twist_.setZero();
  dq_command_.setZero();
  ddq_command_.setZero();
  // Guarded because on_deactivate also runs after a FAILED on_activate, and the
  // indices are only valid once that got far enough to resolve them.
  if (command_interfaces_.size() >= k_joints) {
    for (std::size_t i = 0; i < k_joints; ++i) {
      command_interfaces_[velocity_command_index_[i]].set_value(0.0);
    }
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type LaparoJointVelocityController::update(
    const rclcpp::Time& time, const rclcpp::Duration& period) {
  const double dt = period.seconds();
  if (dt <= 0.0) {
    return controller_interface::return_type::OK;
  }

  const Eigen::Isometry3d base_T_tip = readTipPose();
  const Vector7d q = jointPositions();
  // Computed ONCE and shared with the governor. Same q, same J -- so the
  // governor sees exactly what it saw in the Cartesian controller, without
  // paying for a second model call.
  const Matrix67d jacobian = tipJacobian(q);

  // Before anything that could command motion, and in every mode: pose, twist
  // and return-to-home all go through the same solve.
  if (speed_guard_.update(measuredTipSpeed(jacobian), dt)) {
    beginSpeedStop(q);
  }
  if (speed_guard_.tripped()) {
    writeSpeedStop(q, jacobian);
    publish_accumulator_ += dt;
    if (publish_rate_ > 0.0 && publish_accumulator_ >= 1.0 / publish_rate_) {
      publish_accumulator_ = 0.0;
      publishFrames(time, base_T_tip);
    }
    return controller_interface::return_type::OK;
  }

  // Roll about the shaft left to the posture term? Pose mode only (a twist
  // command carries its own roll) and never during the return, which restores
  // the roll it was activated with through the ordinary 6-row task.
  shaft_now_ = (-base_T_tip.linear().col(2)).normalized();
  const bool roll_free = free_shaft_roll_ && pose_input_mode_ && !homing_;
  if (roll_free != free_roll_now_) {
    free_roll_now_ = roll_free;
    posture_countdown_ = 0;  // the cost changed: take a fresh gradient
  }

  Eigen::Vector3d linear = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular = Eigen::Vector3d::Zero();

  if (homing_request_.exchange(false) && !homing_) {
    homing_ = true;
    homing_elapsed_ = 0.0;
    RCLCPP_INFO(get_node()->get_logger(),
                "Returning to the activation pose: tip [% .4f, % .4f, % .4f], %.1f mm away. "
                "Input is ignored until this finishes.",
                home_tip_position_.x(), home_tip_position_.y(), home_tip_position_.z(),
                (home_tip_position_ - base_T_tip.translation()).norm() * 1e3);
  }

  if (homing_) {
    // The return runs its own posture target; nobody is driving while it does.
    operator_engaged_ = false;
    homing_elapsed_ += dt;
    bool arrived = false;
    const Eigen::Matrix<double, 6, 1> twist = homingTwist(base_T_tip, arrived);
    linear = twist.head<3>();
    angular = twist.tail<3>();
    const bool timed_out = homing_elapsed_ > homing_timeout_;
    if (arrived || timed_out) {
      const double remaining = (home_tip_position_ - base_T_tip.translation()).norm();
      if (timed_out && !arrived) {
        // Both errors, because with homing_restore_posture on the POSTURE is the
        // one that can fail to close while the tip is already home -- and a
        // warning that only mentions millimetres would send the reader hunting
        // for a tracking problem that is not there.
        RCLCPP_WARN(get_node()->get_logger(),
                    "Return-to-home gave up after %.1f s. Tip %.1f mm out, worst joint %.0f mrad "
                    "from the activation posture (tolerances %.1f mm / %.0f mrad). Stopping here.",
                    homing_elapsed_, remaining * 1e3,
                    home_q_valid_ ? (q - home_q_).cwiseAbs().maxCoeff() * 1e3 : 0.0,
                    homing_position_tolerance_ * 1e3, homing_posture_tolerance_ * 1e3);
      } else {
        RCLCPP_INFO(get_node()->get_logger(),
                    "Back at the activation pose after %.1f s (%.2f mm out).", homing_elapsed_,
                    remaining * 1e3);
      }
      // Unlike the Cartesian controller, the posture is a TARGET here, not a
      // report -- so this line says how well it was met rather than how far it
      // happened to drift.
      if (home_q_valid_) {
        Eigen::Index worst_joint = 0;
        const double worst = (q - home_q_).cwiseAbs().maxCoeff(&worst_joint);
        RCLCPP_INFO(get_node()->get_logger(),
                    "Posture: worst joint difference %.1f mrad on joint %ld (%s).", worst * 1e3,
                    static_cast<long>(worst_joint) + 1,
                    homing_restore_posture_ ? "steered" : "not steered, homing_restore_posture off");
      }
      homing_ = false;
      linear.setZero();
      angular.setZero();
    }
    homing_active_.store(homing_);
  } else if (pose_input_mode_) {
    const PoseCommand target = *pose_buffer_.readFromRT();
    const double age = time.seconds() - target.stamp_sec;
    const bool fresh = target.stamp_sec > 0.0 && age >= 0.0 && age <= command_timeout_;
    if (fresh != command_is_fresh_) {
      RCLCPP_INFO(get_node()->get_logger(), fresh ? "Target pose stream active."
                                                  : "Target pose stream stale - holding still.");
      command_is_fresh_ = fresh;
    }
    // Is anybody HOLDING the tool? The clutch flag rides on ~/roll_command, the
    // same one rollCorrection() anchors the roll on. It is stamped on arrival by
    // this node, so it can be a fraction of a tick ahead of `time` -- hence abs.
    // A roll stream that has stopped counts as nobody: the posture term then
    // stays off, which leaves the arm where it is.
    bool engaged = fresh;
    if (fresh && posture_requires_clutch_) {
      const RollCommand roll = *roll_buffer_.readFromRT();
      engaged = roll.clutch && roll.stamp_sec > 0.0 &&
                std::abs(time.seconds() - roll.stamp_sec) <= command_timeout_;
    }
    operator_engaged_ = engaged;
    if (fresh) {
      const Eigen::Matrix<double, 6, 1> twist = rcmServo(base_T_tip, target);
      linear = twist.head<3>();
      angular = twist.tail<3>();
    } else {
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
    // Twist mode has no clutch: a live stream is the operator.
    operator_engaged_ = fresh;
    const Eigen::Matrix<double, 6, 1> requested =
        fresh ? command.twist : Eigen::Matrix<double, 6, 1>::Zero();
    const Eigen::Matrix3d base_R_trocar = base_T_trocar_.linear();
    linear = base_R_trocar * requested.head<3>();
    angular = base_R_trocar * requested.tail<3>();
    if (reference_point_is_trocar_) {
      linear += angular.cross(base_T_tip.translation() - base_T_trocar_.translation());
    }
  }

  {
    Eigen::Matrix<double, 6, 1> commanded;
    commanded << linear, angular;
    governor_scale_ = jointLimitScale(commanded, jacobian);
    if (governor_scale_ < 1.0) {
      linear *= governor_scale_;
      angular *= governor_scale_;
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                           "Joint-limit governor active: command scaled to %.2f.", governor_scale_);
    }
  }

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

  {
    const Eigen::Vector3d shaft_dir = (-base_T_tip.linear().col(2)).normalized();
    const bool roll_active = (pose_input_mode_ || homing_) && !free_roll_now_;
    if (free_roll_now_) {
      roll_rate_applied_ = 0.0;  // nothing is commanded about the shaft
    }
    double roll = roll_active ? roll_rate_applied_ : 0.0;
    const double pivot_norm = applied_angular.norm();
    if (pivot_norm > max_total_angular_velocity_) {
      applied_angular *= max_total_angular_velocity_ / pivot_norm;
      roll = 0.0;
    } else {
      const double budget = std::sqrt(std::max(
          0.0, max_total_angular_velocity_ * max_total_angular_velocity_ - pivot_norm * pivot_norm));
      roll = std::clamp(roll, -budget, budget);
    }
    if (roll_active) {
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

  // ---- the only structural difference: resolve to joints, not to franka ----
  Eigen::Matrix<double, 6, 1> task_twist;
  task_twist << applied_linear, applied_angular;
  if (!writeJointVelocities(task_twist, q, jacobian, dt)) {
    return controller_interface::return_type::ERROR;
  }

  publish_accumulator_ += dt;
  if (publish_rate_ > 0.0 && publish_accumulator_ >= 1.0 / publish_rate_) {
    publish_accumulator_ = 0.0;
    publishFrames(time, base_T_tip);
  }
  return controller_interface::return_type::OK;
}

// ===========================================================================
// Plumbing
// ===========================================================================

bool LaparoJointVelocityController::resolveFrankaModel() {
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
                 "Could not claim '%s' / '%s'. This controller cannot run without them -- it "
                 "solves the IK itself, so it needs the model. Mock hardware does not export "
                 "them, so use_fake_hardware is not supported here.",
                 model_name.c_str(), state_name.c_str());
    return false;
  }
  return true;
}

bool LaparoJointVelocityController::resolvePoseStateIndices() {
  for (std::size_t i = 0; i < k_pose_elements; ++i) {
    const std::string name = arm_prefix_ + std::to_string(i) + "/cartesian_pose_state";
    const auto match = std::find_if(
        state_interfaces_.begin(), state_interfaces_.end(),
        [&name](const auto& interface) { return interface.get_name() == name; });
    if (match == state_interfaces_.end()) {
      RCLCPP_FATAL(get_node()->get_logger(), "State interface '%s' was not claimed.", name.c_str());
      return false;
    }
    pose_state_index_[i] =
        static_cast<std::size_t>(std::distance(state_interfaces_.begin(), match));
  }
  return true;
}

Eigen::Isometry3d LaparoJointVelocityController::readTipPose() const {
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

bool LaparoJointVelocityController::isSaneTransform(const Eigen::Isometry3d& transform) {
  if (!transform.matrix().allFinite()) {
    return false;
  }
  const Eigen::Matrix3d rotation = transform.linear();
  const bool orthonormal =
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() < 1e-3;
  return orthonormal && transform.translation().norm() > 0.05;
}

void LaparoJointVelocityController::publishFrames(const rclcpp::Time& time,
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

  if (publish_tf_ && tf_publisher_ && tf_publisher_->trylock()) {
    fill(tf_publisher_->msg_.transforms[0], base_T_trocar_);
    fill(tf_publisher_->msg_.transforms[1], base_T_tip);
    tf_publisher_->unlockAndPublish();
  }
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
  if (posture_publisher_ && posture_publisher_->trylock()) {
    // Layout (16 doubles; readers may rely on the first 14 staying put):
    //   [0]     manipulability, sqrt(det(J J^T))
    //   [1]     sigma_min of J -- how close the arm is to a singularity
    //   [2]     elbow_up, -1 (elbow under the arm) .. +1 (straight up)
    //   [3]     smallest joint margin [rad]
    //   [4]     joint-limit governor scale, 1.0 = unrestricted
    //   [5]     |dq_null|, how hard the posture term is currently pushing [rad/s]
    //   [6]     worst joint's share of its velocity envelope, 1.0 = at the limit
    //   [7..13] the seven commanded joint velocities [rad/s]
    //   [14]    measured tip speed, filtered [m/s]
    //   [15]    1.0 = latched by the tip speed guard, 0.0 = armed. Its presence is
    //           how the upper controller knows that this build has the guard.
    // Worked out here rather than in the 1 kHz path: three model calls for a
    // number nobody reads more often than this.
    diag_elbow_up_ = elbowUp(jointPositions());
    auto& data = posture_publisher_->msg_.data;
    data[0] = diag_manipulability_;
    data[1] = diag_sigma_min_;
    data[2] = diag_elbow_up_;
    data[3] = diag_min_margin_;
    data[4] = governor_scale_;
    data[5] = dq_nullspace_.norm();
    data[6] = diag_envelope_use_;
    for (std::size_t i = 0; i < k_joints; ++i) {
      data[7 + i] = dq_command_(static_cast<int>(i));
    }
    data[14] = speed_guard_.speed();
    data[15] = speed_guard_.tripped() ? 1.0 : 0.0;
    posture_publisher_->unlockAndPublish();
  }
}

bool LaparoJointVelocityController::applyTcpFrame() {
  auto client =
      get_node()->create_client<franka_msgs::srv::SetTCPFrame>("service_server/set_tcp_frame");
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

bool LaparoJointVelocityController::applyDefaultCollisionBehavior() {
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
PLUGINLIB_EXPORT_CLASS(laparo_twist_controller::LaparoJointVelocityController,
                       controller_interface::ControllerInterface)
