// Joint-velocity version of the trocar-referenced laparoscopic controller.
//
// WHY THIS EXISTS
// ---------------
// LaparoTwistController writes a Cartesian velocity and lets the robot firmware
// solve the IK. That works, and it is smooth, but it gives away the redundant
// degree of freedom: in Cartesian velocity mode franka pins the elbow at
// whatever it was when control started (LAPARO_CONTROL_HANDOFF.md 6b), so the
// posture is dragged wherever the task happens to take it. Joints wander toward
// their stops and toward singularities, and when they get there the arm either
// fades out under the joint-limit governor or the firmware aborts the motion.
// Commanding the elbow back was tried and does not work: `CartesianVelocity` +
// elbow aborts on this hardware, which is why that code was removed.
//
// This controller writes the SEVEN JOINT VELOCITIES instead, so the IK is ours.
// The redundancy becomes a handle rather than a liability:
//
//     q̇ = J⁺ξ  +  n (n · (−k ∇C(q)))
//         ^^^^     ^^^^^^^^^^^^^^^^^^
//         the same task twist        posture, in the nullspace of the task
//         the Cartesian controller
//         would have sent
//
// C(q) rewards manipulability, keeps the elbow pointing up rather than sideways
// or under the arm, and carries a joint-limit barrier that stays ASLEEP until a
// joint is actually close to a stop. That last property is not a detail: an
// always-on centering term pulls against manipulability and makes the posture
// worse, which is exactly what happened the first time (HANDOFF 6b).
//
// `n` is the unit nullspace vector of J from an SVD, and the posture velocity is
// the projection (n·x)n, which is invariant to the sign SVD happens to hand back
// -- the sign-flip hazard the earlier attempt had to guard against separately.
//
// WHAT IS DELIBERATELY IDENTICAL
// ------------------------------
// Everything upstream of the IK. The RCM servo, the gains, the braking
// constraint, the smoothing filter, the acceleration caps, the separate roll
// budget, the final combined-angular gate and the joint-limit governor are
// transcribed from LaparoTwistController unchanged, and the shipped parameter
// values are the same. Every one of those layers is a scar from a real reflex on
// real hardware (HANDOFF 6), so the twist arriving at the IK here is bit-for-bit
// the twist the Cartesian controller would have sent to the robot.
//
// The one thing that genuinely differs is the plant: franka's Cartesian motion
// generator is no longer between us and the joints, so its tracking lag is gone.
// `brake_lag_margin` was tuned to cover that lag and is left at its Cartesian
// value, which now makes braking slightly conservative rather than slightly
// late. See the README section on tuning before touching it.
//
// WHAT IS NEW AND THEREFORE DANGEROUS
// -----------------------------------
// The firmware no longer bounds anything for us. In Cartesian velocity mode it
// solved the IK and respected the joint limits itself; here a bad q̇ goes
// straight out. So this controller re-implements FR3's own position-dependent
// joint velocity envelope and libfranka's `limitRate` (both are OFF in
// franka_hardware -- robot.hpp `velocity_command_rate_limit_active_{false}`),
// and they are the last thing standing in front of the firmware.

#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>

#include <Eigen/Dense>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <franka/model.h>
#include <franka/robot_state.h>
#include <franka_hardware/model.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

// TwistCommand / PoseCommand / RollCommand are shared with the Cartesian
// controller on purpose: the teleop publishes one set of messages and both
// controllers must read them the same way.
#include <laparo_twist_controller/laparo_twist_controller.hpp>
#include <laparo_twist_controller/tip_speed_guard.hpp>

namespace laparo_twist_controller {

class LaparoJointVelocityController : public controller_interface::ControllerInterface {
 public:
  [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;

  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  static constexpr std::size_t k_joints{7};
  static constexpr std::size_t k_pose_elements{16};

  using Vector7d = Eigen::Matrix<double, 7, 1>;
  using Matrix67d = Eigen::Matrix<double, 6, 7>;
  using Matrix57d = Eigen::Matrix<double, 5, 7>;

  // ---- setup ------------------------------------------------------------
  bool applyTcpFrame();
  bool applyDefaultCollisionBehavior();
  bool resolvePoseStateIndices();
  bool resolveFrankaModel();

  // ---- task layer: transcribed from LaparoTwistController ---------------
  [[nodiscard]] Eigen::Isometry3d readTipPose() const;
  static bool isSaneTransform(const Eigen::Isometry3d& transform);
  Eigen::Matrix<double, 6, 1> rcmServo(const Eigen::Isometry3d& base_T_tip,
                                       const PoseCommand& target);
  Eigen::Matrix<double, 6, 1> homingTwist(const Eigen::Isometry3d& base_T_tip, bool& arrived);
  double rollCorrection(const Eigen::Isometry3d& base_T_tip, const Eigen::Vector3d& shaft);
  /// How much of the commanded twist may run without driving a joint into a
  /// stop. Uses the cached Jacobian rather than recomputing it; same q, same J,
  /// so this is the Cartesian controller's governor unchanged.
  double jointLimitScale(const Eigen::Matrix<double, 6, 1>& twist, const Matrix67d& jacobian) const;

  // ---- IK layer: new ----------------------------------------------------
  /// Read q from the robot state into an Eigen vector.
  [[nodiscard]] Vector7d jointPositions() const;
  /// zeroJacobian at the tool tip, in the base frame. Linear rows are the
  /// velocity of the TIP ORIGIN, which is the convention the task twist uses.
  [[nodiscard]] Matrix67d tipJacobian(const Vector7d& q) const;
  /// The posture cost whose descent direction the nullspace motion follows.
  [[nodiscard]] double postureCost(const Vector7d& q) const;
  /// The task with the shaft roll taken out: tip velocity (3) and the two
  /// components of the angular velocity that are perpendicular to the shaft.
  [[nodiscard]] static Matrix57d rollFreeJacobian(const Matrix67d& jacobian,
                                                  const Eigen::Vector3d& shaft, Eigen::Vector3d& e1,
                                                  Eigen::Vector3d& e2);
  /// How far the tool has turned about its shaft since activation [rad].
  [[nodiscard]] double shaftRoll(const Eigen::Matrix3d& base_R_tip) const;
  /// Central differences of postureCost. Expensive (14 model evaluations), so
  /// update() only calls it every `posture_update_divisor_` ticks.
  [[nodiscard]] Vector7d postureGradient(const Vector7d& q) const;
  /// Signed measure of how far the elbow sticks out of the shoulder->wrist line
  /// along `elbow_up_axis_`, normalised to [-1, 1]. +1 is straight up.
  [[nodiscard]] double elbowUp(const Vector7d& q) const;
  /// FR3's own position-dependent velocity envelope, reproduced from
  /// franka/joint_velocity_limits.cpp. Both bounds cross zero PAST a stop, which
  /// is what turns the clamp into a gentle push back out.
  void velocityEnvelope(const Vector7d& q, Vector7d& lower, Vector7d& upper) const;
  /// libfranka's limitRate for joint velocities, reproduced because
  /// franka_hardware leaves the real one switched off.
  [[nodiscard]] Vector7d limitRate(const Vector7d& commanded, const Vector7d& lower,
                                   const Vector7d& upper) const;
  /// Turn the task twist into the seven joint velocities and write them.
  bool writeJointVelocities(const Eigen::Matrix<double, 6, 1>& twist, const Vector7d& q,
                            const Matrix67d& jacobian, double dt);

  /// Speed of the tool tip from the MEASURED joint velocities [m/s]. This is the
  /// FR3's tip frame: the EndoWrist's own joints are not visible from here.
  [[nodiscard]] double measuredTipSpeed(const Matrix67d& jacobian) const;
  /// Drop everything that could move the arm (task, posture, return-to-home) and
  /// start the coordinated stop. Called once, on the tick the guard trips.
  void beginSpeedStop(const Vector7d& q);
  /// The only thing that writes commands while the guard is latched.
  void writeSpeedStop(const Vector7d& q, const Matrix67d& jacobian);

  void publishFrames(const rclcpp::Time& time, const Eigen::Isometry3d& base_T_tip);

  // ---- parameters: task layer (same names and defaults as the Cartesian one)
  std::string arm_prefix_;
  std::string base_frame_;
  std::string trocar_frame_;
  std::string tip_frame_;
  std::string robot_type_;
  double trocar_depth_{0.10};
  double ne_t_ee_z_{-0.317};
  bool set_tcp_frame_{true};
  bool set_default_collision_behavior_{true};
  double command_timeout_{0.3};
  double max_linear_velocity_{0.05};
  double max_angular_velocity_{2.0};
  double max_linear_acceleration_{0.25};
  double max_angular_acceleration_{1.0};
  double command_smoothing_time_{0.1};
  bool reference_point_is_trocar_{true};
  bool pose_input_mode_{false};
  double position_gain_{6.0};
  double rcm_gain_{8.0};
  double roll_gain_{6.0};
  double max_roll_velocity_{1.8};
  double max_roll_acceleration_{3.5};
  double feedforward_gain_{0.0};
  double feedforward_filter_{0.02};
  double brake_lag_margin_{0.10};
  double max_total_angular_acceleration_{1.5};
  double max_total_angular_velocity_{2.0};
  double min_depth_{0.01};
  double max_depth_{0.30};
  bool publish_tf_{true};
  double publish_rate_{100.0};
  bool joint_limit_governor_{true};
  double governor_activation_{0.35};

  // ---- parameters: IK and posture (new) ---------------------------------
  /// Tikhonov damping on J J^T for the task solve. Small: the posture term is
  /// what is supposed to keep us away from singularities, not the damping.
  double task_damping_{1e-4};
  bool posture_optimization_{true};
  /// Step gain on the projected descent direction, in (rad/s) per unit gradient.
  double nullspace_gain_{5.0};
  double manipulability_gain_{1.0};
  double joint_limit_gain_{5.0};
  double elbow_up_gain_{1.0};
  /// The barrier sleeps while every joint has more than this much room. Keeping
  /// it dormant is what stops it fighting the manipulability term.
  double posture_limit_activation_{0.35};
  double max_nullspace_velocity_{0.3};
  double nullspace_smoothing_time_{0.2};
  int posture_update_divisor_{10};
  double gradient_step_{1e-4};
  Eigen::Vector3d elbow_up_axis_{Eigen::Vector3d::UnitZ()};
  /// false: the posture term only runs while somebody is driving the tool (see
  /// `operator_engaged_`) or while homing. An arm that re-postures itself with
  /// nobody driving it is a surprise, and surprises near a patient are not free.
  bool posture_when_idle_{false};
  /// true: in pose mode a live stream is not enough, the clutch flag carried by
  /// ~/roll_command has to be high as well. The teleop keeps publishing while the
  /// clutch is released (it holds station), so stream freshness alone leaves the
  /// posture term running with nobody holding the pen. That was deliberate once
  /// (README 14, recovery during clutch-out) and it is also the arm moving by
  /// itself: on 2026-11-19 the right arm's joints went more than 1 rad in 6 s
  /// with the pen on the desk (HISTORY 23). Recovery is still there for the
  /// asking -- hold the clutch and keep the hand still. false restores the old
  /// behaviour.
  bool posture_requires_clutch_{true};
  /// true: the roll of the FR3 about the tool shaft is NOT part of the task (pose
  /// mode, outside return-to-home). Added 2026-11-29 for the EndoWrist: that
  /// instrument has its own roll axis, and the wrist controller upstream solves
  /// its angles from the measured tip frame every tick, so whatever the arm does
  /// about the shaft is taken out again at the wrist. With a rigid co-axial tool
  /// the roll is the tool's roll and has to be held; here holding it only spends
  /// a degree of freedom. The task goes from 6 rows to 5 and the nullspace from
  /// one dimension (the elbow swivel) to two (swivel + shaft roll), and the
  /// posture cost uses both. ~/roll_command's twist is ignored while this is on.
  bool free_shaft_roll_{false};
  /// The wrist can only take out so much (cable wrap, +-180 deg of roll travel):
  /// a barrier in the posture cost keeps the arm within this of the roll it was
  /// activated with [rad]. It wakes `free_roll_activation_` before the bound.
  double free_roll_range_{1.0};
  double free_roll_activation_{0.35};
  /// During return-to-home, aim the nullspace at the activation posture instead
  /// of at the posture cost. The Cartesian controller cannot do this at all --
  /// it restores the tip pose but not the elbow (HANDOFF 12).
  bool homing_restore_posture_{true};
  /// Ceilings, not shaping. The task twist is already smooth by the time it gets
  /// here; these exist so a bad IK cannot hand the firmware something it will
  /// abort on. FR3 allows 10 rad/s^2 and 5000 rad/s^3.
  double max_joint_acceleration_{8.0};
  double max_joint_jerk_{4000.0};
  /// Extra margin under FR3's velocity envelope. We evaluate the envelope at the
  /// MEASURED q while the firmware evaluates it at its own q_d; they differ a
  /// little, and this covers the difference.
  double velocity_envelope_scale_{0.95};

  // ---- measured tip speed guard ------------------------------------------
  TipSpeedGuard::Config speed_guard_config_;
  TipSpeedGuard speed_guard_;
  /// The latch as the return_home service sees it (another thread).
  std::atomic<bool> speed_stop_{false};

  // ---- captured at activation -------------------------------------------
  Eigen::Isometry3d base_T_trocar_{Eigen::Isometry3d::Identity()};
  Eigen::Vector3d home_tip_position_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d home_tool_x_{Eigen::Vector3d::UnitX()};
  Vector7d home_q_{Vector7d::Zero()};
  bool home_q_valid_{false};

  // ---- return-to-home ----------------------------------------------------
  double homing_speed_{0.02};
  double homing_gain_{2.0};
  double homing_timeout_{30.0};
  double homing_position_tolerance_{0.002};
  double homing_roll_tolerance_{0.035};
  double homing_posture_tolerance_{0.05};
  std::atomic<bool> homing_request_{false};
  std::atomic<bool> homing_active_{false};
  bool homing_{false};
  double homing_elapsed_{0.0};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_home_service_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>> homing_publisher_;

  // ---- runtime state -----------------------------------------------------
  realtime_tools::RealtimeBuffer<TwistCommand> command_buffer_;
  realtime_tools::RealtimeBuffer<PoseCommand> pose_buffer_;
  realtime_tools::RealtimeBuffer<RollCommand> roll_buffer_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr roll_subscription_;

  Eigen::Vector3d roll_reference_{Eigen::Vector3d::Zero()};
  double roll_twist_prev_{0.0};
  bool roll_anchored_{false};
  Eigen::Vector3d target_prev_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d target_velocity_{Eigen::Vector3d::Zero()};
  bool target_history_valid_{false};
  double roll_rate_ff_{0.0};
  double roll_rate_applied_{0.0};
  Eigen::Vector3d last_command_angular_{Eigen::Vector3d::Zero()};
  Eigen::Matrix<double, 6, 1> applied_twist_{Eigen::Matrix<double, 6, 1>::Zero()};
  bool command_is_fresh_{false};
  /// Somebody is driving the tool this tick: the stream is live and, in pose
  /// mode with `posture_requires_clutch_`, the clutch is held. Gates the posture
  /// term; set in update(), read in writeJointVelocities().
  bool operator_engaged_{false};
  /// This tick the roll is free: `free_shaft_roll_`, pose mode, not homing. Set
  /// in update() together with the shaft direction the 5-row task is built on.
  bool free_roll_now_{false};
  Eigen::Vector3d shaft_now_{Eigen::Vector3d::UnitZ()};
  double governor_scale_{1.0};

  /// Rate-limiter state. These are the LAST COMMANDED values, not measurements:
  /// libfranka's limiter is defined on the command history, and feeding it
  /// measurements instead is what made the elbow attempt abort in 43 ms
  /// (HANDOFF 6b).
  Vector7d dq_command_{Vector7d::Zero()};
  Vector7d ddq_command_{Vector7d::Zero()};
  Vector7d nullspace_gradient_{Vector7d::Zero()};
  Vector7d dq_nullspace_{Vector7d::Zero()};
  int posture_countdown_{0};

  /// Held as a member and sized in on_activate rather than built per tick.
  /// JacobiSVD allocates its workspace (and its QR preconditioner's) on
  /// construction, and this loop runs at 1 kHz on a thread at priority 98 --
  /// a malloc in here is exactly the kind of latency that shows up later as an
  /// unexplained communication_constraints_violation.
  Eigen::JacobiSVD<Matrix67d> svd_{6, 7, Eigen::ComputeFullU | Eigen::ComputeFullV};
  Eigen::JacobiSVD<Matrix57d> svd5_{5, 7, Eigen::ComputeFullU | Eigen::ComputeFullV};

  std::array<std::size_t, k_pose_elements> pose_state_index_{};
  std::array<std::size_t, k_joints> velocity_command_index_{};
  franka_hardware::Model* franka_model_{nullptr};
  franka::RobotState* franka_state_{nullptr};

  std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>> tip_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>
      trocar_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>> tf_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>
      posture_publisher_;
  double publish_accumulator_{0.0};

  // Last-tick diagnostics, published on ~/posture. Layout is documented where
  // the publisher is filled in.
  double diag_manipulability_{0.0};
  double diag_sigma_min_{0.0};
  double diag_elbow_up_{0.0};
  double diag_min_margin_{0.0};
  double diag_envelope_use_{0.0};
};

}  // namespace laparo_twist_controller
