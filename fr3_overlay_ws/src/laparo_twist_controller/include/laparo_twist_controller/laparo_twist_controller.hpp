// Trocar-referenced twist controller for the motorised laparoscopic tool on an FR3.
//
// Frames
//   tip     : the URDF `tool_tip` frame (flange + 517 mm, rpy 180/0/135).
//             Its +z points BACK at the flange.
//   trocar  : captured once, at controller activation, as
//                 base_T_trocar = base_T_tip(t0) * Translation(0, 0, +trocar_depth)
//             Same orientation as the tip; because tip +z points back at the
//             flange, the trocar sits BETWEEN the tip and the flange. Once
//             captured it is frozen in the base frame and does not follow the arm.
//
// The controller subscribes to a geometry_msgs/Twist whose components are
// expressed in the trocar frame, and drives the tip so it realises that twist.
// No RCM constraint is applied.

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
#include <franka_semantic_components/franka_cartesian_velocity_interface.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace laparo_twist_controller {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/// One twist command, handed from the (non-RT) subscription thread to the (RT) update loop.
struct TwistCommand {
  Eigen::Matrix<double, 6, 1> twist{Eigen::Matrix<double, 6, 1>::Zero()};
  /// Node clock seconds at which the message arrived. 0 means "nothing received yet".
  double stamp_sec{0.0};
};

/// Target tip pose from the teleop, handed non-RT -> RT.
struct PoseCommand {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  double stamp_sec{0.0};
};

/// Accumulated pen twist from the teleop. `twist` is radians since the clutch
/// was pressed; `clutch` is 1 while held. The controller differentiates it, so
/// a dropped message costs nothing.
struct RollCommand {
  double twist{0.0};
  bool clutch{false};
  double stamp_sec{0.0};
};

/// Right-handed frame with -z along `shaft` (the instrument points along -z,
/// matching both the URDF tool_tip frame and the OpenHaptics stylus) and y =
/// world-up projected perpendicular to the shaft. This is the roll-zero
/// reference; it is the same construction the simulator's teleop uses.
Eigen::Matrix3d toolFrame(const Eigen::Vector3d& shaft);

class LaparoTwistController : public controller_interface::ControllerInterface {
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
  /// Push NE_T_EE = trans(0, 0, ne_t_ee_z) so the robot's EE frame becomes `tool_tip`.
  bool applyTcpFrame();
  /// Relax the factory collision thresholds the way the franka example controllers do.
  bool applyDefaultCollisionBehavior();
  /// Resolve the 16 cartesian_pose_state interfaces into state_interfaces_ indices.
  bool resolvePoseStateIndices();
  /// Current O_T_EE (== base_T_tip once applyTcpFrame() has run).
  [[nodiscard]] Eigen::Isometry3d readTipPose() const;
  static bool isSaneTransform(const Eigen::Isometry3d& transform);
  /// The RCM-constrained 4-DoF servo: commands tip position (3) and shaft roll
  /// (1); shaft pitch/yaw follow from holding the shaft on the trocar point.
  Eigen::Matrix<double, 6, 1> rcmServo(const Eigen::Isometry3d& base_T_tip,
                                       const PoseCommand& target);
  bool resolveFrankaModel();
  /// How much of the commanded twist may be executed without driving a joint
  /// into a stop. 1.0 = unrestricted, 0.0 = fully blocked.
  double jointLimitScale(const Eigen::Matrix<double, 6, 1>& twist);
  /// Signed roll correction about the shaft, from a reference that is parallel
  /// transported along the shaft so that pivoting induces no roll.
  double rollCorrection(const Eigen::Isometry3d& base_T_tip, const Eigen::Vector3d& shaft);
  /// Drive the tip back to where it was when the controller activated, holding
  /// the RCM the whole way. Sets `arrived` once inside both tolerances.
  Eigen::Matrix<double, 6, 1> homingTwist(const Eigen::Isometry3d& base_T_tip, bool& arrived);
  void publishFrames(const rclcpp::Time& time, const Eigen::Isometry3d& base_T_tip);

  std::unique_ptr<franka_semantic_components::FrankaCartesianVelocityInterface>
      franka_cartesian_velocity_;

  // ---- parameters -------------------------------------------------------
  std::string arm_prefix_;
  std::string base_frame_;
  std::string trocar_frame_;
  std::string tip_frame_;
  double trocar_depth_{0.10};
  double ne_t_ee_z_{-0.317};
  bool set_tcp_frame_{true};
  bool set_default_collision_behavior_{true};
  double command_timeout_{0.3};
  double max_linear_velocity_{0.05};
  double max_angular_velocity_{0.5};
  double max_linear_acceleration_{0.25};
  double max_angular_acceleration_{1.0};
  /// Time constant of the first-order filter on the commanded twist. Bounds the
  /// jerk franka's motion generator sees; 0 disables the filter.
  double command_smoothing_time_{0.1};
  /// true (default): the twist is a spatial twist referenced to the trocar
  ///        origin, so a pure angular command pivots about the trocar point and
  ///        leaves it stationary.
  /// false: the twist's linear part is the velocity of the tip origin, so a
  ///        pure angular command spins the tool about the tip instead.
  bool reference_point_is_trocar_{true};
  bool publish_tf_{true};
  double publish_rate_{100.0};

  // ---- pose (teleop) input mode ----------------------------------------
  /// false: subscribe to a trocar-frame Twist. true: subscribe to a target tip
  /// pose and run the RCM-constrained 4-DoF servo in the 1 kHz loop.
  bool pose_input_mode_{false};
  double position_gain_{6.0};
  double rcm_gain_{8.0};
  double roll_gain_{6.0};
  double max_roll_velocity_{3.0};
  /// Feedforward of the target's own velocity, 0..1. Carries the bulk of the
  /// motion so the P term (and with it the loop lag that causes overshoot)
  /// stays small.
  double feedforward_gain_{0.0};
  /// Extra lag assumed in the braking distance, on top of the smoothing filter,
  /// to cover franka's own tracking lag.
  double brake_lag_margin_{0.10};
  /// Final ceiling on how fast the COMBINED angular command may change. The
  /// per-term caps do not cover the roll component swinging with the shaft.
  double max_total_angular_acceleration_{1.5};
  /// Final ceiling on the MAGNITUDE of the combined angular command, in rad/s.
  /// franka's own limit is kMaxRotationalVelocity = 2.5 rad/s and the firmware
  /// aborts above it; libfranka's rate limiter that would clamp it is default
  /// OFF in franka_hardware, so this is the only thing standing in front of it.
  double max_total_angular_velocity_{2.0};
  double feedforward_filter_{0.02};
  /// Roll gets its OWN acceleration budget. It rides almost entirely on joint 7,
  /// which has far more jerk headroom than the joints the pivot terms load.
  double max_roll_acceleration_{3.5};
  double min_depth_{0.01};
  double max_depth_{0.30};

  // ---- captured at activation -------------------------------------------
  Eigen::Isometry3d base_T_trocar_{Eigen::Isometry3d::Identity()};
  /// The pose to come back to on shutdown. Position plus the tool's own x-axis,
  /// which carries the roll; the shaft direction is NOT stored because holding
  /// the RCM makes it a function of the tip position and the trocar.
  Eigen::Vector3d home_tip_position_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d home_tool_x_{Eigen::Vector3d::UnitX()};
  /// Recorded only so the log can say how close the posture came back. The
  /// redundant DoF is NOT commandable in Cartesian velocity mode (see
  /// LAPARO_CONTROL_HANDOFF.md section 6b), so this is a report, not a target.
  std::array<double, 7> home_q_{};
  bool home_q_valid_{false};

  // ---- return-to-home ----------------------------------------------------
  double homing_speed_{0.02};
  double homing_gain_{2.0};
  double homing_timeout_{30.0};
  double homing_position_tolerance_{0.002};
  double homing_roll_tolerance_{0.035};
  /// Written by the service callback (non-RT), read by update() (RT).
  std::atomic<bool> homing_request_{false};
  std::atomic<bool> homing_active_{false};
  bool homing_{false};          // RT-owned
  double homing_elapsed_{0.0};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_home_service_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>> homing_publisher_;

  // ---- runtime state ----------------------------------------------------
  realtime_tools::RealtimeBuffer<TwistCommand> command_buffer_;
  realtime_tools::RealtimeBuffer<PoseCommand> pose_buffer_;
  realtime_tools::RealtimeBuffer<RollCommand> roll_buffer_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr roll_subscription_;
  Eigen::Vector3d roll_reference_{Eigen::Vector3d::Zero()};  // unit, perpendicular to the shaft
  double roll_twist_prev_{0.0};
  bool roll_anchored_{false};
  Eigen::Vector3d target_prev_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d target_velocity_{Eigen::Vector3d::Zero()};
  double roll_rate_ff_{0.0};
  double roll_rate_applied_{0.0};
  Eigen::Vector3d last_command_angular_{Eigen::Vector3d::Zero()};
  bool target_history_valid_{false};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>> tip_publisher_;
  std::array<std::size_t, 16> pose_state_index_{};
  Eigen::Matrix<double, 6, 1> applied_twist_{Eigen::Matrix<double, 6, 1>::Zero()};
  bool command_is_fresh_{false};

  std::shared_ptr<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>> tf_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>
      trocar_publisher_;
  double publish_accumulator_{0.0};

  /// Scale the commanded twist down as any joint approaches a stop. Needs only
  /// the model/state pointers, no elbow command interface.
  bool joint_limit_governor_{true};
  double governor_activation_{0.35};
  double governor_scale_{1.0};   // last applied, for logging
  std::string robot_type_;
  franka_hardware::Model* franka_model_{nullptr};
  franka::RobotState* franka_state_{nullptr};


  /// The elbow (franka's only nullspace handle in Cartesian velocity mode) is
  /// deliberately NOT claimed: commanding it in this mode aborts on this
  /// hardware. See LAPARO_CONTROL_HANDOFF.md section 6b.
  static constexpr bool k_elbow_activated{false};
  static constexpr std::size_t k_pose_elements{16};
};

}  // namespace laparo_twist_controller
