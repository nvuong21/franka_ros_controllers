#include <franka_cartesian_controller/utils.h>

#include <array>
#include <eigen3/Eigen/Dense>
#include <iostream>

namespace trajectory_generator {
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector7i = Eigen::Matrix<int, 7, 1>;
using Vector3d = Eigen::Matrix<double, 3, 1>;
using Vector4d = Eigen::Matrix<double, 4, 1>;
using Vector4i = Eigen::Matrix<int, 4, 1>;
using Quaterniond = Eigen::Quaterniond;

/**
 * An example showing how to generate a joint pose motion to a goal
 * position. Adapted from: Wisama Khalil and Etienne Dombre. 2002. Modeling,
 * Identification and Control of Robots (Kogan Page Science Paper edition).
 */
class Joint7DOFTrajectoryGenerator {
 public:
  Joint7DOFTrajectoryGenerator();
  /**
   * Update command joint position calculations and return True of goal is
   * achieved
   *
   * @param[in] out The command joint position to be calculated
   * @param[in] q_current Current joint position.
   * @param[in] period Duration of execution.
   *
   */
  bool update(Vector7d& out, const Vector7d& q_current, double period);

  /*
   * Update goal of the motion generator and reset time
   */
  void configure(const Eigen::Matrix<double, 7, 1>& q_goal) {
    q_goal_ = q_goal;
    time_ = 0.0;
  }

  void configure(const Eigen::Matrix<double, 7, 1>& q_goal,
                 const double& max_velocity_scale,
                 const double& max_acceleration_scale) {
    q_goal_ = q_goal;
    time_ = 0.0;
    dq_max_ = max_velocity_scale * franka_spec::JOINT_VELOCITY_LIMIT;
    ddq_max_start_ =
        max_acceleration_scale * franka_spec::JOINT_ACCELERATION_LIMIT;
    ddq_max_goal_ =
        max_acceleration_scale * franka_spec::JOINT_ACCELERATION_LIMIT;
  }

 private:
  bool calculateDesiredValues(double t, Vector7d* delta_q_d) const;
  void calculateSynchronizedValues();

  static constexpr double kDeltaQMotionFinished = 1e-6;
  Vector7d q_goal_;

  Vector7d q_start_;
  Vector7d delta_q_;

  // trajectory planner parameters
  Vector7d dq_max_sync_;
  Vector7d t_1_sync_;
  Vector7d t_2_sync_;
  Vector7d t_f_sync_;
  Vector7d q_1_;

  double time_ = 0.0;

  // maximum joint velocity
  Vector7d dq_max_;
  // maximum joint acceleration
  Vector7d ddq_max_start_;
  Vector7d ddq_max_goal_;
};

class Point4DOFTrajectoryGenerator {
 public:
  Point4DOFTrajectoryGenerator();
  // bool update(Vector7d &out, const Vector4d &x_current, double period);
  // void configure(const Vector4d &q_start, const Vector4d &q_goal)
  // {
  //   q_goal_ = q_goal;
  //   q_start_ = q_start;
  //   delta_q_ = q_goal - q_start;
  // }

  void configure(const Vector4d& q_start,
                 const Vector4d& q_goal,
                 const Vector4d& max_velocity,
                 const Vector4d& max_acceleration) {
    q_start_ = q_start;
    q_goal_ = q_goal;
    delta_q_ = q_goal - q_start;
    dq_max_ = max_velocity;
    ddq_max_start_ = max_acceleration;
    ddq_max_goal_ = max_acceleration;
    calculateSynchronizedValues();
  }

  // void configure(const Vector4d &max_velocity,
  //                const Vector4d &max_acceleration)
  // {
  //   dq_max_ = max_velocity;
  //   ddq_max_start_ = max_acceleration;
  //   ddq_max_goal_ = max_acceleration;
  // }
  bool calculateDesiredValues(double t, Vector4d* delta_q_d) const;

 private:
  void calculateSynchronizedValues();

  static constexpr double kDeltaQMotionFinished = 1e-6;
  Vector4d q_goal_;

  Vector4d q_start_;
  Vector4d delta_q_;

  // trajectory planner parameters
  Vector4d dq_max_sync_;
  Vector4d t_1_sync_;
  Vector4d t_2_sync_;
  Vector4d t_f_sync_;
  Vector4d q_1_;

  // maximum joint velocity
  Vector4d dq_max_;
  // maximum joint acceleration
  Vector4d ddq_max_start_;
  Vector4d ddq_max_goal_;
};

// generator for postion and quaternion based pose trajectory
class CartesianPoseTrajectoryGenerator {
 public:
  CartesianPoseTrajectoryGenerator();
  bool update(Vector3d& p_out,
              Quaterniond& q_out,
              const Vector3d& p_current,
              const Quaterniond& q_current,
              double period);

  void configure(const Vector3d& p_goal,
                 const Quaterniond& q_goal,
                 const double& max_velocity_scale,
                 const double& max_acceleration_scale) {
    Vector6d max_velocity =
        max_velocity_scale * franka_spec::CARTESIAN_VELOCITY_LIMIT;
    Vector6d max_acceleration =
        max_acceleration_scale * franka_spec::CARTESIAN_ACCELERATION_LIMIT;
    configure(p_goal, q_goal, max_velocity, max_acceleration);
  }
  void configure(const Vector3d& p_goal,
                 const Quaterniond& q_goal,
                 const double& linear_speed,
                 const double& angular_speed,
                 const double& max_acceleration_scale) {
    Vector6d max_velocity;
    max_velocity << linear_speed, linear_speed, linear_speed, angular_speed,
        angular_speed, angular_speed;
    Vector6d max_acceleration =
        max_acceleration_scale * franka_spec::CARTESIAN_ACCELERATION_LIMIT;
    configure(p_goal, q_goal, max_velocity, max_acceleration);
  }
  void configure(const Vector3d& p_goal,
                 const Quaterniond& q_goal,
                 Vector6d max_velocity,
                 Vector6d max_acceleration) {
    time_ = 0.0;
    p_goal_ = p_goal;
    q_goal_ = q_goal;
    // check velocity limit
    for (size_t i = 0; i < 6; i++) {
      if (max_velocity(i) > franka_spec::CARTESIAN_VELOCITY_LIMIT(i)) {
        max_velocity(i) = franka_spec::CARTESIAN_VELOCITY_LIMIT(i);
      } else if (max_velocity(i) < -franka_spec::CARTESIAN_VELOCITY_LIMIT(i)) {
        max_velocity(i) = -franka_spec::CARTESIAN_VELOCITY_LIMIT(i);
      }
    }
    // check acceleration limit
    for (size_t i = 0; i < 6; i++) {
      if (max_acceleration(i) > franka_spec::CARTESIAN_ACCELERATION_LIMIT(i)) {
        max_acceleration(i) = franka_spec::CARTESIAN_ACCELERATION_LIMIT(i);
      } else if (max_acceleration(i) <
                 -franka_spec::CARTESIAN_ACCELERATION_LIMIT(i)) {
        max_acceleration(i) = -franka_spec::CARTESIAN_ACCELERATION_LIMIT(i);
      }
    }
    dx_max_ = max_velocity;
    ddx_max_start_ = max_acceleration;
    ddx_max_goal_ = max_acceleration;
  }

 private:
  Vector3d p_goal_;
  Quaterniond q_goal_;
  Point4DOFTrajectoryGenerator pt4_trajectory_generator_;
  Vector3d p_start_;
  Quaterniond q_start_;
  Vector3d rotation_axis_;  // qstart-> q_goal

  double time_ = 0.0;

  // maximum joint velocity
  Vector6d dx_max_;
  // maximum joint acceleration
  Vector6d ddx_max_start_;
  Vector6d ddx_max_goal_;
};

}  // namespace trajectory_generator
