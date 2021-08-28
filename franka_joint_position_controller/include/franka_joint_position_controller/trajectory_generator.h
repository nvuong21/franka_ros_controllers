#include "common.h"

/**
 * 7 dofs trajectory generator. Adapted from: Wisama Khalil and Etienne Dombre. 2002. Modeling,
 * Identification and Control of Robots (Kogan Page Science Paper edition).
 */
class Joint7DOFTrajectoryGenerator
{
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
  bool update(Vector7d &out, const Vector7d &q_current, double period);

  /*
   * Update goal of the motion generator and reset time
   */
  void configure(const Eigen::Matrix<double, 7, 1> &q_goal)
  {
    q_goal_ = q_goal;
    time_ = 0.0;
  }

  void configure(const Eigen::Matrix<double, 7, 1> &q_goal,
                 const double &max_velocity_scale,
                 const double &max_acceleration_scale)
  {
    q_goal_ = q_goal;
    time_ = 0.0;
    dq_max_ = max_velocity_scale * franka_spec::JOINT_VELOCITY_LIMIT;
    ddq_max_start_ =
        max_acceleration_scale * franka_spec::JOINT_ACCELERATION_LIMIT;
    ddq_max_goal_ =
        max_acceleration_scale * franka_spec::JOINT_ACCELERATION_LIMIT;
  }

private:
  bool calculateDesiredValues(double t, Vector7d *delta_q_d) const;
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
