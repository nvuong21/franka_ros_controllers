#include <franka_cartesian_controller/trajectory_generator.h>

namespace trajectory_generator
{
Joint7DOFTrajectoryGenerator::Joint7DOFTrajectoryGenerator()
{
  dq_max_ = 0.1 * franka_spec::JOINT_VELOCITY_LIMIT;
  ddq_max_start_ = 0.1 * franka_spec::JOINT_ACCELERATION_LIMIT;
  ddq_max_goal_ = 0.1 * franka_spec::JOINT_ACCELERATION_LIMIT;

  dq_max_sync_.setZero();
  q_start_.setZero();
  q_goal_.setZero();
  delta_q_.setZero();
  t_1_sync_.setZero();
  t_2_sync_.setZero();
  t_f_sync_.setZero();
  q_1_.setZero();
}

bool Joint7DOFTrajectoryGenerator::calculateDesiredValues(
    double t, Vector7d* delta_q_d) const
{
  Vector7i sign_delta_q;
  sign_delta_q << delta_q_.cwiseSign().cast<int>();
  Vector7d t_d = t_2_sync_ - t_1_sync_;
  Vector7d delta_t_2_sync = t_f_sync_ - t_2_sync_;
  std::array<bool, 7> joint_motion_finished{};

  for (size_t i = 0; i < 7; i++)
  {
    if (std::abs(delta_q_[i]) < kDeltaQMotionFinished)
    {
      (*delta_q_d)[i] = 0;
      joint_motion_finished[i] = true;
    }
    else
    {
      if (t < t_1_sync_[i])
      {
        (*delta_q_d)[i] = -1.0 / std::pow(t_1_sync_[i], 3.0) * dq_max_sync_[i] *
                          sign_delta_q[i] * (0.5 * t - t_1_sync_[i]) *
                          std::pow(t, 3.0);
      }
      else if (t >= t_1_sync_[i] && t < t_2_sync_[i])
      {
        (*delta_q_d)[i] =
            q_1_[i] + (t - t_1_sync_[i]) * dq_max_sync_[i] * sign_delta_q[i];
      }
      else if (t >= t_2_sync_[i] && t < t_f_sync_[i])
      {
        (*delta_q_d)[i] =
            delta_q_[i] +
            0.5 *
                (1.0 / std::pow(delta_t_2_sync[i], 3.0) *
                     (t - t_1_sync_[i] - 2.0 * delta_t_2_sync[i] - t_d[i]) *
                     std::pow((t - t_1_sync_[i] - t_d[i]), 3.0) +
                 (2.0 * t - 2.0 * t_1_sync_[i] - delta_t_2_sync[i] -
                  2.0 * t_d[i])) *
                dq_max_sync_[i] * sign_delta_q[i];
      }
      else
      {
        (*delta_q_d)[i] = delta_q_[i];
        joint_motion_finished[i] = true;
      }
    }
  }
  return std::all_of(joint_motion_finished.cbegin(),
                     joint_motion_finished.cend(), [](bool x) { return x; });
}

void Joint7DOFTrajectoryGenerator::calculateSynchronizedValues()
{
  Vector7d dq_max_reach(dq_max_);
  Vector7d t_f = Vector7d::Zero();
  Vector7d delta_t_2 = Vector7d::Zero();
  Vector7d t_1 = Vector7d::Zero();
  Vector7d delta_t_2_sync = Vector7d::Zero();
  Vector7i sign_delta_q;
  // delta_q_ = q_goal_ - q_start_
  sign_delta_q << delta_q_.cwiseSign().cast<int>();

  for (size_t i = 0; i < 7; i++)
  {
    // if delta_q_ < kDeltaQMotionFinished then do nothing
    if (std::abs(delta_q_[i]) > kDeltaQMotionFinished)
    {
      // Eq. 13.46
      if (std::abs(delta_q_[i]) <
          (3.0 / 4.0 * (std::pow(dq_max_[i], 2.0) / ddq_max_start_[i]) +
           3.0 / 4.0 * (std::pow(dq_max_[i], 2.0) / ddq_max_goal_[i])))
      {
        // recalculate dq_max
        dq_max_reach[i] = std::sqrt(4.0 / 3.0 * delta_q_[i] * sign_delta_q[i] *
                                    (ddq_max_start_[i] * ddq_max_goal_[i]) /
                                    (ddq_max_start_[i] + ddq_max_goal_[i]));
      }
      // t1, t2, tf are the end of acceleration, constant, deceleration phases
      t_1[i] = 1.5 * dq_max_reach[i] / ddq_max_start_[i];
      // t2 = t1 + delta_t2
      delta_t_2[i] = 1.5 * dq_max_reach[i] / ddq_max_goal_[i];
      // traveling time
      t_f[i] = t_1[i] / 2.0 + delta_t_2[i] / 2.0 +
               std::abs(delta_q_[i]) / dq_max_reach[i];
    }
  }
  // recalculate t1, t2, tf, dq_max_ to achieve synchronized motion
  double max_t_f = t_f.maxCoeff();
  for (size_t i = 0; i < 7; i++)
  {
    if (std::abs(delta_q_[i]) > kDeltaQMotionFinished)
    {
      double a = 1.5 / 2.0 * (ddq_max_goal_[i] + ddq_max_start_[i]);
      double b = -1.0 * max_t_f * ddq_max_goal_[i] * ddq_max_start_[i];
      double c = std::abs(delta_q_[i]) * ddq_max_goal_[i] * ddq_max_start_[i];
      double delta = b * b - 4.0 * a * c;
      if (delta < 0.0)
      {
        delta = 0.0;
      }
      dq_max_sync_[i] = (-1.0 * b - std::sqrt(delta)) / (2.0 * a);
      t_1_sync_[i] = 1.5 * dq_max_sync_[i] / ddq_max_start_[i];
      delta_t_2_sync[i] = 1.5 * dq_max_sync_[i] / ddq_max_goal_[i];
      t_f_sync_[i] = (t_1_sync_)[i] / 2.0 + delta_t_2_sync[i] / 2.0 +
                     std::abs(delta_q_[i] / dq_max_sync_[i]);
      t_2_sync_[i] = (t_f_sync_)[i] - delta_t_2_sync[i];
      q_1_[i] = (dq_max_sync_)[i] * sign_delta_q[i] * (0.5 * (t_1_sync_)[i]);
    }
  }
}

bool Joint7DOFTrajectoryGenerator::update(Vector7d& out,
                                          const Vector7d& q_current,
                                          double period)
{
  if (time_ == 0.0)
  {
    q_start_ = q_current;
    delta_q_ = q_goal_ - q_start_;
    calculateSynchronizedValues();
  }

  time_ += period;

  Vector7d delta_q_d;
  bool motion_finished = calculateDesiredValues(time_, &delta_q_d);

  out = q_start_ + delta_q_d;
  return motion_finished;
}

Point4DOFTrajectoryGenerator::Point4DOFTrajectoryGenerator()
{
  // dq_max_ = 0.1 * franka_spec::JOINT_VELOCITY_LIMIT;
  // ddq_max_start_ = 0.1 * franka_spec::JOINT_ACCELERATION_LIMIT;
  // ddq_max_goal_ = 0.1 * franka_spec::JOINT_ACCELERATION_LIMIT;

  dq_max_sync_.setZero();
  q_start_.setZero();
  q_goal_.setZero();
  delta_q_.setZero();
  t_1_sync_.setZero();
  t_2_sync_.setZero();
  t_f_sync_.setZero();
  q_1_.setZero();
}

bool Point4DOFTrajectoryGenerator::calculateDesiredValues(
    double t, Vector4d* delta_q_d) const
{
  Vector4i sign_delta_q;
  sign_delta_q << delta_q_.cwiseSign().cast<int>();
  Vector4d t_d = t_2_sync_ - t_1_sync_;
  Vector4d delta_t_2_sync = t_f_sync_ - t_2_sync_;
  std::array<bool, 4> joint_motion_finished{};

  for (size_t i = 0; i < 4; i++)
  {
    if (std::abs(delta_q_[i]) < kDeltaQMotionFinished)
    {
      (*delta_q_d)[i] = 0;
      joint_motion_finished[i] = true;
    }
    else
    {
      if (t < t_1_sync_[i])
      {
        (*delta_q_d)[i] = -1.0 / std::pow(t_1_sync_[i], 3.0) * dq_max_sync_[i] *
                          sign_delta_q[i] * (0.5 * t - t_1_sync_[i]) *
                          std::pow(t, 3.0);
      }
      else if (t >= t_1_sync_[i] && t < t_2_sync_[i])
      {
        (*delta_q_d)[i] =
            q_1_[i] + (t - t_1_sync_[i]) * dq_max_sync_[i] * sign_delta_q[i];
      }
      else if (t >= t_2_sync_[i] && t < t_f_sync_[i])
      {
        (*delta_q_d)[i] =
            delta_q_[i] +
            0.5 *
                (1.0 / std::pow(delta_t_2_sync[i], 3.0) *
                     (t - t_1_sync_[i] - 2.0 * delta_t_2_sync[i] - t_d[i]) *
                     std::pow((t - t_1_sync_[i] - t_d[i]), 3.0) +
                 (2.0 * t - 2.0 * t_1_sync_[i] - delta_t_2_sync[i] -
                  2.0 * t_d[i])) *
                dq_max_sync_[i] * sign_delta_q[i];
      }
      else
      {
        (*delta_q_d)[i] = delta_q_[i];
        joint_motion_finished[i] = true;
      }
    }
  }
  return std::all_of(joint_motion_finished.cbegin(),
                     joint_motion_finished.cend(), [](bool x) { return x; });
}

void Point4DOFTrajectoryGenerator::calculateSynchronizedValues()
{
  Vector4d dq_max_reach(dq_max_);
  Vector4d t_f = Vector4d::Zero();
  Vector4d delta_t_2 = Vector4d::Zero();
  Vector4d t_1 = Vector4d::Zero();
  Vector4d delta_t_2_sync = Vector4d::Zero();
  Vector4i sign_delta_q;
  // delta_q_ = q_goal_ - q_start_
  sign_delta_q << delta_q_.cwiseSign().cast<int>();

  for (size_t i = 0; i < 4; i++)
  {
    // if delta_q_ < kDeltaQMotionFinished then do nothing
    if (std::abs(delta_q_[i]) > kDeltaQMotionFinished)
    {
      // Eq. 13.46
      if (std::abs(delta_q_[i]) <
          (3.0 / 4.0 * (std::pow(dq_max_[i], 2.0) / ddq_max_start_[i]) +
           3.0 / 4.0 * (std::pow(dq_max_[i], 2.0) / ddq_max_goal_[i])))
      {
        // recalculate dq_max
        dq_max_reach[i] = std::sqrt(4.0 / 3.0 * delta_q_[i] * sign_delta_q[i] *
                                    (ddq_max_start_[i] * ddq_max_goal_[i]) /
                                    (ddq_max_start_[i] + ddq_max_goal_[i]));
      }
      // t1, t2, tf are the end of acceleration, constant, deceleration phases
      t_1[i] = 1.5 * dq_max_reach[i] / ddq_max_start_[i];
      // t2 = t1 + delta_t2
      delta_t_2[i] = 1.5 * dq_max_reach[i] / ddq_max_goal_[i];
      // traveling time
      t_f[i] = t_1[i] / 2.0 + delta_t_2[i] / 2.0 +
               std::abs(delta_q_[i]) / dq_max_reach[i];
    }
  }
  // recalculate t1, t2, tf, dq_max_ to achieve synchronized motion
  double max_t_f = t_f.maxCoeff();
  for (size_t i = 0; i < 4; i++)
  {
    if (std::abs(delta_q_[i]) > kDeltaQMotionFinished)
    {
      double a = 1.5 / 2.0 * (ddq_max_goal_[i] + ddq_max_start_[i]);
      double b = -1.0 * max_t_f * ddq_max_goal_[i] * ddq_max_start_[i];
      double c = std::abs(delta_q_[i]) * ddq_max_goal_[i] * ddq_max_start_[i];
      double delta = b * b - 4.0 * a * c;
      if (delta < 0.0)
      {
        delta = 0.0;
      }
      dq_max_sync_[i] = (-1.0 * b - std::sqrt(delta)) / (2.0 * a);
      t_1_sync_[i] = 1.5 * dq_max_sync_[i] / ddq_max_start_[i];
      delta_t_2_sync[i] = 1.5 * dq_max_sync_[i] / ddq_max_goal_[i];
      t_f_sync_[i] = (t_1_sync_)[i] / 2.0 + delta_t_2_sync[i] / 2.0 +
                     std::abs(delta_q_[i] / dq_max_sync_[i]);
      t_2_sync_[i] = (t_f_sync_)[i] - delta_t_2_sync[i];
      q_1_[i] = (dq_max_sync_)[i] * sign_delta_q[i] * (0.5 * (t_1_sync_)[i]);
    }
  }
}

CartesianPoseTrajectoryGenerator::CartesianPoseTrajectoryGenerator()
{
  dx_max_ = franka_spec::CARTESIAN_VELOCITY_LIMIT;
  ddx_max_start_ = franka_spec::CARTESIAN_ACCELERATION_LIMIT;
  ddx_max_goal_ = franka_spec::CARTESIAN_ACCELERATION_LIMIT;

  p_goal_.setZero();
  q_goal_.setIdentity();
  pt4_trajectory_generator_ = Point4DOFTrajectoryGenerator();
}

bool CartesianPoseTrajectoryGenerator::update(Vector3d& p_out,
                                              Quaterniond& q_out,
                                              const Vector3d& p_current,
                                              const Quaterniond& q_current,
                                              double period)
{
  if (time_ == 0.)
  {
    p_start_ = p_current;
    q_start_ = q_current;
    // configuration
    Vector3d qdiff = transformation::quaternionDifference(q_current, q_goal_);

    Vector4d y_start, y_goal, dy_max, ddy_max;
    y_start.head(3) = p_current;
    y_start(3) = 0;
    y_goal.head(3) = p_goal_;
    y_goal(3) = qdiff.norm();
    rotation_axis_ = qdiff.normalized();

    Vector3d scale_dx_max =
        dx_max_.tail(3).cwiseQuotient(rotation_axis_.cwiseAbs());
    dy_max(3) = scale_dx_max.minCoeff();
    dy_max.head(3) = dx_max_.head(3);

    Vector3d scale_ddx_max =
        ddx_max_start_.tail(3).cwiseQuotient(rotation_axis_.cwiseAbs());
    ddy_max(3) = scale_dx_max.minCoeff();
    ddy_max.head(3) = ddx_max_start_.head(3);

    pt4_trajectory_generator_.configure(y_start, y_goal, dy_max, ddy_max);
  }

  time_ += period;
  Vector4d delta_q_d;
  bool motion_finished =
      pt4_trajectory_generator_.calculateDesiredValues(time_, &delta_q_d);

  p_out = p_start_ + delta_q_d.head(3);
  Eigen::AngleAxisd delta_aa(delta_q_d(3), rotation_axis_);
  Quaterniond delta_q(delta_aa);
  q_out = delta_q * q_start_;
  return motion_finished;
}

}  // namespace trajectory_generator