#include <franka_joint_position_controller/trajectory_generator.h>

Joint7DOFTrajectoryGenerator::Joint7DOFTrajectoryGenerator() {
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
    double t,
    Vector7d* delta_q_d) const {
  Vector7i sign_delta_q;
  sign_delta_q << delta_q_.cwiseSign().cast<int>();
  Vector7d t_d = t_2_sync_ - t_1_sync_;
  Vector7d delta_t_2_sync = t_f_sync_ - t_2_sync_;
  std::array<bool, 7> joint_motion_finished{};

  for (size_t i = 0; i < 7; i++) {
    if (std::abs(delta_q_[i]) < kDeltaQMotionFinished) {
      (*delta_q_d)[i] = 0;
      joint_motion_finished[i] = true;
    } else {
      if (t < t_1_sync_[i]) {
        (*delta_q_d)[i] = -1.0 / std::pow(t_1_sync_[i], 3.0) * dq_max_sync_[i] *
                          sign_delta_q[i] * (0.5 * t - t_1_sync_[i]) *
                          std::pow(t, 3.0);
      } else if (t >= t_1_sync_[i] && t < t_2_sync_[i]) {
        (*delta_q_d)[i] =
            q_1_[i] + (t - t_1_sync_[i]) * dq_max_sync_[i] * sign_delta_q[i];
      } else if (t >= t_2_sync_[i] && t < t_f_sync_[i]) {
        (*delta_q_d)[i] =
            delta_q_[i] +
            0.5 *
                (1.0 / std::pow(delta_t_2_sync[i], 3.0) *
                     (t - t_1_sync_[i] - 2.0 * delta_t_2_sync[i] - t_d[i]) *
                     std::pow((t - t_1_sync_[i] - t_d[i]), 3.0) +
                 (2.0 * t - 2.0 * t_1_sync_[i] - delta_t_2_sync[i] -
                  2.0 * t_d[i])) *
                dq_max_sync_[i] * sign_delta_q[i];
      } else {
        (*delta_q_d)[i] = delta_q_[i];
        joint_motion_finished[i] = true;
      }
    }
  }
  return std::all_of(joint_motion_finished.cbegin(),
                     joint_motion_finished.cend(), [](bool x) { return x; });
}

void Joint7DOFTrajectoryGenerator::calculateSynchronizedValues() {
  Vector7d dq_max_reach(dq_max_);
  Vector7d t_f = Vector7d::Zero();
  Vector7d delta_t_2 = Vector7d::Zero();
  Vector7d t_1 = Vector7d::Zero();
  Vector7d delta_t_2_sync = Vector7d::Zero();
  Vector7i sign_delta_q;
  // delta_q_ = q_goal_ - q_start_
  sign_delta_q << delta_q_.cwiseSign().cast<int>();

  for (size_t i = 0; i < 7; i++) {
    // if delta_q_ < kDeltaQMotionFinished then do nothing
    if (std::abs(delta_q_[i]) > kDeltaQMotionFinished) {
      // Eq. 13.46
      if (std::abs(delta_q_[i]) <
          (3.0 / 4.0 * (std::pow(dq_max_[i], 2.0) / ddq_max_start_[i]) +
           3.0 / 4.0 * (std::pow(dq_max_[i], 2.0) / ddq_max_goal_[i]))) {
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
  for (size_t i = 0; i < 7; i++) {
    if (std::abs(delta_q_[i]) > kDeltaQMotionFinished) {
      double a = 1.5 / 2.0 * (ddq_max_goal_[i] + ddq_max_start_[i]);
      double b = -1.0 * max_t_f * ddq_max_goal_[i] * ddq_max_start_[i];
      double c = std::abs(delta_q_[i]) * ddq_max_goal_[i] * ddq_max_start_[i];
      double delta = b * b - 4.0 * a * c;
      if (delta < 0.0) {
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
                                          double period) {
  if (time_ == 0.0) {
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
