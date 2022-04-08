#include <franka_cartesian_controller/motion_primitives.h>

namespace motion_primitive
{
// ---- MOVE TO POSE
Vector7d MoveToPose::step(double timestep)
{
  if (motion_time_ == 0.0)
  {
    planMotion();
  }
  motion_time_ += timestep;
  controller_->updateState();
  // update motion status
  Vector3d eef_pos = controller_->getPositionFeedback();
  Quaterniond eef_quat = controller_->getOrientationFeedback();
  Vector3d position_error, orientation_error;
  position_error = target_pos_ - controller_->getPositionFeedback();
  orientation_error = transformation::quaternionDifference(
      controller_->getOrientationFeedback(), target_quat_);

  if (motion_time_ > max_duration_)
  {
    status_ = MotionPrimitiveStatus::FAIL;
  }
  // else if (is_trajectory_end_ && position_error.norm() < kPositionFinished &&
  //          orientation_error.norm() < kOrientationFinished)
  // {
  //   status_ = MotionPrimitiveStatus::SUCCESS;
  // }
  // ignore position error
  else if (is_trajectory_end_)
  {
    status_ = MotionPrimitiveStatus::SUCCESS;
  }

  ROS_DEBUG_STREAM_THROTTLE(0.5, "position_error" << std::endl
                                                  << position_error.transpose());
  ROS_DEBUG_STREAM_THROTTLE(0.5, "orientation_error"
                                     << std::endl
                                     << orientation_error.norm());

  // else
  // {
  //   status_ = MotionPrimitiveStatus::EXECUTING;
  // }

  // ROS_DEBUG_STREAM_THROTTLE(0.5, "position_error" << std::endl
  //                                                 << position_error.norm());
  // ROS_DEBUG_STREAM_THROTTLE(0.5, "orientation_error"
  //                                    << std::endl
  //                                    << orientation_error.norm());
  // calculate tau_cmd
  Vector7d tau_cmd;
  Vector3d pd;
  Quaterniond qd;
  if (status_ == MotionPrimitiveStatus::EXECUTING)
  {
    is_trajectory_end_ =
        traj_gen_.update(pd, qd, controller_->getPositionCommand(),
                         controller_->getOrientationCommand(), timestep);
  }
  else
  {
    pd = controller_->getPositionCommand();
    qd = controller_->getOrientationCommand();
    termination_time_.set(motion_time_);
  }
  tau_cmd = controller_->forward(pd, qd);
  // ROS_DEBUG_STREAM_THROTTLE(0.5, "tau_cmd" << std::endl << tau_cmd);
  return tau_cmd;
}

void MoveToPose::setParam(Vector3d target_pos_task,
                          Quaterniond target_quat_task, double linear_speed,
                          double rotation_speed, double max_duration,
                          Vector3d task_frame_pos, Quaterniond task_frame_quat)
{
  ROS_DEBUG("MoveToPose: set parameters for motion");
  resetTimeAndStatus();

  task_frame_pos_ = task_frame_pos;
  task_frame_quat_ = task_frame_quat;
  max_duration_ = max_duration;
  // transform to base frame
  transformation::transformPose(target_pos_, target_quat_, target_pos_task,
                                target_quat_task, task_frame_pos_,
                                task_frame_quat_);
  traj_gen_.configure(target_pos_, target_quat_, linear_speed, rotation_speed,
                      1);
  is_trajectory_end_ = false;
  // ROS_DEBUG_STREAM("linear_speed" << std::endl << linear_speed);
  // ROS_DEBUG_STREAM("rotation_speed" << std::endl << rotation_speed);
}

void MoveToPose::planMotion()
{
  MotionPrimitiveBase::planMotion();
  ROS_DEBUG("MoveToPose: planned for motion");
}

// ---- MOVE TO POSE ACCURATE
Vector7d MoveToPoseAccurate::step(double timestep)
{
  if (motion_time_ == 0.0)
  {
    ROS_DEBUG_STREAM("ki: " << ki_);
    planMotion();
  }
  motion_time_ += timestep;
  controller_->updateState();
  // update motion status
  // Vector3d eef_pos = controller_->getPositionFeedback();
  // Quaterniond eef_quat = controller_->getOrientationFeedback();
  Vector3d position_error, orientation_error;
  position_error = target_pos_ - controller_->getPositionFeedback();
  orientation_error = transformation::quaternionDifference(
      controller_->getOrientationFeedback(), target_quat_);

  if (motion_time_ > max_duration_)
  {
    status_ = MotionPrimitiveStatus::FAIL;
  }
  else if (is_trajectory_end_ && position_error.norm() < kPositionFinished &&
           orientation_error.norm() < kOrientationFinished)
  {
    status_ = MotionPrimitiveStatus::SUCCESS;
  }
  // else
  // {
  //   status_ = MotionPrimitiveStatus::EXECUTING;
  // }

  ROS_DEBUG_STREAM_THROTTLE(0.5, "position_error" << std::endl
                                                  << position_error.transpose());
  ROS_DEBUG_STREAM_THROTTLE(0.5, "orientation_error"
                                     << std::endl
                                     << orientation_error.norm());
  // calculate tau_cmd
  Vector7d tau_cmd;
  Vector3d pd;
  Quaterniond qd;
  if (status_ == MotionPrimitiveStatus::EXECUTING)
  {
    is_trajectory_end_ =
        traj_gen_.update(pd, qd, controller_->getPositionCommand(),
                         controller_->getOrientationCommand(), timestep);
    // fine adjustment
    if (is_trajectory_end_) {
      Vector3d delta_pd = ki_*position_error;
      Vector3d delta_ori = ki_/8*orientation_error;
      pd = controller_->getPositionCommand() + delta_pd;
      qd = controller_->getOrientationCommand();
      transformation::integrateOrientation(qd, delta_ori, 1);
    }
  }
  else
  {
    pd = controller_->getPositionCommand();
    qd = controller_->getOrientationCommand();
    termination_time_.set(motion_time_);
  }
  tau_cmd = controller_->forward(pd, qd);
  // ROS_DEBUG_STREAM_THROTTLE(0.5, "tau_cmd" << std::endl << tau_cmd);
  return tau_cmd;
}

// ---- MOVE TO CONTACT
Vector7d MoveToContact::step(double timestep)
{
  // ROS_DEBUG_STREAM_ONCE("S after" << std::endl << S_);
  // ROS_DEBUG_STREAM_ONCE("direction after" << std::endl << direction_);
  // ROS_DEBUG_STREAM_ONCE("speed after" << std::endl << speed_);
  // ROS_DEBUG_STREAM_ONCE("target_force after" << std::endl << target_force_);
  // ROS_DEBUG_STREAM_ONCE("force_thresh after" << std::endl << force_thresh_);
  // ROS_DEBUG_STREAM_ONCE("task_frame_pos after" << std::endl <<
  // task_frame_pos_); ROS_DEBUG_STREAM_ONCE("task_frame_quat after" <<
  // std::endl << task_frame_quat_.coeffs());
  if (motion_time_ == 0.0)
  {
    planMotion();
  }
  motion_time_ += timestep;
  // update motion status
  controller_->updateState();
  double f_proj = controller_->getForceFeedback().dot(direction_);
  ROS_DEBUG_STREAM_THROTTLE(0.5, "f_proj " << f_proj);
  if (motion_time_ > max_duration_)
  {
    status_ = MotionPrimitiveStatus::FAIL;
  }
  else if (f_proj > force_thresh_)
  {
    status_ = MotionPrimitiveStatus::SUCCESS;
  }
  // else
  // {
  //   if (status_ != MotionPrimitiveStatus::SUCCESS)
  //     status_ = MotionPrimitiveStatus::EXECUTING;
  // }

  // calculate tau cmd
  Vector7d tau_cmd;
  Vector6d vd;
  if (status_ == MotionPrimitiveStatus::EXECUTING)
  {
    vd = speed_ * direction_;
  }
  else
  {
    vd.setZero();
    termination_time_.set(motion_time_);
  }
  pd_ = pd_ + timestep * vd.head(3);
  transformation::integrateOrientation(qd_, vd.tail(3), timestep);
  // filter
  S_filter_ = EMAFilter<Matrix6d>(S_filter_, S_, kFilter);
  target_force_filter_ =
      EMAFilter<Vector6d>(target_force_filter_, target_force_, kFilter);

  // TODO vd=0 or smoothen vd?
  // tau_cmd = controller_->forward(pd_, qd_, vd, target_force_filter_,
  // S_filter_);
  tau_cmd = controller_->forward(pd_, qd_, Vector6d::Zero(),
                                 target_force_filter_, S_filter_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "tau_cmd"
  // << std::endl << tau_cmd); ROS_DEBUG_STREAM_THROTTLE(0.1, "kFilter" <<
  // std::endl << kFilter); ROS_DEBUG_STREAM_THROTTLE(0.1, "S_filter" <<
  // std::endl << S_filter_); ROS_DEBUG_STREAM_THROTTLE(0.1,
  // "target_force_filter_"
  //                                     << std::endl
  //                                     << target_force_filter_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "S" << std::endl << S_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "target_force_"
  //                                     << std::endl
  //                                     << target_force_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "vd" << std::endl << vd);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "pd_" << std::endl << pd_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "qd_" << std::endl << qd_.coeffs());
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "f_proj" << std::endl << f_proj);
  // tau_cmd.setZero();
  return tau_cmd;
}

void MoveToContact::setParam(Vector6d direction_task,
                             Vector6d target_force_task, double speed,
                             double force_thresh, double max_duration,
                             Vector3d task_frame_pos,
                             Quaterniond task_frame_quat)
{
  ROS_DEBUG("MoveToContact: set parameters for motion");
  resetTimeAndStatus();
  speed_ = speed;
  force_thresh_ = force_thresh;
  max_duration_ = max_duration;
  task_frame_pos_ = task_frame_pos;
  task_frame_quat_ = task_frame_quat;

  direction_ =
      transformation::transformSpatial(direction_task, task_frame_quat_);
  target_force_ =
      transformation::transformSpatial(target_force_task, task_frame_quat_);
  // selection matrix
  Vector6d S_task_vector = target_force_task.cwiseEqual(0).cast<double>();
  Matrix6d S_task = Eigen::DiagonalMatrix<double, 6>(S_task_vector);
  S_.setIdentity();
  S_.topLeftCorner(3, 3) = transformation::similarityTransform(
      S_task.topLeftCorner(3, 3), task_frame_quat_);
  S_.bottomRightCorner(3, 3) = transformation::similarityTransform(
      S_task.bottomRightCorner(3, 3), task_frame_quat_);

  // ROS_DEBUG_STREAM("S" << std::endl << S_);
  // ROS_DEBUG_STREAM("direction" << std::endl << direction_);
  // ROS_DEBUG_STREAM("speed" << std::endl << speed_);
  // ROS_DEBUG_STREAM("target_force" << std::endl << target_force_);
  // ROS_DEBUG_STREAM("force_thresh" << std::endl << force_thresh_);
  // ROS_DEBUG_STREAM("task_frame_pos" << std::endl << task_frame_pos_);
  // ROS_DEBUG_STREAM("task_frame_quat" << std::endl <<
  // task_frame_quat_.coeffs());
}

void MoveToContact::planMotion()
{
  ROS_DEBUG("MoveToContact: planned for motion");
  MotionPrimitiveBase::planMotion();
  pd_ = controller_->getPositionCommand();
  qd_ = controller_->getOrientationCommand();
  S_filter_ = controller_->getSelectionMatrix();
  target_force_filter_ = controller_->getForceCommand();
}

// ---- MOVE FIXED DISTANCE
Vector7d MoveFixedDistance::step(double timestep)
{
  if (motion_time_ == 0.0)
  {
    planMotion();
  }
  motion_time_ += timestep;
  // update motion status
  controller_->updateState();
  Vector6d f_proj = controller_->getForceFeedback().cwiseProduct(direction_);
  bool isForceViolated = ((f_proj.cwiseAbs() - kMaxForce).array() > 0).any();
  Vector6d error;
  error.head(3) = controller_->getPositionFeedback() - p0_;
  error.tail(3) = transformation::quaternionDifference(
      q0_, controller_->getOrientationFeedback());
  double distance = error.dot(direction_);
  if (std::abs(distance) > target_distance_)
  {
    status_ = MotionPrimitiveStatus::SUCCESS;
  }
  else if (isForceViolated || motion_time_ > expected_time_ + 0.2)
  {
    status_ = MotionPrimitiveStatus::FAIL;
  }
  // else
  // {
  //   status_ = MotionPrimitiveStatus::EXECUTING;
  // }

  // calculate tau cmd
  Vector7d tau_cmd;
  Vector6d vd;
  if (status_ == MotionPrimitiveStatus::EXECUTING)
  {
    vd = speed_ * direction_;
  }
  else
  {
    vd.setZero();
    termination_time_.set(motion_time_);
  }
  pd_ = pd_ + timestep * vd.head(3);
  transformation::integrateOrientation(qd_, vd.tail(3), timestep);
  // filter
  S_filter_ = EMAFilter<Matrix6d>(S_filter_, S_, kFilter);
  target_force_filter_ =
      EMAFilter<Vector6d>(target_force_filter_, target_force_, kFilter);

  // tau_cmd = controller_->forward(pd_, qd_, vd, target_force_filter_,
  // S_filter_);
  tau_cmd = controller_->forward(pd_, qd_, Vector6d::Zero(),
                                 target_force_filter_, S_filter_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "tau_cmd"
  // << std::endl << tau_cmd); ROS_DEBUG_STREAM_THROTTLE(0.1, "kFilter" <<
  // std::endl << kFilter); ROS_DEBUG_STREAM_THROTTLE(0.1, "S_filter" <<
  // std::endl << S_filter_); ROS_DEBUG_STREAM_THROTTLE(0.1,
  // "target_force_filter_"
  //                                     << std::endl
  //                                     << target_force_filter_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "S" << std::endl << S_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "target_force_"
  //                                     << std::endl
  //                                     << target_force_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "vd" << std::endl << vd);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "pd_" << std::endl << pd_);
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "qd_" << std::endl << qd_.coeffs());
  // ROS_DEBUG_STREAM_THROTTLE(0.1, "f_proj" << std::endl << f_proj);
  // tau_cmd.setZero();
  return tau_cmd;
}

void MoveFixedDistance::setParam(Vector6d direction_task,
                                 Vector6d target_force_task, double speed,
                                 double target_distance,
                                 Vector3d task_frame_pos,
                                 Quaterniond task_frame_quat)
{
  ROS_DEBUG("MoveFixedDistance: set parameters for motion");
  resetTimeAndStatus();
  speed_ = speed;
  target_distance_ = target_distance;
  task_frame_pos_ = task_frame_pos;
  task_frame_quat_ = task_frame_quat;

  direction_ =
      transformation::transformSpatial(direction_task, task_frame_quat_);
  target_force_ =
      transformation::transformSpatial(target_force_task, task_frame_quat_);
  // selection matrix
  Vector6d S_task_vector = target_force_task.cwiseEqual(0).cast<double>();
  Matrix6d S_task = Eigen::DiagonalMatrix<double, 6>(S_task_vector);
  S_.setIdentity();
  S_.topLeftCorner(3, 3) = transformation::similarityTransform(
      S_task.topLeftCorner(3, 3), task_frame_quat_);
  S_.bottomRightCorner(3, 3) = transformation::similarityTransform(
      S_task.bottomRightCorner(3, 3), task_frame_quat_);
  expected_time_ = target_distance_ / speed_;

  // ROS_DEBUG_STREAM("S" << std::endl << S_);
  // ROS_DEBUG_STREAM("direction" << std::endl << direction_);
  // ROS_DEBUG_STREAM("speed" << std::endl << speed_);
  // ROS_DEBUG_STREAM("target_force" << std::endl << target_force_);
  // ROS_DEBUG_STREAM("force_thresh" << std::endl << force_thresh_);
  // ROS_DEBUG_STREAM("task_frame_pos" << std::endl << task_frame_pos_);
  // ROS_DEBUG_STREAM("task_frame_quat" << std::endl <<
  // task_frame_quat_.coeffs());
}

void MoveFixedDistance::planMotion()
{
  ROS_DEBUG("MoveFixedDistance: planned for motion");
  MotionPrimitiveBase::planMotion();
  pd_ = controller_->getPositionCommand();
  qd_ = controller_->getOrientationCommand();
  p0_ = controller_->getPositionFeedback();
  q0_ = controller_->getOrientationFeedback();
  S_filter_ = controller_->getSelectionMatrix();
  target_force_filter_ = controller_->getForceCommand();
}

// ---- INSERT
Vector7d InsertByAdmittance::step(double timestep)
{
  if (motion_time_ == 0.0)
  {
    planMotion();
  }
  controller_->updateState();
  motion_time_ += timestep;
  // update motion status
  if (motion_time_ > max_duration_)
  {
    status_ = MotionPrimitiveStatus::FAIL;
  }
  else if ((controller_->getPositionFeedback() - target_pos_).norm() <
           kGoalThresh)
  {
    status_ = MotionPrimitiveStatus::SUCCESS;
  }
  else
  {
    status_ = MotionPrimitiveStatus::EXECUTING;
  }

  // calculate tau command
  Vector7d tau_cmd;
  Vector6d vd;
  // wait for controller gain to settle
  if (status_ == MotionPrimitiveStatus::EXECUTING && motion_time_ > 0.3)
  {
    vd = -admittance_matrix_ * controller_->getForceFeedback();
    // check velocity limit
    for (size_t i = 0; i < 6; i++)
    {
      double max_vel =
          franka_spec::CARTESIAN_VELOCITY_LIMIT(i) * kVelocityLimitFraction;
      if (vd(i) > max_vel)
      {
        vd(i) = max_vel;
      }
      else if (vd(i) < -max_vel)
      {
        vd(i) = -max_vel;
      }
    }
  }
  else
  {
    vd.setZero();
    if (motion_time_ > 0.3)
      termination_time_.set(motion_time_);
  }
  pd_ = pd_ + vd.head(3) * timestep;
  transformation::integrateOrientation(qd_, vd.tail(3), timestep);
  // filter
  S_filter_ = EMAFilter<Matrix6d>(S_filter_, S_, kFilter);
  target_force_filter_ =
      EMAFilter<Vector6d>(target_force_filter_, target_force_, kFilter);

  tau_cmd = controller_->forward(pd_, qd_, vd, target_force_filter_, S_filter_);
  // ROS_DEBUG_STREAM_THROTTLE(0.5, "vd" << std::endl << vd);
  // ROS_DEBUG_STREAM_THROTTLE(0.5, "admittance_matrix_" << std::endl
  //                                                     << admittance_matrix_);

  // ROS_DEBUG_STREAM_THROTTLE(0.1, "qd_" << std::endl << qd_.coeffs());

  // tau_cmd.setZero();
  return tau_cmd;
}

void InsertByAdmittance::setParam(Vector6d admittance_gain,
                                  Vector3d target_pos_task,
                                  Vector6d target_force_task,
                                  Vector3d task_frame_pos,
                                  Quaterniond task_frame_quat,
                                  double max_duration)
{
  ROS_DEBUG("InsertByAdmittance: set parameters for motion");
  resetTimeAndStatus();
  admittance_matrix_ = Eigen::DiagonalMatrix<double, 6>(admittance_gain);
  task_frame_pos_ = task_frame_pos;
  task_frame_quat_ = task_frame_quat;
  max_duration_ = max_duration;
  target_pos_ = task_frame_pos + task_frame_quat_ * target_pos_task;
  target_force_ =
      transformation::transformSpatial(target_force_task, task_frame_quat_);
  // selection matrix
  Vector6d S_task_vector = target_force_task.cwiseEqual(0).cast<double>();
  Matrix6d S_task = Eigen::DiagonalMatrix<double, 6>(S_task_vector);
  S_.setIdentity();
  S_.topLeftCorner(3, 3) = transformation::similarityTransform(
      S_task.topLeftCorner(3, 3), task_frame_quat_);
  S_.bottomRightCorner(3, 3) = transformation::similarityTransform(
      S_task.bottomRightCorner(3, 3), task_frame_quat_);
  // ROS_DEBUG_STREAM("S" << std::endl << S_);
  // ROS_DEBUG_STREAM("direction" << std::endl << direction_);
  // ROS_DEBUG_STREAM("speed" << std::endl << speed_);
  // ROS_DEBUG_STREAM("target_force" << std::endl << target_force_);
  // ROS_DEBUG_STREAM("force_thresh" << std::endl << force_thresh_);
}

void InsertByAdmittance::planMotion()
{
  ROS_DEBUG("InsertByAdmittance: planned for motion");
  MotionPrimitiveBase::planMotion();

  pd_ = controller_->getPositionCommand();
  qd_ = controller_->getOrientationCommand();
  S_filter_ = controller_->getSelectionMatrix();
  target_force_filter_ = controller_->getForceCommand();
  ROS_DEBUG_STREAM("max_duration" << max_duration_);
}
}  // namespace motion_primitive
