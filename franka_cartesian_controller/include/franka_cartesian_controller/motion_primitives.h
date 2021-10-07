#include <franka/robot.h>
#include <franka_cartesian_controller/operational_space_controller.h>
#include <franka_cartesian_controller/trajectory_generator.h>
#include <franka_cartesian_controller/utils.h>
#include <ros/console.h>

#include <sstream>
#include <string>

#include "behaviortree_cpp_v3/behavior_tree.h"

namespace motion_primitive
{
using OperationalSpaceController = os_controller::OperationalSpaceController;
using OperationalSpaceControllerPtr =
    std::shared_ptr<OperationalSpaceController>;

enum MotionPrimitiveStatus
{
  EXECUTING = 0,
  SUCCESS,
  FAIL
};

enum MotionPrimitiveType
{
  MOVE_TO_POSE = 0,
  MOVE_TO_CONTACT,
  MOVE_FIXED_DISTANCE,
  INSERT_BY_ADMITTANCE,
  STOP_ROBOT
};

// termination behavior: MPs tend to maintain current command upon termination
class MotionPrimitiveBase
{
 public:
  // can only set once
  struct TimeSwitch
  {
    TimeSwitch() { double isSet = false; }
    void set(const double& data)
    {
      if (!isSet)
      {
        time_ = data;
        isSet = true;
      }
    }
    double get() { return time_; }
    void reset()
    {
      isSet = false;
      time_ = 0;
    }

    double time_;
    bool isSet;
  };
  MotionPrimitiveBase() {}
  MotionPrimitiveBase(OperationalSpaceControllerPtr controller, Vector6d kp,
                      double damping_ratio)
  {
    controller_ = controller;
    kp_ = kp;
    damping_ratio_ = Vector6d::Constant(damping_ratio);
    task_frame_pos_ = Vector3d::Zero();
    task_frame_quat_ = Quaterniond::Identity();
    resetTimeAndStatus();
    kFilter = 0.99;
    status_ = MotionPrimitiveStatus::SUCCESS;
  }

  MotionPrimitiveBase(OperationalSpaceControllerPtr controller, Vector6d kp,
                      Vector6d damping_ratio)
  {
    controller_ = controller;
    kp_ = kp;
    damping_ratio_ = damping_ratio;
    task_frame_pos_ = Vector3d::Zero();
    task_frame_quat_ = Quaterniond::Identity();
    resetTimeAndStatus();
    kFilter = 0.99;
    status_ = MotionPrimitiveStatus::SUCCESS;
  }

  MotionPrimitiveBase(OperationalSpaceControllerPtr controller)
  {
    controller_ = controller;
    kp_ = controller_->getStiffnessVector();
    // damping_ratio_ = controller_->getDampingRatio();
    damping_ratio_ = Vector6d::Constant(controller->getDampingRatio());
    task_frame_pos_ = Vector3d::Zero();
    task_frame_quat_ = Quaterniond::Identity();
    resetTimeAndStatus();
    kFilter = 0.99;
    status_ = MotionPrimitiveStatus::SUCCESS;
  }
  virtual ~MotionPrimitiveBase() {}

  // take a step
  // TODO remove status, external get by getMotionStatus
  virtual Vector7d step(double timestep) = 0;

  void getTaskFrame(Vector3d& position, Quaterniond& quaternion)
  {
    position = task_frame_pos_;
    quaternion = task_frame_quat_;
  }
  double getMotionTime() { return motion_time_; }
  double getTerminationTime() { return termination_time_.get(); }
  MotionPrimitiveStatus getMotionStatus() { return status_; }
  bool isDone()
  {
    return getMotionStatus() != MotionPrimitiveStatus::EXECUTING;
  }

  virtual void ping() {}
  // type of motion primitive
  virtual MotionPrimitiveType getType()
  {
    return MotionPrimitiveType::MOVE_TO_POSE;
  }
  // description
  virtual std::string getDescription() { return "none"; }

 protected:
  OperationalSpaceControllerPtr controller_;

  // controller gain
  Vector6d kp_;
  Vector6d damping_ratio_;

  double motion_time_;           // uptime of motion
  TimeSwitch termination_time_;  // time until termination
  // task frame
  Vector3d task_frame_pos_;
  Quaterniond task_frame_quat_;
  MotionPrimitiveStatus status_;

  double kFilter;  // reach 95% after 0.3s

  // plan for motion called at time_ = 0
  virtual void planMotion() { controller_->setGain(kp_, damping_ratio_); }
  // virtual void updateMotionStatus() {}
  void resetTimeAndStatus()
  {
    motion_time_ = 0.;
    termination_time_.reset();
    status_ = MotionPrimitiveStatus::EXECUTING;
  }
};

class MoveToPose : public MotionPrimitiveBase
{
 public:
  MoveToPose()  // default constructor
  {
    target_pos_.setZero();
    target_quat_.setIdentity();
    target_velocity_.setZero();
    target_acceleration_.setZero();
    // p0_.setZero();
    // q0_.setIdentity();
    max_duration_ = 0;
    traj_gen_ = trajectory_generator::CartesianPoseTrajectoryGenerator();
    is_trajectory_end_ = true;
  }
  MoveToPose(OperationalSpaceControllerPtr controller, Vector6d kp,
             double damping_ratio)
      : MotionPrimitiveBase(controller, kp, damping_ratio)
  {
    MoveToPose();
  }
  MoveToPose(OperationalSpaceControllerPtr controller)
      : MotionPrimitiveBase(controller)
  {
    MoveToPose();
  }
  MoveToPose(OperationalSpaceControllerPtr controller, Vector6d kp,
             Vector6d damping_ratio)
      : MotionPrimitiveBase(controller, kp, damping_ratio)
  {
    MoveToPose();
  }

  ~MoveToPose() {}

  Vector7d step(double timestep) override;

  // set parameters of the motion primitives
  // target_pos_task, target_quat_task: target position and ori
  // with respect to task frame
  // linear_speed in m/s, rotation_speed in rad/s
  void setParam(Vector3d target_pos_task, Quaterniond target_quat_task,
                double linear_speed = 0.1, double rotation_speed = 0.5,
                double max_duration = 5.0,
                Vector3d task_frame_pos = Vector3d::Zero(),
                Quaterniond task_frame_quat = Quaterniond::Identity());

  // default set parameters with repsect to world frame
  // void setParam(Vector3d target_pos_task, Quaterniond target_quat_task)
  // {
  //   Vector3d task_frame_pos = Vector3d::Zero();
  //   Quaterniond task_frame_quat = Quaterniond::Identity();
  //   setParam(target_pos_task, target_quat_task, 0.1, 0.5, 5.0,
  //   task_frame_pos,
  //            task_frame_quat);
  // }

  // set velocity scale instaed of the magnitude
  void setParam(Vector3d target_pos_task, Quaterniond target_quat_task,
                double speed_factor, double max_duration,
                Vector3d task_frame_pos, Quaterniond task_frame_quat)
  {
    double linear_speed =
        speed_factor * franka_spec::CARTESIAN_VELOCITY_LIMIT(0);
    double rotation_speed =
        speed_factor * franka_spec::CARTESIAN_VELOCITY_LIMIT(3);
    setParam(target_pos_task, target_quat_task, linear_speed, rotation_speed,
             max_duration, task_frame_pos, task_frame_quat);
  }

  MotionPrimitiveType getType() override
  {
    return MotionPrimitiveType::MOVE_TO_POSE;
  }

  std::string getDescription() override
  {
    std::stringstream text;
    text << "move to pos " << target_pos_ << " and quat "
         << target_quat_.coeffs();
    return text.str();
  }

 private:
  // parameters (in world frame)
  Vector3d target_pos_;
  Quaterniond target_quat_;
  Vector6d target_velocity_;
  Vector6d target_acceleration_;
  // // Internal state
  // Vector3d p0_;
  // Quaterniond q0_;
  double max_duration_;
  // threshold for termination
  const double kPositionFinished{1e-3};
  const double kOrientationFinished{2e-2};

  // trajectory generator
  trajectory_generator::CartesianPoseTrajectoryGenerator traj_gen_;
  bool is_trajectory_end_;

  void planMotion() override;
};

class MoveToContact : public MotionPrimitiveBase
{
 public:
  // default constructor
  MoveToContact()
  {
    direction_.setZero();
    speed_ = 0;
    force_thresh_ = 0;
    max_duration_ = 0;
    target_force_.setZero();
    S_.setIdentity();
    pd_.setZero();
    qd_.setIdentity();
  }
  MoveToContact(OperationalSpaceControllerPtr controller, Vector6d kp,
                double damping_ratio)
      : MotionPrimitiveBase(controller, kp, damping_ratio)
  {
    MoveToContact();
  }
  MoveToContact(OperationalSpaceControllerPtr controller)
      : MotionPrimitiveBase(controller)
  {
    MoveToContact();
  }
  MoveToContact(OperationalSpaceControllerPtr controller, Vector6d kp,
                Vector6d damping_ratio)
      : MotionPrimitiveBase(controller, kp, damping_ratio)
  {
    MoveToContact();
  }
  ~MoveToContact() {}

  Vector7d step(double timestep) override;
  // set parameters
  // direction_task: direction in task frame
  // target_force_task
  void setParam(Vector6d direction_task, Vector6d target_force_task,
                double speed, double force_thresh, double max_duration = 2,
                Vector3d task_frame_pos = Vector3d::Zero(),
                Quaterniond task_frame_quat = Quaterniond::Identity());

  // default params
  void setParam(Vector6d direction_task, double speed, double force_thresh)
  {
    Vector3d task_frame_pos = Vector3d::Zero();
    Quaterniond task_frame_quat = Quaterniond::Identity();
    Vector6d target_force = Vector6d::Zero();
    setParam(direction_task, target_force, speed, force_thresh, 2.0,
             task_frame_pos, task_frame_quat);
  }

  void ping() override
  {
    ROS_DEBUG_STREAM_ONCE("S test" << std::endl << S_);
    ROS_DEBUG_STREAM_ONCE("direction test" << std::endl << direction_);
    ROS_DEBUG_STREAM_ONCE("speed test" << std::endl << speed_);
    ROS_DEBUG_STREAM_ONCE("target_force test" << std::endl << target_force_);
    ROS_DEBUG_STREAM_ONCE("force_thresh test" << std::endl << force_thresh_);
    ROS_DEBUG_STREAM_ONCE("task_frame_pos test" << std::endl
                                                << task_frame_pos_);
    ROS_DEBUG_STREAM_ONCE("task_frame_quat test" << std::endl
                                                 << task_frame_quat_.coeffs());
  }
  MotionPrimitiveType getType() override
  {
    return MotionPrimitiveType::MOVE_TO_CONTACT;
  }
  std::string getDescription() override
  {
    std::stringstream text;
    text << "move to contact in direction " << direction_ << "until f > "
         << force_thresh_ << "N";
    return text.str();
  }

 private:
  // parameters
  Vector6d direction_;
  double speed_;
  double force_thresh_;
  double max_duration_;
  Vector6d target_force_;
  Matrix6d S_;  // selection matrix
  // filter to ensure a smooth transition between force and motion control
  Vector6d target_force_filter_;
  Matrix6d S_filter_;  // selection matrix
  // desired pose cache
  Vector3d pd_;
  Quaterniond qd_;

  void planMotion() override;
};

class MoveFixedDistance : public MotionPrimitiveBase
{
 public:
  MoveFixedDistance()
  {
    direction_.setZero();
    speed_ = 0;
    target_distance_ = 0;
    target_force_.setZero();
    S_.setIdentity();
    pd_.setZero();
    qd_.setIdentity();
    p0_.setZero();
    q0_.setIdentity();
  }
  MoveFixedDistance(OperationalSpaceControllerPtr controller, Vector6d kp,
                    double damping_ratio)
      : MotionPrimitiveBase(controller, kp, damping_ratio)
  {
    MoveFixedDistance();
  }
  MoveFixedDistance(OperationalSpaceControllerPtr controller)
      : MotionPrimitiveBase(controller)
  {
    MoveFixedDistance();
  }
  MoveFixedDistance(OperationalSpaceControllerPtr controller, Vector6d kp,
                    Vector6d damping_ratio)
      : MotionPrimitiveBase(controller, kp, damping_ratio)
  {
    MoveFixedDistance();
  }
  ~MoveFixedDistance() {}

  Vector7d step(double timestep) override;

  void setParam(Vector6d direction_task, Vector6d target_force_task,
                double speed, double target_distance, Vector3d task_frame_pos,
                Quaterniond task_frame_quat);

  // default parameters
  void setParam(Vector6d direction_task, double speed, double target_distance)
  {
    Vector3d task_frame_pos = Vector3d::Zero();
    Quaterniond task_frame_quat = Quaterniond::Identity();
    Vector6d target_force = Vector6d::Zero();
    setParam(direction_task, target_force, speed, target_distance,
             task_frame_pos, task_frame_quat);
    ;
  }
  MotionPrimitiveType getType() override
  {
    return MotionPrimitiveType::MOVE_FIXED_DISTANCE;
  }
  std::string getDescription() override
  {
    std::stringstream text;
    text << "move fixed distance in direction " << direction_ << "until d > "
         << target_distance_;
    return text.str();
  }

 private:
  void planMotion() override;

  // parameters
  Vector6d direction_;
  double speed_;
  double target_distance_;
  double expected_time_;
  Matrix6d S_;
  Matrix6d S_filter_;
  Vector6d target_force_;
  Vector6d target_force_filter_;

  // position cache
  Vector3d pd_;
  Quaterniond qd_;
  Vector3d p0_;
  Quaterniond q0_;

  // const
  const Vector6d kMaxForce = (Vector6d() << 15, 15, 15, 1, 1, 1).finished();
};

class InsertByAdmittance : public MotionPrimitiveBase
{
 public:
  InsertByAdmittance()
  {
    admittance_matrix_.setZero();
    target_pos_.setZero();
    S_.setIdentity();
    S_filter_.setIdentity();
    target_force_.setZero();
    target_force_filter_.setZero();
    max_duration_ = 0;
    pd_.setZero();
    qd_.setIdentity();
  }
  InsertByAdmittance(OperationalSpaceControllerPtr controller, Vector6d kp,
                     double damping_ratio)
      : MotionPrimitiveBase(controller, kp, damping_ratio)
  {
    InsertByAdmittance();
  }
  InsertByAdmittance(OperationalSpaceControllerPtr controller)
      : MotionPrimitiveBase(controller)
  {
    InsertByAdmittance();
  }
  InsertByAdmittance(OperationalSpaceControllerPtr controller, Vector6d kp,
                     Vector6d damping_ratio)
      : MotionPrimitiveBase(controller, kp, damping_ratio)
  {
    InsertByAdmittance();
  }

  ~InsertByAdmittance() {}

  Vector7d step(double timestep) override;

  void setParam(Vector6d admittance_gain, Vector3d target_pos_task,
                Vector6d target_force_task, Vector3d task_frame_pos,
                Quaterniond task_frame_quat, double max_duration);

  // default params
  void setParam(Vector6d admittance_gain, Vector3d target_pos_task,
                Vector6d target_force_task)
  {
    Vector3d task_frame_pos = Vector3d::Zero();
    Quaterniond task_frame_quat = Quaterniond::Identity();
    setParam(admittance_gain, target_pos_task, target_force_task,
             task_frame_pos, task_frame_quat, 2.0);
  }
  MotionPrimitiveType getType() override
  {
    return MotionPrimitiveType::INSERT_BY_ADMITTANCE;
  }
  std::string getDescription() override
  {
    std::stringstream text;
    text << "insert with force = " << target_force_ << "N";
    return text.str();
  }

 private:
  void planMotion() override;

  Matrix6d admittance_matrix_;
  Vector3d target_pos_;
  Matrix6d S_;
  Matrix6d S_filter_;
  Vector6d target_force_;
  Vector6d target_force_filter_;
  double max_duration_;
  Vector3d pd_;
  Quaterniond qd_;

  const double kGoalThresh = 2e-3;  // 2mm
  const double kVelocityLimitFraction = 0.1;
};

class StopRobot : public MotionPrimitiveBase
{
 public:
  StopRobot(OperationalSpaceControllerPtr controller)
      : MotionPrimitiveBase(controller)
  {
    resetTimeAndStatus();
  }
  ~StopRobot() {}
  Vector7d step(double timestep) override
  {
    if (motion_time_ == 0)
    {
      controller_->stop();
    }
    motion_time_ += timestep;
    // update motion status
    Vector7d prev_tau_d = controller_->getPrevTauCmd();
    if (eigen_utils::isApproxToConstant(prev_tau_d, 0, 1e-3))
    {
      status_ = MotionPrimitiveStatus::SUCCESS;
    }
    else
      status_ = MotionPrimitiveStatus::EXECUTING;

    // dummy
    Vector3d pd = controller_->getPositionFeedback();
    Quaterniond qd = controller_->getOrientationFeedback();
    Vector7d tau_cmd = controller_->forward(pd, qd);
    // updateMotionStatus();
    return tau_cmd;
  }

  MotionPrimitiveType getType() override
  {
    return MotionPrimitiveType::STOP_ROBOT;
  }
  std::string getDescription() override
  {
    std::stringstream text;
    text << "stop robot";
    return text.str();
  }

  //  private:
  //   void updateMotionStatus() override
  //   {
  //     Vector7d prev_tau_d = controller_->getPrevTauCmd();
  //     if (eigen_utils::isApproxToConstant(prev_tau_d, 0, 1e-3))
  //     {
  //       status_ = MotionPrimitiveStatus::SUCCESS;
  //     }
  //     else
  //       status_ = MotionPrimitiveStatus::EXECUTING;
  //   }
};
}  // namespace motion_primitive
