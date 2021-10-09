#pragma once

#include <eigen3/Eigen/Dense>
#include <vector>

const double SMALL_NUMBER = 1e-6;
const double SLIGHTLY_SMALL_NUMBER = 1e-3;

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector3d = Eigen::Matrix<double, 3, 1>;
using Matrix3d = Eigen::Matrix<double, 3, 3>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Quaterniond = Eigen::Quaterniond;
using AngleAxisd = Eigen::AngleAxisd;

const Matrix6d IDENTITY_6X6 = Matrix6d::Identity();
const Matrix3d IDENTITY_3X3 = Matrix3d::Identity();
const Matrix7d IDENTITY_7X7 = Matrix7d::Identity();

template <class T>
struct FixedSizeContainer
{
  FixedSizeContainer() {}
  FixedSizeContainer(const int& size)
  {
    size_ = size;
    data_.resize(size);
    curr_index_ = -1;
  }
  FixedSizeContainer(const int& size, const T& default_val)
      : FixedSizeContainer(size)
  {
    fill(data_.begin(), data_.end(), default_val);
  }
  void push_back(const T& val)
  {
    curr_index_ += 1;
    data_[curr_index_ % size_] = val;
  }
  T get_latest() { return data_[curr_index_ % size_]; }

  std::vector<T> data() { return data_; }

  std::vector<T> data_;
  int size_;
  int curr_index_;
};
// saturate torque change
inline void saturateTorqueRate(Vector7d& out, const Vector7d& tau_J_d,
                               const double delta_tau_max)
{
  for (size_t i = 0; i < 7; i++)
  {
    double difference = out(i) - tau_J_d(i);
    out(i) = tau_J_d(i) +
             std::max(std::min(difference, delta_tau_max), -delta_tau_max);
  }
}

inline void toggleBool(bool& input)
{
  if (input)
  {
    input = false;
  }
  else
    input = true;
}

inline Eigen::MatrixXd pseudoInverse(const Eigen::MatrixXd& M,
                                     double damped = 0.0, double rcond = 1e-10)
{
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(
      M, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::JacobiSVD<Eigen::MatrixXd>::SingularValuesType sing_vals_ =
      svd.singularValues();
  Eigen::MatrixXd S_ =
      M;  // copying the dimensions of M_, its content is not needed.
  S_.setZero();
  double max_sing = sing_vals_.maxCoeff();
  double cutoff = rcond * max_sing;

  for (int i = 0; i < sing_vals_.size(); i++)
  {
    if (sing_vals_(i) > cutoff)
      S_(i, i) =
          (sing_vals_(i)) / (sing_vals_(i) * sing_vals_(i) + damped * damped);
    else
      S_(i, i) = 0;
  }
  Eigen::MatrixXd M_pinv;
  M_pinv = Eigen::MatrixXd(svd.matrixV() * S_.transpose() *
                           svd.matrixU().transpose());
  return M_pinv;
}

// simple exponential moving average filter
template <class T>
inline T EMAFilter(const T& signal, const T& target, const double& alpha)
{
  return alpha * signal + (1 - alpha) * target;
}

namespace eigen_utils
{
// https://stackoverflow.com/a/26094708
template <class EigenVector>
inline void mapEigenToStdVector(std::vector<double>& out, const EigenVector& v)
{
  out.resize(v.size());
  EigenVector::Map(&out[0], v.size()) = v;
}

template <class T>
inline bool isApproxToConstant(T vec, double constant, double precision)
{
  if ((vec.array() - constant).matrix().norm() < precision)
  {
    return true;
  }
  return false;
}
}  // namespace eigen_utils

namespace franka_spec
{
const Vector6d CARTESIAN_VELOCITY_LIMIT =
    (Vector6d() << 1.7, 1.7, 1.7, 2.5, 2.5, 2.5).finished();
const Vector6d CARTESIAN_ACCELERATION_LIMIT =
    (Vector6d() << 13, 13, 13, 25, 25, 25).finished();

const Vector7d NEUTRAL_JOINT_CONFIGURATION =
    (Vector7d() << -0.0178, -0.76, 0.0198, -2.342, 0.03, 1.54, 0.75).finished();
const Vector7d JOINT_ACCELERATION_LIMIT =
    (Vector7d() << 15., 7.5, 10., 12.5, 15., 20., 20.).finished();
const Vector7d JOINT_VELOCITY_LIMIT =
    (Vector7d() << 2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61).finished();
const Vector7d MIN_JOINT_POSITION = (Vector7d() << -2.8973, -1.7628, -2.8973,
                                     -3.0718, -2.8973, -0.0175, -2.8973)
                                        .finished();
const Vector7d MAX_JOINT_POSITION =
    (Vector7d() << 2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973)
        .finished();

const Vector7d JOINT_EFFORT_LIMIT =
    (Vector7d() << 87, 87, 87, 87, 12, 12, 12).finished();
}  // namespace franka_spec

namespace force_torque_sensor
{
// the frame in which force torque are measured (relative to end-effector frame)
const Vector3d FLANGE_P_SENSOR = (Vector3d() << 0., 0, 0.05166).finished();
const Quaterniond FLANGE_Q_SENSOR =
    Quaterniond(0.38268343, 0., 0., -0.92387953);

}  // namespace force_torque_sensor

namespace transformation
{
// calculate the relative rotation from current to target, in the base frame
inline Vector3d quaternionDifference(Quaterniond current, Quaterniond target)
{
  if (current.coeffs().dot(target.coeffs()) < 0)
  {
    current.coeffs() << -current.coeffs();
  }
  // relative rotation in base frame
  Quaterniond quat_error(target * current.inverse());
  double w2 = std::sqrt(1 - quat_error.w() * quat_error.w());
  if (w2 < SMALL_NUMBER)
  {
    return Vector3d::Zero();
  }
  // check isNaN rotation
  Eigen::AngleAxisd angleaxis_error(quat_error);
  return angleaxis_error.axis() * angleaxis_error.angle();

  // Quaterniond quat_error(current.inverse() * target);
  // Matrix3d R(current);
  // Vector3d error;
  // error << quat_error.x(), quat_error.y(), quat_error.z();
  // error << R * error;
  // return error;
}
// transform spatial vectors (twist, wrench) to another frame
inline Vector6d transformSpatial(const Vector6d& vecA, const Quaterniond B_q_A)
{
  Vector6d vecB;
  vecB.head(3) = B_q_A * vecA.head(3);
  vecB.tail(3) = B_q_A * vecA.tail(3);
  return vecB;
}

// similarity transform A' = R*A*R^T
inline Matrix3d similarityTransform(const Matrix3d& mat,
                                    const Quaterniond& quat)
{
  return quat * mat * quat.inverse();
}

// approximation of quaternion integration if dt is small
inline void integrateOrientation(Quaterniond& quat, const Vector3d& vel,
                                 const double dt)
{
  Vector3d dRot = vel * dt;
  double angle = dRot.norm();
  if (angle < SMALL_NUMBER)
  {
    return;
  }
  else
  {
    Vector3d axis = dRot / angle;
    AngleAxisd angle_axis(angle, axis);
    quat = angle_axis * quat;
  }
}

// transform coordinate of a point p1 expressed in Frame 1 to Frame 2
//  T12: transformation from frame 1 to 2
inline void transformPose(Vector3d& p2, Quaterniond& q2, const Vector3d& p1,
                          const Quaterniond& q1, const Vector3d& p21,
                          const Quaterniond& q21)
{
  p2 = q21 * p1 + p21;
  q2 = q21 * q1;
}

// transform wrench at point 1 to wrench at point 2
inline Vector6d transform_wrench(const Vector6d& f1, const Vector3d& p21,
                                 const Quaterniond& q21)
{
  // force
  Vector6d f2;
  f2.head(3) = q21 * f1.head(3);
  // torque
  Vector3d f2_3 = f2.head(3);
  f2.tail(3) = q21 * f1.tail(3) + p21.cross(f2_3);
  return f2;
}
}  // namespace transformation