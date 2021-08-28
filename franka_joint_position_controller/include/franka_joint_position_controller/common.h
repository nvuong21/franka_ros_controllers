#pragma once
#include <eigen3/Eigen/Dense>

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector7i = Eigen::Matrix<int, 7, 1>;
using Vector3d = Eigen::Matrix<double, 3, 1>;
using Vector4d = Eigen::Matrix<double, 4, 1>;
using Vector4i = Eigen::Matrix<int, 4, 1>;
using Quaterniond = Eigen::Quaterniond;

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