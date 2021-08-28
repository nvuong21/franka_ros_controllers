#include <franka_cartesian_controller/utils.h>
#include <gtest/gtest.h>
#include <ros/ros.h>

TEST(UtilTransformation, testQuaternionDifference)
{
  using namespace transformation;

  Vector3d zero_vec = Vector3d::Zero();
  Quaterniond q1(1., 0., 0., 0.);
  Quaterniond q2(1., 0., 0., 0.);

  ASSERT_TRUE(quaternionDifference(q1, q2).isApprox(zero_vec));

  Quaterniond q3(1., 0., 0., 0.);
  Quaterniond q4(0., 1., 0., 0.);

  ASSERT_FALSE(quaternionDifference(q3, q4).isApprox(zero_vec));

}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}