#pragma once
// #include <cmath>
// #include <array>
#include "common.h"

class ExcitationTrajectory
{
 public:
  ExcitationTrajectory()
  {
    length_ = 5;
    initialize();
  }
  ExcitationTrajectory(const double &length)
  {
    length_ = length;
    initialize();
  }

  void update(std::array<double, 7> &qd_out, std::array<double, 7> &dqd_out, const double &dt){
    elapsed_time_ += dt;
    if (elapsed_time_<=length_){
      for (size_t j=0;j<7;++j){
        qd_out[j] = q0_(j);
        dqd_out[j] = 0; 
      }
    for (size_t i=0;i<5;++i){
      for (size_t j=0;j<7;++j){
        double freq = (i+1)*omega_;
        qd_out[j] +=A_(i,j)*std::sin(freq*elapsed_time_)/freq-B_(i,j)*std::cos(freq*elapsed_time_)/freq;
        // dqd_out[j]+=A_(i,j)*std::cos(freq*elapsed_time_)+B_(i,j)*std::sin(freq*elapsed_time_);
      }
    }
    }
  }

 private:
  double length_;  // excitation time
  double elapsed_time_;

  Eigen::Matrix<double, 5, 7> A_;
  Eigen::Matrix<double, 5, 7> B_;
  Vector7d q0_;
  double omega_;

  void initialize()
  {
    A_ << -0.2031, -0.0699, 0.3076, 0.1269, -0.2773, 0.2100, -0.2273, 
          0.1295, -0.5380, 0.5864, -0.0253, -0.0857, -0.1194, -0.5636, 
          -0.0090, -0.2015, -0.4813, -0.2405, 0.4810, -0.0950, -0.2099,
          0.2319, -0.5535, -0.1228, 0.2178, 0.5311, -0.0964, 0.5725,
          -0.7598, 0.2352, -0.5273, 0.6984, -0.1639, -0.0399, -0.3748;

    B_ << -0.1136, -0.2437, 0.3898, 0.0401, 0.5491, 0.0692, 0.2023,
          0.6600, 0.1820, -0.0268, -0.1503, 0.1046, -0.6946, -0.2570,
          -0.1858, -0.2390, 0.0179, 0.2359, 0.0407, -0.4442, -0.5010,
          0.1867, -0.2647, 0.4767, -0.2022, -0.0432, -0.5749, 0.0774,
          0.2357, 0.4252, 0.2726, 0.3693, 0.2448, -0.0698, -0.4833;
    q0_ << -0.5850, -0.1744, -0.3373, -1.8767, -1.0631, 1.7917, -0.7284;
    omega_ = 0.15*M_PI;
    elapsed_time_ = 0.;        
  }
};