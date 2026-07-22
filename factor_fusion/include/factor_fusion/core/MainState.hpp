/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef FACTOR_STATE_HPP
#define FACTOR_STATE_HPP

// C++
#include <mutex>

// GTSAM
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/NavState.h>

namespace factor_fusion {

// Class defining Robot State
class State {
 private:
  gtsam::Key key_ = 0;                    // key
  double ts_ = 0.0;                       // timestamp
  gtsam::NavState navState_;              // pose, velocity
  gtsam::imuBias::ConstantBias imuBias_;  // imu bias
  std::mutex stateMutex_;
  gtsam::Matrix CovX_;
  gtsam::Matrix CovV_;
  gtsam::Matrix CovB_;



 public:
  State(){};   // Constructor
  ~State(){};  // Destructor

  // Getters
  const auto get_key() const { return key_; }
  const auto get_time() const { return ts_; }
  const auto& get_State() const { return navState_; }
  const auto& get_imuBias() const { return imuBias_; }
  const auto& get_CovarianceX() const { return CovX_; }
  const auto& get_CovarianceV() const { return CovV_; }
  const auto& get_CovarianceB() const { return CovB_; }



  // Update state Graph Key and Timestamp
  void updateKeyAndTimestamp(const gtsam::Key key, const double ts) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    key_ = key;
    ts_ = ts;
  }

  // Update state Graph Key, Timestamp and NavState(Pose+Velocity)
  void updateNavState(const gtsam::Key key, const double ts, const gtsam::NavState& navState) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    key_ = key;
    ts_ = ts;
    navState_ = navState;
  }

  // Update state Graph Key, Timestamp and IMU Bias estimate
  void updateImuBias(const gtsam::Key key, const double ts, const gtsam::imuBias::ConstantBias& imuBias) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    key_ = key;
    ts_ = ts;
    imuBias_ = imuBias;
  }

  // Update the Covariance of the State (X only)
  void updateCovariance(const gtsam::Key key, const double ts, const gtsam::Matrix& CovX,const gtsam::Matrix& CovV,const gtsam::Matrix& CovB) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    key_ = key;
    ts_ = ts;
    CovX_ = CovX;
    CovV_ = CovV;
    CovB_ = CovB;
  }

  // Update state Graph Key, Timestamp, NavState(Pose+Velocity) Covariance on X and IMU Bias estimate
  void updateNavStateAndBias(const gtsam::Key key, const double ts, const gtsam::NavState& navState,
                             const gtsam::imuBias::ConstantBias& imuBias,const gtsam::Matrix CovX,const gtsam::Matrix CovV,const gtsam::Matrix CovB) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    key_ = key;
    ts_ = ts;
    navState_ = navState;
    imuBias_ = imuBias;
    CovX_ = CovX;
    CovV_ = CovV;
    CovB_ = CovB;
  }

  // Overload assignment operator      It allows you to assign one instance of the "State" class to another instance while maintaining the values of its member variables.
  State& operator=(State& other) {
    this->key_ = other.key_;
    this->ts_ = other.ts_;
    this->navState_ = other.navState_;
    this->imuBias_ = other.imuBias_;
    this->CovX_ = other.CovX_;
    this->CovV_ = other.CovV_;
    this->CovB_ = other.CovB_;

    return *this;
  }
};

}  // namespace factor_fusion

#endif  // FACTOR_STATE_HPP