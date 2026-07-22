/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef DYNA_STATE5_HPP
#define DYNA_STATE5_HPP

// C++
#include <mutex>

// GTSAM
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/NavState.h>

namespace factor_fusion {

// Class defining Robot State
class DynaState5 {
 private:
  gtsam::Key key_ = 0;                    // key
  double ts_ = 0.0;                       // timestamp
  std::mutex dynaStateMutex_;
  gtsam::Vector5 dynaState_;
  gtsam::Matrix Cov_;

 public:
  DynaState5(){};   // Constructor
  ~DynaState5(){};  // Destructor

  // Getters
  const auto get_key() const { return key_; }
  const auto get_time() const { return ts_; }
  const auto& get_dynaState() const { return dynaState_;}
  const auto& get_Covariance() const { return Cov_; }


  // Update state Graph Key and Timestamp
  void updateKeyAndTimestamp(const gtsam::Key key, const double ts) {
    std::lock_guard<std::mutex> lock(dynaStateMutex_);
    key_ = key;
    ts_ = ts;
  }

  // Update state Graph Key, Timestamp and NavState(Pose+Velocity)
  void updateNavState(const gtsam::Key key, const double ts, const gtsam::Vector2& dynaState) {
    std::lock_guard<std::mutex> lock(dynaStateMutex_);
    key_ = key;
    ts_ = ts;
    dynaState_ = dynaState;
  }
  
  // Update the Covariance of the State (X only)
  void updateCovariance(const gtsam::Key key, const double ts, const gtsam::Matrix& Cov) {
    std::lock_guard<std::mutex> lock(dynaStateMutex_);
    key_ = key;
    ts_ = ts;
    Cov_ = Cov;
  }

  // Update state Graph Key, Timestamp, NavState(Pose+Velocity) Covariance on X and IMU Bias estimate
  void updateNavStateAndBias(const gtsam::Key key, const double ts, const gtsam::Vector2& State,
                             const gtsam::Matrix Cov) {
    std::lock_guard<std::mutex> lock(dynaStateMutex_);
    key_ = key;
    ts_ = ts;
    dynaState_ = State;
    Cov_ = Cov;
  }

  // Overload assignment operator      It allows you to assign one instance of the "State" class to another instance while maintaining the values of its member variables.
  DynaState5& operator=(DynaState5& other) {
    this->key_ = other.key_;
    this->ts_ = other.ts_;
    this->dynaState_ = other.dynaState_;
    this->Cov_ = other.Cov_;
    return *this;
  }
};

}  // namespace factor_fusion

#endif  // DYNA_STATE5_HPP