/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef factor_fusion_UNARYMEASUREMENT6D_H
#define factor_fusion_UNARYMEASUREMENT6D_H

#include "UnaryMeasurement.h"

namespace factor_fusion {

struct UnaryMeasurement6D : public UnaryMeasurement {
 public:
  UnaryMeasurement6D(const std::string& measurementName, const std::string& frameName, const int measurementRate, const double timeStamp,
                     const Eigen::Matrix4d& measurementPose, const Eigen::Matrix<double, 6, 1>& measurementNoise)
      : UnaryMeasurement(measurementName, frameName, measurementRate, timeStamp),
        measurementPose_(measurementPose),
        measurementNoise_(measurementNoise) {}

  const Eigen::Matrix4d& measurementPose() const { return measurementPose_; }
  const Eigen::Matrix<double, 6, 1>& measurementNoise() const { return measurementNoise_; }

 protected:
  Eigen::Matrix4d measurementPose_;
  Eigen::Matrix<double, 6, 1> measurementNoise_;
};

}  // namespace factor_fusion

#endif  // factor_fusion_UNARYMEASUREMENT_H
