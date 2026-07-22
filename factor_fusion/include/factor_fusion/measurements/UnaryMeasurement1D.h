/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef factor_fusion_UNARYMEASUREMENT1D_H
#define factor_fusion_UNARYMEASUREMENT1D_H

#include "UnaryMeasurement.h"

namespace factor_fusion {

struct UnaryMeasurement1D : public UnaryMeasurement {
 public:
  UnaryMeasurement1D(const std::string& measurementName, const std::string& frameName, const int measurementRate, const double timeStamp,
                     const double measurement, const double measurementNoise)
      : UnaryMeasurement(measurementName, frameName, measurementRate, timeStamp),
        measurement_(measurement),
        measurementNoise_(measurementNoise) {}

  const double& measurementValue() const { return measurement_; }
  const double& measurementNoise() const { return measurementNoise_; }

 protected:
  double measurement_;
  double measurementNoise_;
};

}  // namespace factor_fusion

#endif  // factor_fusion_UNARYMEASUREMENT_H
