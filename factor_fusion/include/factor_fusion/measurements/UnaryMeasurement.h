/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef factor_fusion_UNARYMEASUREMENT_H
#define factor_fusion_UNARYMEASUREMENT_H

#include "Measurement.h"

namespace factor_fusion {

struct UnaryMeasurement : public Measurement {
 public:
  UnaryMeasurement(const std::string& measurementName, const std::string& frameName, const int measurementRate, const double timeStamp)
      : Measurement(measurementName, frameName, measurementRate, timeStamp) {}

  virtual MeasurementType measurementType() override { return measurementType_; }

 protected:
  MeasurementType measurementType_ = MeasurementType::Unary;
};

}  // namespace factor_fusion

#endif  // factor_fusion_UNARYMEASUREMENT_H
