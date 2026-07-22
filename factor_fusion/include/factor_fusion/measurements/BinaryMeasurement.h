/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef factor_fusion_DELTAMEASUREMENT_H
#define factor_fusion_DELTAMEASUREMENT_H

#include "Measurement.h"

namespace factor_fusion {

struct BinaryMeasurement : public Measurement {
 public:
  BinaryMeasurement(const std::string& measurementName, const std::string& frameName, const int measurementRate, const double timeKm1,
                    const double timeK)
      : Measurement(measurementName, frameName, measurementRate, timeK), timeKm1_(timeKm1) {}

  virtual MeasurementType measurementType() override { return measurementType_; }

 protected:
  MeasurementType measurementType_ = MeasurementType::Binary;
  double timeKm1_;
};

}  // namespace factor_fusion

#endif  // factor_fusion_DELTAMEASUREMENT_H
