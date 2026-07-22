/*
Copyright 2023 by Pragyan Dahal Mobility Lab Polimi, Politecnico Di Milano.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef GnssUtils_H
#define GnssUtils_H

#pragma once

#include <Eigen/Dense>
#include <iostream>
#include <factor_fusion/utils/color.h>

namespace factor_fusion {

class GnssUtils {
 public:
  GnssUtils();
  virtual ~GnssUtils() = default;

  double computeYaw(const Eigen::Vector3d& gnssPos1, const Eigen::Vector3d& gnssPos2);
  double computePitch(const Eigen::Vector3d& gnssPos1, const Eigen::Vector3d& gnssPos2);
  

private:
  double computeYawFromHeadingVector_(const Eigen::Vector3d& headingVector);
  double computePitchFromHeadingVector_(const Eigen::Vector3d& headingVector);
  Eigen::Vector3d computeHeading_(const Eigen::Vector3d& gnssPos1, const Eigen::Vector3d& gnssPos2);

};
}  // namespace factor_fusion

#endif  // GnssUtils_H
