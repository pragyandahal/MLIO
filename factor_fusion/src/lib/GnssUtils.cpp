/*
Copyright 2023 by Pragyan Dahal Mobility Lab Polimi, Politecnico Di Milano.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */
#include "factor_fusion/gnss/GnssUtils.h"

namespace factor_fusion {


GnssUtils::GnssUtils(){};

double GnssUtils::computeYaw(const Eigen::Vector3d& gnssPosF, const Eigen::Vector3d& gnssPosR) {
    Eigen::Vector3d robotHeading = computeHeading_(gnssPosF, gnssPosR);
    return computeYawFromHeadingVector_(robotHeading);
}

double GnssUtils::computePitch(const Eigen::Vector3d& gnssPosF, const Eigen::Vector3d& gnssPosR) {
    Eigen::Vector3d robotHeading = computeHeading_(gnssPosF, gnssPosR);
    return computePitchFromHeadingVector_(robotHeading);
}

// Private ------------------------------------------------------------------

// Heading is defined as the orthogonal vector pointing from gnssPos2 to gnssPos1, projected to x,y-plane
Eigen::Vector3d GnssUtils::computeHeading_(const Eigen::Vector3d& gnssPosF, const Eigen::Vector3d& gnssPosR) {
  // Compute connecting unity vector
  //Eigen::Vector3d W_t_GnssR_GnssL = (gnssPos1 - gnssPos2).normalized();

  Eigen::Vector3d W_t_GnssF_GnssR = (gnssPosF - gnssPosR);

  // Compute forward pointing vector
  // Eigen::Vector3d zUnityVector = Eigen::Vector3d::UnitZ();
  // Eigen::Vector3d W_t_heading = W_t_GnssR_GnssL.cross(zUnityVector).normalized();

  return W_t_GnssF_GnssR;
}

double GnssUtils::computeYawFromHeadingVector_(const Eigen::Vector3d& headingVector) {
  return atan2(headingVector(1), headingVector(0));
}

double GnssUtils::computePitchFromHeadingVector_(const Eigen::Vector3d& headingVector) {
  return atan2(headingVector(2), headingVector(0));
}

}  // namespace factor_fusion

