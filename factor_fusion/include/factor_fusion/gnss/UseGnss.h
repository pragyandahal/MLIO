/*
Copyright 2023 by Pragyan Dahal Mobility Lab Polimi, Politecnico Di Milano.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef USEGNSS_H
#define USEGNSS_H

#pragma once

#include <Eigen/Dense>
#include <memory>
#include "factor_fusion/config/FactorConfig.h"
#include <iostream>
#include <factor_fusion/utils/color.h>

namespace factor_fusion {

class UseGnss {
 public:
  UseGnss();
  virtual ~UseGnss() = default;

  int which_gnss(std::shared_ptr<FactorConfig> graphConfigPtr,const Eigen::Vector3d&  W_t_W_frameF, const Eigen::Vector3d& W_t_W_frame_km1F,
                                              const Eigen::Vector3d& estCovarianceXYZF,const Eigen::Vector3d& W_t_W_frameR, const Eigen::Vector3d& W_t_W_frame_km1R,
                                              const Eigen::Vector3d& estCovarianceXYZR,const Eigen::Vector3d& W_t_I_state);
  bool use_gnss(std::shared_ptr<FactorConfig> graphConfigPtr,const Eigen::Vector3d&  W_t_W_frameF, const Eigen::Vector3d& W_t_W_frame_km1F,
                                              const Eigen::Vector3d& estCovarianceXYZF,const Eigen::Vector3d& W_t_I_state);

  /* This function will return 1,2,3,4
  1- Use both GPS sensor
  2- Use front sensor only
  3- Use rear sensor only
  4- GPS sensor not used
  */ 

  int chosen_case;
  int gnssFailureCounter= 0;
  bool gnssUsed;
  
 private:
  bool gnssCovarianceViolatedFlagF_;
  bool gnssCovarianceViolatedFlagR_;

  double gnss_dist_;
  double gnss_height_dist_;
  
  Eigen::Vector3d jumpingDistanceF_;
  Eigen::Vector3d jumpingDistanceR_ ;

  bool Fgnss_jumping_ = false;
  bool Rgnss_jumping_ = false;

  int gnssRNotJumpingCounter_;
  int gnssFNotJumpingCounter_;

  };
}  // namespace factor_fusion

#endif  // GNSS_H
