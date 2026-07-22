/*
Copyright 2023 by Pragyan Dahal, Mobility Lab Polimi, Politecnico Di Milano.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#include "factor_fusion/gnss/UseGnss.h"

namespace factor_fusion {

UseGnss::UseGnss() {
  
}

int UseGnss::which_gnss (std::shared_ptr<FactorConfig> factorConfigPtr_,const Eigen::Vector3d&  W_t_W_frameF, const Eigen::Vector3d& W_t_W_frame_km1F,
                        const Eigen::Vector3d& estCovarianceXYZF,const Eigen::Vector3d& W_t_W_frameR, const Eigen::Vector3d& W_t_W_frame_km1R,
                        const Eigen::Vector3d& estCovarianceXYZR,const Eigen::Vector3d& W_t_I_state)
{


  // Read covariance for GNSS
  bool gnssCovarianceViolatedFlagF = estCovarianceXYZF(0) > factorConfigPtr_->gnssCovarianceViolatedThreshold ||
                                    estCovarianceXYZF(1) > factorConfigPtr_->gnssCovarianceViolatedThreshold ||
                                    estCovarianceXYZF(2) > factorConfigPtr_->gnssCovarianceViolatedThreshold;
  bool gnssCovarianceViolatedFlagR = estCovarianceXYZR(0) > factorConfigPtr_->gnssCovarianceViolatedThreshold ||
                                    estCovarianceXYZR(1) > factorConfigPtr_->gnssCovarianceViolatedThreshold ||
                                    estCovarianceXYZR(2) > factorConfigPtr_->gnssCovarianceViolatedThreshold;

  // Added By Pragyan------
  
  //-----------------------

  // Check for the Relative Accuracy of the GNSS positions, these geometric constraints are know and only when satisfoed both GNSS can be seen as accurate
  double gnss_dist = (W_t_W_frameR - W_t_W_frameF).norm();
  double gnss_height_dist = (W_t_W_frameR(2) - W_t_W_frameF(2));

  Eigen::Vector3d jumpingDistanceF = (W_t_W_frame_km1F - W_t_W_frameF);
  bool Fgnss_jumping = false;
  Eigen::Vector3d jumpingDistanceR = (W_t_W_frame_km1R - W_t_W_frameR);

  std::cout << YELLOW << "UseGnss" << GREEN << "Jumping Distances :: " <<jumpingDistanceF.transpose()<<", "<<jumpingDistanceR.transpose()<< RESET << std::endl;
  bool Rgnss_jumping = false;
  if (abs(jumpingDistanceF(0))>factorConfigPtr_->gnssOutlierThresold ||
      abs(jumpingDistanceF(1))>factorConfigPtr_->gnssOutlierThresold ||
      abs(jumpingDistanceF(2))>factorConfigPtr_->gnssOutlierThresold/3)
      {Fgnss_jumping = true;}
      

  if (abs(jumpingDistanceR(0))>factorConfigPtr_->gnssOutlierThresold ||
      abs(jumpingDistanceR(1))>factorConfigPtr_->gnssOutlierThresold ||
      abs(jumpingDistanceR(2))>factorConfigPtr_->gnssOutlierThresold/3)
      {Rgnss_jumping = true;}

  
  
  if (!Rgnss_jumping) {  // gnssOutlierThreshold_) {
    ++gnssRNotJumpingCounter_;
    if (gnssRNotJumpingCounter_ == factorConfigPtr_->gnssRequiredNumNotJumped) {
      std::cout << YELLOW << "UseGnss" << GREEN << " Rear Gnss was not jumping recently. Jumping counter valid again." << RESET
                << std::endl;
    }
  } else {
    if (gnssRNotJumpingCounter_ >= factorConfigPtr_->gnssRequiredNumNotJumped) {
      std::cout << YELLOW << "UseGnss" << RED << " Rear Gnss was jumping: Distance is " << jumpingDistanceR.norm() << "m, larger than allowed "
                << 1.0  // gnssOutlierThreshold_
                << "m.  Reset outlier counter." << RESET << std::endl;
    }
    gnssRNotJumpingCounter_ = 0;
  }

  if (!Fgnss_jumping) {  // gnssOutlierThreshold_) {
    ++gnssFNotJumpingCounter_;
    if (gnssFNotJumpingCounter_ == factorConfigPtr_->gnssRequiredNumNotJumped) {
      std::cout << YELLOW << "UseGnss" << GREEN << " Front Gnss was not jumping recently. Jumping counter valid again." << RESET
                << std::endl;
    }
  } else {
    if (gnssFNotJumpingCounter_ >= factorConfigPtr_->gnssRequiredNumNotJumped) {
      std::cout << YELLOW << "UseGnss" << RED << " Front Gnss was jumping: Distance is " << jumpingDistanceF.norm() << "m, larger than allowed "
                << 1.0  // gnssOutlierThreshold_
                << "m.  Reset outlier counter." << RESET << std::endl;
    }
    gnssFNotJumpingCounter_ = 0;
  }

  std::cout << YELLOW << "UseGnss" << GREEN << " GNSS Not jumping counter :: " <<gnssFNotJumpingCounter_<<", "<<gnssRNotJumpingCounter_<< RESET << std::endl;

  bool gnss_both_working = false;
  // Case for Both GNSS to be seen as Accurate
  if (gnss_dist<5  && !gnssCovarianceViolatedFlagF && !gnssCovarianceViolatedFlagR && 
                                                gnssFNotJumpingCounter_>=factorConfigPtr_->gnssRequiredNumNotJumped && gnssRNotJumpingCounter_>=factorConfigPtr_->gnssRequiredNumNotJumped){
    gnss_both_working = true;
    gnssFailureCounter  = 0;

    std::cout << YELLOW << "UseGnss" << GREEN << " Both GNSS Measurement Added to the Graph"<< RESET << std::endl;
    gnssUsed = true;
    chosen_case = 1;
  }
  // If both GNSS are not working, check if anyone of them have 
  else if (!gnssCovarianceViolatedFlagF && gnssFNotJumpingCounter_>=factorConfigPtr_->gnssRequiredNumNotJumped && !gnss_both_working){
    
    std::cout << YELLOW << "UseGnss" << GREEN << " Only Front GNSS Measurement Added to the Graph"<< RESET << std::endl;
    gnssUsed = true;
    gnssFailureCounter  = 0;
    chosen_case = 2;
  
  }
  else if (!gnssCovarianceViolatedFlagR && gnssRNotJumpingCounter_>=factorConfigPtr_->gnssRequiredNumNotJumped && !gnss_both_working){
    std::cout << YELLOW << "UseGnss" << GREEN << " Only Rear GNSS Measurement Added to the Graph"<< RESET << std::endl;
    gnssUsed = true;
    gnssFailureCounter = 0;
    chosen_case = 3;
  }
  else{
    
    gnssUsed = false;
    chosen_case = 4;
    ++gnssFailureCounter;
     std::cout << YELLOW << "UseGnss" << RED << "--Both GNSS not added-- "<< "Failure Counter :: "<<gnssFailureCounter<< RESET << std::endl;
    
  }
  return chosen_case;
  }

// -------------------------For Single GNSS Use Case---------------------------------------------------------------------------------------------

bool UseGnss::use_gnss(std::shared_ptr<FactorConfig> factorConfigPtr_,const Eigen::Vector3d&  W_t_W_frame, const Eigen::Vector3d& W_t_W_frame_km1,
                                              const Eigen::Vector3d& estCovarianceXYZ,const Eigen::Vector3d& W_t_I_state)
{
    // Read covariance for GNSS
  bool gnssCovarianceViolatedFlag = estCovarianceXYZ(0) > factorConfigPtr_->gnssCovarianceViolatedThreshold*5 ||                // 5,5,1 for regular application, 20,20,50 for Merc
                                    estCovarianceXYZ(1) > factorConfigPtr_->gnssCovarianceViolatedThreshold*5 ||
                                    estCovarianceXYZ(2) > factorConfigPtr_->gnssCovarianceViolatedThreshold*5;

  bool gnss_jumping = false;
  Eigen::Vector3d jumpingDistance = (W_t_W_frame_km1 - W_t_W_frame);
  
  if (abs(jumpingDistance(0))>factorConfigPtr_->gnssOutlierThresold*3 ||
      abs(jumpingDistance(1))>factorConfigPtr_->gnssOutlierThresold*3 ||
      abs(jumpingDistance(2))>factorConfigPtr_->gnssOutlierThresold)
      {gnss_jumping = true;}

  if (!gnss_jumping) {  // gnssOutlierThreshold_) {
    ++gnssFNotJumpingCounter_;
    if (gnssFNotJumpingCounter_ == factorConfigPtr_->gnssRequiredNumNotJumped) {
      std::cout << YELLOW << "UseGnss" << GREEN << " Front Gnss was not jumping recently. Jumping counter valid again." << RESET
                << std::endl;
    }
  } else {
    if (gnssFNotJumpingCounter_ >= factorConfigPtr_->gnssRequiredNumNotJumped) {
      std::cout << YELLOW << "UseGnss" << RED << " Front Gnss was jumping: Distance is " << jumpingDistance.norm() << "m, larger than allowed "
                << 1.0  // gnssOutlierThreshold_
                << "m.  Reset outlier counter." << RESET << std::endl;
    }
    gnssFNotJumpingCounter_ = 0;
  }


  // Check for the GNSS Values
  bool amplitudefine;
  // Set the threshold value
  double threshold = 2500;

  // Compute the absolute values of the vector
  Eigen::Vector3d absVec = W_t_W_frame.cwiseAbs();

  // Check if any element is greater than the threshold
  bool isAnyGreater = (absVec.maxCoeff() > threshold);
  (isAnyGreater) ? amplitudefine = false: amplitudefine = true;
  
  // if (gnssCovarianceViolatedFlag){
  //   std::cout << YELLOW << "UseGnss" << BLUE << " Front GNSS Covariance Value too big" << std::endl;
  //   gnssCovarianceViolatedFlagF_ = true;
  // }
  // if (gnssCovarianceViolatedFlagF_){
  //   std::cout << YELLOW << "UseGnss" << RED << " Global GNSS flag ON for Front GNSS, Front GNSS not used" << std::endl;
  // }

  if (!gnssCovarianceViolatedFlag && amplitudefine){
    gnssUsed = true;
    gnssFailureCounter  = 0;
    std::cout << YELLOW << "UseGnss" << GREEN << "--GNSS Good to add --"<<"Failure Counter :: "<<gnssFailureCounter << RESET<< std::endl;
  }
  else 
  {
    gnssUsed = false;
    ++gnssFailureCounter;
    std::cout << YELLOW << "UseGnss" << RED << "--GNSS Not Great to add-- "<<"Failure Counter :: "<<gnssFailureCounter<< RESET << std::endl;
  }
  return gnssUsed;
}
}

