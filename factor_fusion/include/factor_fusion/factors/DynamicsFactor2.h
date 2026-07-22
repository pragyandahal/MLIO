/*
Copyright 2023 by Pragyan Dahal, Mobility Lab, Polimi.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.

+ Vehicle Dyanmics Factor with the state represneted as (beta, omegaz) only. 
The input are the longitudional velocity(vx_) and steering angle(delta_)

*/

#ifndef factor_fusion_YAWRATE_FACTOR_H
#define factor_fusion_YAWRATE_FACTOR_H

#include <string>

#include <gtsam/base/OptionalJacobian.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Key.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <boost/none.hpp>
#include <boost/shared_ptr.hpp>
#include <boost/optional.hpp>

#include <factor_fusion/vehicle/vehicle.h>

namespace factor_fusion::factors {

// ========= Factor definitions   =============

/// ==== DynamicsFactor2 ====+

class DynamicsFactor2 : public gtsam::NoiseModelFactor2<gtsam::Vector2, gtsam::Vector2>
{  
private:

  using This = DynamicsFactor2;
  typedef gtsam::NoiseModelFactor2<gtsam::Vector2, gtsam::Vector2> Base;

  factor_fusion::Vehicle teinvein { 740, 1.765, 0.7918, 0.9732, 1.35, 1.56, 0.85, 3.016+1, 0.5, 1.8,
                            635.4, 0.3, 27673., 38738., 0.020, 0.8,
                            9, 10*M_PI/180, 20*M_PI/180, 0.9, 3.0, 4/3.6,
                            0, 0, 0.03, 0.1, 0.5,
                            50., 1e-2, 0};
  

   public:
    double dt_;    //!< Timestep [s]
    double delta_; //!< Steering angle
    double ay_;
    double vx_;
    double wz_;
    using shared_ptr = boost::shared_ptr<This>;

    
    /** default constructor - only use for serialization */
    DynamicsFactor2() = default;

    /** Constructor */
    DynamicsFactor2(double dt, double delta,double vx,double ay,double wz, gtsam::Key Di, gtsam::Key Dj,
                 const gtsam::SharedNoiseModel& noiseModel)
      : dt_(dt),delta_(delta),vx_(vx),ay_(ay),wz_(wz), Base(noiseModel, Di, Dj)
    {
        
    }

    virtual ~DynamicsFactor2() override {}

    virtual void print(
        const std::string& s, const gtsam::KeyFormatter& keyFormatter =
                                  gtsam::DefaultKeyFormatter) const override
    {
        std::cout << s << "FactorRate(" << keyFormatter(key1()) << ","
                  << keyFormatter(key2()) << ")"
                  << "\n";
        noiseModel_->print("  noise model: ");
    }


    /** equals */
    virtual bool equals(
        const gtsam::NonlinearFactor& expected,
        double                        tol = 1e-9) const override
    {
        const This* e = dynamic_cast<const This*>(&expected);
        return e != nullptr && Base::equals(*e, tol);
    }

    gtsam::Vector evaluateError(const gtsam::Vector2& state_km1,const gtsam::Vector2& state_k,
                                boost::optional<gtsam::Matrix&> H_state_km1 = boost::none, boost::optional<gtsam::Matrix&> H_state_k = boost::none) const
    {   
        // Compute the actual rate of change of yaw from the measurement and the bias. These are IMU measurements
         
        
        double beta_k = state_k(0);
        double omega_k = state_k(1);

        
        double beta_km1 = state_km1(0);
        double omega_km1 = state_km1(1); 

        const auto& tv = teinvein;
        double a = tv.Cf + tv.Cr;
        double b = tv.Cf*tv.lf - tv.Cr*tv.lr;
        double c = tv.Cf*pow(tv.lf,2) + tv.Cr*pow(tv.lr,2);

        // error:
        gtsam::Vector err(4);
        
        err[0] =  beta_k - beta_km1 - (dt_/tv.m)*(-a*beta_km1/vx_-(b/pow(vx_,2) + tv.m)*omega_km1 + tv.Cf*delta_/vx_);
        err[1] =  omega_k - omega_km1 - (dt_/tv.Iz)*(-b*beta_km1-c*omega_km1/vx_+tv.Cf*tv.lf*delta_);
        err[2] =  ay_ + a*beta_k/tv.m + b*omega_k/(tv.m*vx_) - tv.Cf*delta_/tv.m;
        err[3] =  wz_- omega_k;

        std::cout<<"Error :: beta_k,omega_k,ay,wz :: " << err.transpose()<< std::endl;


        //Compute the Jacobians analytically
        if (H_state_k)
        {   
            *H_state_k = gtsam::Matrix::Zero(4, 2);
            (*H_state_k)(0,0) = 1;
            (*H_state_k)(1,1) = 1;
            (*H_state_k)(2,0) = a/tv.m;
            (*H_state_k)(2,1) = b/(tv.m*vx_);
            (*H_state_k)(3,1) = -1;

        }

        if (H_state_km1){
            *H_state_km1 = gtsam::Matrix::Zero(4, 2);
            (*H_state_km1)(0,0) = -(1-dt_*a/(tv.m*vx_));
            (*H_state_km1)(0,1) = dt_*(b/(tv.m*pow(vx_,2)+1));
            (*H_state_km1)(1,0) = (dt_*b)/tv.Iz ;
            (*H_state_km1)(1,1) = -(1-(dt_*c)/(tv.Iz*vx_));
    
        }
       return err;
    }
    
};

}  // namespace factor_fusion

#endif  // factor_fusion_HEADING_FACTOR_H