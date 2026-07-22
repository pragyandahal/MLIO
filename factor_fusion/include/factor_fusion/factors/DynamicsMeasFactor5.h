/*
Copyright 2023 by Pragyan Dahal, Mobility Lab, Polimi.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.

+ Vehicle Dyanmics Factor with the state represneted as (beta, omegaz) only. 
The input are the longitudional velocity(vx_) and steering angle(delta_)

*/

#ifndef factor_fusion_DFM5
#define factor_fusion_DFM5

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

/// ==== DynamicsMeasFactor5 ====+

class DynamicsMeasFactor5 : public gtsam::NoiseModelFactor1<gtsam::Vector5>
{  
private:

  using This = DynamicsMeasFactor5;
  typedef gtsam::NoiseModelFactor1<gtsam::Vector5> Base;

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
    DynamicsMeasFactor5() = default;

    /** Constructor */
    DynamicsMeasFactor5(double dt, double delta,double vx,double ay,double wz, gtsam::Key Di,
                 const gtsam::SharedNoiseModel& noiseModel)
      : dt_(dt),delta_(delta),vx_(vx),ay_(ay),wz_(wz), Base(noiseModel, Di)
    {
        
    }

    virtual ~DynamicsMeasFactor5() override {}

    virtual void print(
        const std::string& s, const gtsam::KeyFormatter& keyFormatter =
                                  gtsam::DefaultKeyFormatter) const override
    {
        std::cout << s << "FactorRate(" << keyFormatter(key()) << "," << ")"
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

    gtsam::Vector evaluateError(const gtsam::Vector5& state_k,
                                boost::optional<gtsam::Matrix&> H_state_k = boost::none) const
    {   
        // Compute the actual rate of change of yaw from the measurement and the bias. These are IMU measurements
         
        
        double vx_k = state_k(0);
        double beta_k = state_k(1);
        double omega_k = state_k(2);
        double Fyf_k = state_k(3);
        double Fyr_k = state_k(4);
        
        const auto& tv = teinvein;
        

        // error:
        gtsam::Vector err(3);
        
        err[0] =  vx_k -    vx_;
        err[1] =  omega_k - wz_;
        err[2] =  (1/tv.m) * (Fyf_k * cos(delta_) - Fyr_k) - ay_;

        // std::cout<<"Errors Meas Factor:: " << err.transpose()<< std::endl;


        //Compute the Jacobians analytically
        if (H_state_k)
        {   
            *H_state_k = gtsam::Matrix::Zero(3,5);
            (*H_state_k)(0,0) = 1;
            (*H_state_k)(1,2) = 1;
            (*H_state_k)(2,3) = (1/tv.m) * (cos(delta_));
            (*H_state_k)(2,4) = -(1/tv.m);
        }

        
       return err;
    }
    
};

}  // namespace factor_fusion

#endif  // factor_fusion_HEADING_FACTOR_H