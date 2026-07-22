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


namespace factor_fusion::factors {

// ========= Factor definitions   =============

/// ==== DynamicsFactorVelocities ====+

class DynamicsFactorVelocities : public gtsam::NoiseModelFactor1<gtsam::Vector3>
{  
private:

  using This = DynamicsFactorVelocities;
  typedef gtsam::NoiseModelFactor1<gtsam::Vector3> Base;

   public:
    double vx_;
    double vy_;
    using shared_ptr = boost::shared_ptr<This>;

    
    /** default constructor - only use for serialization */
    DynamicsFactorVelocities() = default;

    /** Constructor */
    DynamicsFactorVelocities(double vx,double vy, gtsam::Key Di,
                 const gtsam::SharedNoiseModel& noiseModel)
      : vx_(vx),vy_(vy), Base(noiseModel, Di)
    {
        
    }

    virtual ~DynamicsFactorVelocities() override {}

    // virtual void print(
    //     const std::string& s, const gtsam::KeyFormatter& keyFormatter =
    //                               gtsam::DefaultKeyFormatter) const override
    // {
    //     std::cout << s << "FactorRate(" << keyFormatter(key1()) << ","
    //               << keyFormatter(key2()) << ")"
    //               << "\n";
    //     noiseModel_->print("  noise model: ");
    // }


    /** equals */
    virtual bool equals(
        const gtsam::NonlinearFactor& expected,
        double                        tol = 1e-9) const override
    {
        const This* e = dynamic_cast<const This*>(&expected);
        return e != nullptr && Base::equals(*e, tol);
    }

    gtsam::Vector evaluateError(const gtsam::Vector3& velo_k,
                                boost::optional<gtsam::Matrix&> H_velo_k = boost::none) const
    {   
        // Compute the actual rate of change of yaw from the measurement and the bias. These are IMU measurements
         
        // error:
        gtsam::Vector err(2);
        
        err[0] =  velo_k[0] - vx_;
        err[1] =  velo_k[1] - vy_;

        std::cout<<"Error :: beta_k,omega_k,ay,wz :: " << err.transpose()<< std::endl;


        //Compute the Jacobians analytically
        if (H_velo_k)
        {   
            *H_velo_k = gtsam::Matrix::Zero(2, 3);
            (*H_velo_k)(0,0) = 1;
            (*H_velo_k)(1,1) = 1;
        }
       return err;
    }
    
};

}  // namespace factor_fusion

#endif  // factor_fusion_HEADING_FACTOR_H