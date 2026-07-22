/*
Copyright 2023 by Pragyan Dahal, Mobility Lab, Polimi.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.

+ Vehicle Dyanmics Factor with the state represneted as (beta, omegaz) only. 
The input are the longitudional velocity(vx_) and steering angle(delta_)

*/

#ifndef factor_fusion_DFB5
#define factor_fusion_DFB5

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

/// ==== DynamicsBetweenFactor5 ====+

class DynamicsBetweenFactor5 : public gtsam::NoiseModelFactor2<gtsam::Vector5, gtsam::Vector5>
{  
private:

  using This = DynamicsBetweenFactor5;
  typedef gtsam::NoiseModelFactor2<gtsam::Vector5, gtsam::Vector5> Base;

  factor_fusion::Vehicle teinvein { 740, 1.765, 0.7918, 0.9732, 1.35, 1.56, 0.85, 3.016+1, 0.5, 1.8,
                            635.4, 0.3, 27673., 38738., 0.020, 0.8,
                            9, 10*M_PI/180, 20*M_PI/180, 0.9, 3.0, 4/3.6,
                            0, 0, 0.03, 0.1, 0.5,
                            50., 1e-2, 0};
  

   public:
    double dt_;    //!< Timestep [s]
    double delta_; //!< Steering angle
    double ax_;
    double vx_;
    double wz_;
    using shared_ptr = boost::shared_ptr<This>;

    
    /** default constructor - only use for serialization */
    DynamicsBetweenFactor5() = default;

    /** Constructor */
    DynamicsBetweenFactor5(double dt, double delta,double vx,double ax,double wz, gtsam::Key Di, gtsam::Key Dj,
                 const gtsam::SharedNoiseModel& noiseModel)
      : dt_(dt),delta_(delta),vx_(vx),ax_(ax),wz_(wz), Base(noiseModel, Di, Dj)
    {
        
    }

    virtual ~DynamicsBetweenFactor5() override {}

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

    gtsam::Vector evaluateError(const gtsam::Vector5& state_km1,const gtsam::Vector5& state_k,
                                boost::optional<gtsam::Matrix&> H_state_km1 = boost::none, boost::optional<gtsam::Matrix&> H_state_k = boost::none) const
    {   
        // Compute the actual rate of change of yaw from the measurement and the bias. These are IMU measurements
         
        
        double vx_k = state_k(0);
        double beta_k = state_k(1);
        double omega_k = state_k(2);
        double Fyf_k = state_k(3);
        double Fyr_k = state_k(4);
        
        double vx_km1 = state_km1(0);
        double beta_km1 = state_km1(1);
        double omega_km1 = state_km1(2);
        double Fyf_km1 = state_km1(3);
        double Fyr_km1 = state_km1(4);

        const auto& tv = teinvein;
        double Fxf;
        
        (ax_>0) ? Fxf = tv.m*ax_: Fxf = tv.m*ax_*0.6;


        // WE have to make sure that the vx_k and vx_km1 are bigger than certain values


        // std::cout<<"State_k :: " << vx_k <<", "<<beta_k<<", "<<omega_k<<", "<<Fyf_k<<", "<<Fyr_k<< std::endl;
        // std::cout<<"State_km1 :: " << vx_km1 <<", "<<beta_km1<<", "<<omega_km1<<", "<<Fyf_km1<<", "<<Fyr_km1<< std::endl;
        
        // std::cout<<"dt :: " << dt_<< std::endl;
        // std::cout<<"ax :: " << ax_<< std::endl;
        // std::cout<<"tv.m :: " << tv.m<< std::endl;

        // error:
        gtsam::Vector err(5);
        
        err[0] =  vx_k -    vx_km1 -    ax_*dt_;
        err[1] =  beta_k -  beta_km1 -  ((1/(tv.m*vx_km1)) * (Fyf_km1*cos(delta_) +Fxf*sin(delta_) + Fyr_km1 ) - (beta_km1*ax_)/vx_km1 - omega_km1) * dt_;
        err[2] =  omega_k - omega_km1 - (1/tv.J)*((Fyf_km1*cos(delta_) + Fxf*cos(delta_))*tv.lf - Fyr_km1*tv.lr) * dt_ ;
        err[3] =  Fyf_k -   Fyf_km1 -   (vx_km1 /tv.lambda)*(tv.Csigmaf*(tan(delta_) - beta_km1 - omega_km1*(tv.lf/vx_km1)) - Fyf_km1) * dt_;
        err[4] =  Fyr_k -   Fyr_km1 -   (vx_km1 /tv.lambda)*(tv.Csigmar*( - beta_km1 + omega_km1*(tv.lr/vx_km1)) - Fyr_km1) * dt_;

        std::cout<<"Errors :: " << err.transpose()<< std::endl;


        //Compute the Jacobians analytically
        if (H_state_k)
        {   
            *H_state_k = gtsam::Matrix::Zero(5, 5);
            (*H_state_k)(0,0) = 1;
            (*H_state_k)(1,1) = 1;
            (*H_state_k)(2,2) = 1;
            (*H_state_k)(3,3) = 1;
            (*H_state_k)(4,4) = 1;

        }

        if (H_state_km1){
            *H_state_km1 = gtsam::Matrix::Zero(5, 5);
            (*H_state_km1)(0,0) = -1;

            (*H_state_km1)(1,0) =  ((1/(tv.m*(vx_km1*vx_km1)))*(Fyf_km1*cos(delta_) + Fxf*sin(delta_) + Fyr_km1) - (beta_km1*ax_)/(vx_km1*vx_km1)) * dt_;
            (*H_state_km1)(1,1) = -1 + (ax_*dt_)/vx_km1;
            (*H_state_km1)(1,2) =  dt_;
            (*H_state_km1)(1,3) = -(cos(delta_)*dt_)/(tv.m*vx_km1);
            (*H_state_km1)(1,4) = -dt_/(tv.m*vx_km1);

            (*H_state_km1)(2,2) = -dt_;
            (*H_state_km1)(2,3) = -(cos(delta_)*tv.lf*dt_)/tv.J;
            (*H_state_km1)(2,4) = (tv.lr*dt_)/tv.J;

            (*H_state_km1)(3,0) = -(dt_/tv.lambda)*(tv.Csigmaf*(tan(delta_)-beta_km1) - Fyf_km1);
            (*H_state_km1)(3,1) = (vx_km1*tv.Csigmaf*dt_)/tv.lambda;
            (*H_state_km1)(3,2) = (tv.lf*tv.Csigmaf*dt_)/tv.lambda;
            (*H_state_km1)(3,3) = -1 + vx_km1*dt_/tv.lambda;

            (*H_state_km1)(4,0) = -(dt_/tv.lambda)*(tv.Csigmar*(-beta_km1) - Fyr_km1);
            (*H_state_km1)(4,1) = (vx_km1*tv.Csigmar*dt_)/tv.lambda;
            (*H_state_km1)(4,2) = -(tv.lr*tv.Csigmar*dt_)/tv.lambda;
            (*H_state_km1)(4,4) = -1 + vx_km1*dt_/tv.lambda;
        }
       return err;
    }
    
};

}  // namespace factor_fusion

#endif  // factor_fusion_HEADING_FACTOR_H