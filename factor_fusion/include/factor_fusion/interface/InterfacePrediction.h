#ifndef INTERFACE_PREDICTION_H
#define INTERFACE_PREDICTION_H

#include <Eigen/Eigen>

namespace factor_fusion {

struct InterfacePrediction {
  InterfacePrediction(const Eigen::Matrix4d& T_Ik_Ikm1_, const Eigen::Matrix4d& T_O_Ik_, const Eigen::Vector3d& I_v_W_I_,
                      const Eigen::Vector3d& I_w_W_I_, const Eigen::MatrixXd CovX_,const Eigen::MatrixXd CovV_,const Eigen::Vector3d& AccBias_,const Eigen::Vector3d& GyroBias_)
      :T_Ik_Ikm1(T_Ik_Ikm1_) , T_O_Ik(T_O_Ik_), I_v_W_I(I_v_W_I_), I_w_W_I(I_w_W_I_), CovX(CovX_),CovV(CovV_), AccBias(AccBias_), GyroBias(GyroBias_) {}

  const Eigen::Matrix4d T_Ik_Ikm1;
  const Eigen::Matrix4d T_O_Ik;
  const Eigen::Vector3d I_v_W_I;
  const Eigen::Vector3d I_w_W_I;
  const Eigen::MatrixXd CovX;
  const Eigen::MatrixXd CovV;
  const Eigen::Vector3d AccBias;
  const Eigen::Vector3d GyroBias;
};

}  // namespace factor_fusion
#endif  // INTERFACE_PREDICTION_H
