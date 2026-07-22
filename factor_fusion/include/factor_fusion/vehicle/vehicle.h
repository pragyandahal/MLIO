#ifndef VEHICLE_H
#define VEHICLE_H


#include<cmath>
namespace factor_fusion {
struct Vehicle
{
  float m;     // mass, kg
  float mFront;     // mass, kg
  float mRear;     // mass, kg
  float L;     // Wheelbase, m
  float lf;      // 2 psngrs
  float lr;      // 2 psngrs
  float lfront;    // m, distance CG to CarFront
  float camH;  // Camera height from ground, m
  float camD;  // Camera distance from rear axle center, m
  float D;                               // m, distance between 'first visible ground point if bonnet is invisible' and 'rear wheel contact point'
  float tail;  // m, distance rearAxle to CarBack
  float width;
  float J;
  float Ly;
  float Cf;
  float Cr;
  float Ts;
  float lookAheadTime;
  int N;
  float nx;
  float delta_inc;
  float delta_max;
  float acc_max;
  float brake_max;
  float logitechSpeedTh;

  float R_deflect;
  float R_phi;
  float R_dDel;
  float R_acc;
  float R_vRef;

  float Q_deflect;
  float Q_phi;
  float Q_vRef;

  float gpsFront;
  float gpsRear;

  // For Dynamics Factor Definition
  float Iz;
  float lambda;
  
  float Csigmaf;
  float Csigmar;
  
  float Fxf;
  


  Vehicle(float m, float L, float lf, float lr, float lfront, float camH, float camD, float D, float tail, float width,
      float J, float Ly, float Cf, float Cr, float Ts, float lookAheadTime,
      float nx, float delta_inc, float delta_max, float acc_max, float brake_max, float logitechSpeedTh,
      float R_deflect, float R_phi, float R_dDel, float R_acc, float R_vRef,
      float Q_deflect, float Q_phi, float Q_vRef
      ): m(m), L(L), lf(lf), lr(lr), lfront(lfront), camH(camH), camD(camD), D(D), tail(tail), width(width),
         J(J), Ly(Ly), Cf(Cf), Cr(Cr), Ts(Ts), lookAheadTime(lookAheadTime),
         nx(nx), delta_inc(delta_inc), delta_max(delta_max), acc_max(acc_max), brake_max(brake_max), logitechSpeedTh(logitechSpeedTh),
         R_deflect(R_deflect), R_phi(R_phi), R_dDel(R_dDel), R_acc(R_acc), R_vRef(R_vRef),
         Q_deflect(Q_deflect), Q_phi(Q_phi), Q_vRef(Q_vRef)
      {
        N = lookAheadTime/Ts;
        mFront = m*lr/(lf + lr);
        mRear  = m*lf/(lf + lr);

        gpsFront = lf + 0.48f;
        gpsRear  = lr + 0.12f;
        Iz = J ;
        lambda = 0.3;
        

        Csigmaf = 1.057e5;
        Csigmar = 1.050e5;
        
      }
};
} // namespace factor_fusion

#endif