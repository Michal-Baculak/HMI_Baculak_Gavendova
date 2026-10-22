#pragma once
class Controller
{
private:
    double lin_vel_acc_ = 0;
    double ang_vel_acc_ = 0;
    double lin_vel_SP_ = 0;
    double ang_vel_SP_ = 0;
    double lin_vel_min_, lin_vel_max_, ang_vel_min_, ang_vel_max_, a_max_, e_max_;

public:
    void setLinVel(double vel);
    void setAngVel(double vel);
    void update(double dt);
    void resetVelocity(double linear, double angular);
    void init(double lin_vel_min,
              double lin_vel_max,
              double ang_vel_min,
              double ang_vel_max,
              double a_max,
              double e_max);
    void setLimits(double lin_vel_min, double lin_vel_max,
                   double ang_vel_min, double ang_vel_max,
                   double a_max, double e_max);
    double getCmdVel() { return lin_vel_acc_; }
    double getCmdAngVel() { return ang_vel_acc_; }
};
