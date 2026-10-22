#include "controller.hpp"
#include <algorithm>
#include <iostream>

void Controller::setAngVel(double vel)
{
    ang_vel_SP_ = std::min(std::max(vel, ang_vel_min_), ang_vel_max_);
    // std::cout << "ang vel setpoint: " << ang_vel_SP_ << std::endl;
}

void Controller::setLinVel(double vel)
{
    lin_vel_SP_ = std::min(std::max(vel, lin_vel_min_), lin_vel_max_);
    // std::cout << "lin vel setpoint: " << lin_vel_SP_ << std::endl;
}

void Controller::update(double dt)
{
    // calculate suggested acceleration
    double a = (lin_vel_SP_ - lin_vel_acc_) / dt;
    double epsilon = (ang_vel_SP_ - ang_vel_acc_) / dt;

    // clamp the acceleration and velocity
    double a_clamped = std::clamp(a, -a_max_, a_max_);
    double epsilon_clamped = std::clamp(epsilon, -e_max_, e_max_);

    // new speed command
    lin_vel_acc_ = lin_vel_acc_ + dt * a_clamped;
    ang_vel_acc_ = ang_vel_acc_ + dt * epsilon_clamped;
}

void Controller::resetVelocity(double linear, double angular)
{
    lin_vel_acc_ = linear;
    ang_vel_acc_ = angular;
    lin_vel_SP_ = linear;
    ang_vel_SP_ = angular;
}

void Controller::init(double lin_vel_min,
                      double lin_vel_max,
                      double ang_vel_min,
                      double ang_vel_max,
                      double a_max,
                      double e_max)
{
    lin_vel_acc_ = 0;
    ang_vel_acc_ = 0;
    lin_vel_SP_ = 0;
    ang_vel_SP_ = 0;
    setLimits(lin_vel_min, lin_vel_max, ang_vel_min, ang_vel_max, a_max, e_max);
}

void Controller::setLimits(double lin_vel_min, double lin_vel_max,
                           double ang_vel_min, double ang_vel_max,
                           double a_max, double e_max)
{
    lin_vel_min_ = lin_vel_min;
    lin_vel_max_ = lin_vel_max;
    ang_vel_min_ = ang_vel_min;
    ang_vel_max_ = ang_vel_max;
    a_max_ = a_max;
    e_max_ = e_max;
}
