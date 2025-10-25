#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

inline pros::Motor intake(4);
inline pros::Motor intake2(-15);
inline pros::Motor intake3(20);
inline ez::Piston mogo('H');
inline pros::IMU  imu(11);   