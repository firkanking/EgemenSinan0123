#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');



inline pros::Motor l_lift(7);
inline pros::Motor r_lift(-18);
inline pros::Motor x_lift(6);
inline void set_lift(int input) {
  l_lift.move(input);
  r_lift.move(input);
  x_lift.move(input);
}

inline ez::PID liftPID{0.45, 0, 0, 0, "Lift"};

inline void lift_wait() {
  while (liftPID.exit_condition({l_lift, r_lift}, true) == ez::RUNNING) {
    pros::delay(ez::util::DELAY_TIME);
  }
}


inline pros::Motor kalkac(-14);
inline void set_lift0(int input) {
  kalkac.move(input);
  
}

inline ez::PID liftPID0{0.45, 0, 0, 0, "kalkac"};

inline void lift_wait0() {
  while (liftPID0.exit_condition(kalkac, true) == ez::RUNNING) {
    pros::delay(ez::util::DELAY_TIME);
  }
}

inline pros::Motor garib(-15);
inline void set_lifthm(int input) {
  garib.move(input);
  
}

inline ez::PID ah{1.2, 0.01, 0.05, 15, "uh"};

inline void lift_waithm() {
  while (ah.exit_condition(garib, true) == ez::RUNNING) {
    pros::delay(ez::util::DELAY_TIME);
  }
}
