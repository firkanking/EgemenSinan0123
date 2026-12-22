#include "main.h"

 pros::Motor intake0(2,pros::v5::MotorGears::blue);
 pros::Motor intake3(-15,pros::v5::MotorGears::blue);
  pros::Motor intakeorta(17,pros::v5::MotorGears::blue);
 pros::MotorGroup intake12({11,3},pros::v5::MotorGears::blue);

 pros::adi::Pneumatics clamp1('A',false);
 pros::adi::Pneumatics clamp2('B',false);
 pros::adi::Pneumatics clamp3('C',false);


