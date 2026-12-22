#include "main.h"
 pros::Rotation rotation3(2);
int toggle=0;
bool toggle0=false;
void setİntake(int power){
    intake0.move(power);
    intake3.move(power);
}
void setİntake2(int power){
    intake12.move(power);
}
void setİntake3(int power){
if (toggle=0)
{
    
}

    intake3.move(power);
}
void setİntakeorta(int power){
    intakeorta.move(power);
}

/*void setLift(int liftPower){
    intake0.move(liftPower);
    intake3.move(-liftPower);
}
void setLift(int liftPower) {
    intake0.move(liftPower);
    intake3.move(-liftPower);
}

 pros::Rotation lift_sensor(15);
ez::PID liftPID(0.45, 0, 0, 0, "Lift");
void liftWait() {
    while (liftPID.exit_condition((lift_sensor.get_position() / 100.0), true) == ez::RUNNING) {
        pros::delay(ez::util::DELAY_TIME);
    }
}

void liftTask() {
    pros::delay(2000);
    while (true) {
        setLift(liftPID.compute(lift_sensor.get_position() / 100.0));
        pros::delay(ez::util::DELAY_TIME); // İşlemcinin donmaması için şart!
    }
}*/