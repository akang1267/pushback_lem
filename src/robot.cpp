#include "main.h"
#include "lemlib/api.hpp"
#include "pros/optical.hpp"
#include "pros/rtos.hpp"
#include "robot.hpp"

Robot::Robot()
  : intakef(ports::intakefP),      // from ports.hpp
    intakeb(ports::intakebP),
    matchload(ports::matchloadP),    // example: ADI port definitions
    descore(ports::descoreP),
    mdescore(ports::mdescoreP) {
}

void Robot::set_both(int32_t voltage) {
  intakef.move_voltage(voltage);
  intakeb.move_voltage(voltage);
}

void Robot::set_intakeb(int32_t voltage) {
  intakeb.move_voltage(voltage);
}

void Robot::set_intakef(int32_t voltage) {
  intakef.move_voltage(voltage);
}

void Robot::toggle_matchload() {
  matchload_state = !matchload_state;
  matchload.set_value(matchload_state);
}

void Robot::toggle_descore() {
  descore_state = !descore_state;
  descore.set_value(descore_state);
}

void Robot::toggle_mdescore() {
  mdescore_state = !mdescore_state;
  mdescore.set_value(mdescore_state);
}


// void Robot::antijam() {
//   pros::lcd::print(3, "Cureffiiency: %d", intakef.get_efficiency());
// }
void Robot::antijam() {
  pros::lcd::print(3, "Cur_Effiiency: %d", intakef.get_target_velocity());
  if(intakef.get_target_velocity() > 100){
    if(intakef.get_actual_velocity() < 1){
    intakef.move_absolute((intakef.get_position()-1000), -12000);
    pros::delay(100);
    intakef.move_voltage(12000);
  }
  }
  
}

void Robot::update_robot(){
    int8_t L1_pressing = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1); 
    int8_t L2_pressing = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);

    int8_t R1_pressing = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);  
    int8_t R2_pressing = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);

    int8_t X_pressed = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X);

    int8_t A_pressed = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A);  
    int8_t B_pressed = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B);  

    if (X_pressed) {
        toggle_X = !toggle_X;
    }
    if(L2_pressing){
        descore.set_value(false);
    }
    
    else if(A_pressed){
        toggle_matchload();
    }

    else if(B_pressed){
        toggle_mdescore();
    }

    else if(toggle_X){
        set_intakef(8000);
    }

    else if(R2_pressing){
        set_both(-12000);
    }

    else if (R1_pressing){ 
        set_intakef(12000);
    }

    else if(L1_pressing){
        set_intakeb(12000);
        set_intakef(12000);
    }

    else{
        descore.set_value(true);
        set_both(0);

    }
}