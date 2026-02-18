#include "main.h"
#include "robot.hpp"
#include "auton.hpp"
#include "distance.hpp"
#include "lemlib/api.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/chassis/chassis.hpp"

//prints postition + debugger for the robot
void print_robot_pos(void *chassisVoid) {
    lemlib::Chassis *chassis = static_cast<lemlib::Chassis *>(chassisVoid);

    while (true) {
        lemlib::Pose pos = chassis->getPose();

        std::cout << "x: " << pos.x << " | y: " << pos.y
                << " | theta: " << pos.theta << std::endl;

        pros::delay(100);
        }
}

//chaining funtion to move the robot a certain distance
void moveDist(lemlib::Chassis& chassis, double x, int timeout, bool forwards, float maxSpeed) {
    lemlib::Pose p = chassis.getPose();
    if (!forwards) {
    p.theta += 180;
};

  chassis.moveToPoint(p.x + x * sin(p.theta), p.y + x * cos(p.theta), timeout,
                    {.forwards = forwards, .maxSpeed = maxSpeed});
}

//chaining ramsete function to exit a certain distance from the target
void exit_condition(lemlib::Chassis& chassis, lemlib::Pose target, double exitDist){
    chassis.waitUntil(fabs(chassis.getPose().distance(target)) - exitDist);
    chassis.cancelMotion();
}
//chaining ramsete function to move the robot a certain distance


void solo_awp_right(lemlib::Chassis& chassis,Robot robot, Distance distance){

    chassis.setPose(0,0,90);
    distance.resetcoord(4, 90, chassis);

    chassis.moveToPoint(44, -50, 1000, {.minSpeed =30, .earlyExitRange = 1});

    chassis.turnToHeading(180, 1000, {.minSpeed = 30, .earlyExitRange = 5});
    robot.toggle_matchload();
    //toggle amtchlod

    chassis.moveToPoint(44, -62, 1000, {.maxSpeed = 70, .minSpeed = 40});
    robot.set_intakef(12000);
    chassis.waitUntilDone();
    chassis.moveToPoint(44, -27, 1800, {.forwards = false, .maxSpeed = 100});
    chassis.waitUntil(22);
    robot.set_intakeb(12000);
    //score
    pros::delay(400);

    chassis.moveToPose(44, -37, 180, 1000, {.maxSpeed = 70, .minSpeed = 30});

    robot.toggle_matchload();

    chassis.waitUntilDone();
    distance.resetcoord(4, 180, chassis);
    pros::delay(10);
    chassis.turnToHeading(300, 1000, {.minSpeed = 30, .earlyExitRange = 5});
    robot.set_both(0);
    chassis.moveToPoint(28, -27, 1500, {.minSpeed = 20, .earlyExitRange = 2});
    robot.set_intakef(12000);
    chassis.waitUntil(14);
    robot.toggle_matchload();
    chassis.turnToHeading(270, 1000, {.minSpeed = 30, .earlyExitRange = 5});

    chassis.moveToPoint(-6, -28.5, 1500, {.maxSpeed = 100, .minSpeed = 30});
    chassis.waitUntil(1);
    robot.toggle_matchload();
    chassis.waitUntil(29);
    robot.toggle_matchload();
    chassis.waitUntilDone();
    pros::delay(50);

    chassis.turnToHeading(225, 1000, {.minSpeed = 25, .earlyExitRange = 5});
    chassis.waitUntil(10);
    robot.set_intakef(0);

    chassis.moveToPose(7, -13 , 225, 2000, {.forwards = false, .maxSpeed = 100, .minSpeed = 70});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.waitUntil(15);
    robot.set_both(-12000);
    pros::delay(75);
    robot.set_intakeb(0);
    robot.set_intakef(12000);
    pros::delay(900);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    chassis.moveToPoint(-27, -50, 2000, {.minSpeed = 30 , .earlyExitRange = 2});
    chassis.turnToHeading(180, 600);
    chassis.waitUntilDone();
    distance.resetcoord(3, 180, chassis);

    chassis.moveToPoint(-47.5, -62, 1200, {.maxSpeed = 80, .minSpeed = 40});
    pros::delay(400);
    chassis.moveToPoint(-47.5, -30, 1000, {.forwards = false, .maxSpeed = 100});
    chassis.waitUntil(18);
    robot.set_both(12000);

}

void solo_awp_push(lemlib::Chassis& chassis,Robot robot, Distance distance){
    chassis.setPose(0,0,270);
    distance.resetcoord(4, 270, chassis);
    pros::delay(25);
    //2.4, -46.7
    robot.set_intakef(12000);
    chassis.moveToPoint(-5, -46.7, 1000, {.maxSpeed = 90, .minSpeed = 40});
    chassis.waitUntilDone();
    pros::delay(200);
    chassis.moveToPoint(37, -46.7, 1500, {.forwards = false, .maxSpeed = 100, .minSpeed = 30, .earlyExitRange = 2});

    chassis.turnToHeading(180, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    robot.toggle_matchload();
    //toggle amtchlod

    chassis.moveToPoint(41, -62, 1000, {.maxSpeed = 70, .minSpeed = 40});
    robot.set_intakef(12000);
    chassis.waitUntilDone();
    chassis.moveToPoint(41, -27, 1800, {.forwards = false, .maxSpeed = 100});
    chassis.waitUntil(22);
    robot.set_intakeb(12000);
    //score
    pros::delay(400);

    chassis.moveToPose(41.1, -37, 180, 1000, {.maxSpeed = 70, .minSpeed = 30});

    robot.toggle_matchload();

    chassis.waitUntilDone();
    pros::delay(50);
    distance.resetcoord(4, 180, chassis);
    pros::delay(50);
    chassis.turnToHeading(300, 1000, {.minSpeed = 30, .earlyExitRange = 5});
    robot.set_both(0);
    chassis.moveToPoint(28, -27.5, 1500, {.minSpeed = 20, .earlyExitRange = 2});
    robot.set_intakef(12000);
    chassis.waitUntil(14);
    robot.toggle_matchload();
    chassis.turnToHeading(270, 1000, {.minSpeed = 30, .earlyExitRange = 5});

    chassis.moveToPoint(-6, -27.5, 1500, {.maxSpeed = 100, .minSpeed = 30});
    chassis.waitUntil(1);
    robot.toggle_matchload();
    chassis.waitUntil(29);
    robot.toggle_matchload();
    chassis.waitUntilDone();
    pros::delay(50);

    chassis.turnToHeading(225, 1000, {.minSpeed = 25, .earlyExitRange = 5});
    chassis.waitUntil(10);
    robot.set_intakef(0);

    chassis.moveToPose(8.7, -14.5, 225, 2000, {.forwards = false, .maxSpeed = 100, .minSpeed = 70});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    chassis.waitUntil(15);
    robot.set_both(-12000);
    pros::delay(75);
    robot.set_intakeb(0);
    robot.set_intakef(12000);
    pros::delay(700);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    chassis.moveToPoint(-26, -50, 2000, {.minSpeed = 30 , .earlyExitRange = 2});
    chassis.turnToHeading(180, 600);
    chassis.waitUntilDone();
    distance.resetcoord(3, 180, chassis);

    chassis.moveToPoint(-47, -62, 1200, {.maxSpeed = 80, .minSpeed = 40});
    pros::delay(600);
    chassis.moveToPoint(-47, -30, 1000, {.forwards = false, .maxSpeed = 100});
    chassis.waitUntil(18);
    robot.set_both(12000);

}
void left_quals(lemlib::Chassis& chassis,Robot robot, Distance distance){
    chassis.setPose(0, 0, 0);
    distance.resetcoord(3, 0, chassis);
    pros::delay(200);

    chassis.moveToPoint(-19, -34, 1000, {.minSpeed = 20, .earlyExitRange = 3});
    robot.set_intakef(12000);

    chassis.moveToPoint(-38, -17, 2000, {.maxSpeed = 70, .minSpeed = 10, .earlyExitRange = 2});
    chassis.waitUntil(21);
    // robot.toggle_matchload();
    chassis.turnToHeading(-80, 500, {.minSpeed = 10, .earlyExitRange = 5});
    

    chassis.moveToPoint(-21, -29, 1000, {.forwards = false, .maxSpeed = 90});
    chassis.turnToHeading(-130, 1000, {.minSpeed = 10, .earlyExitRange = 1});
    chassis.moveToPoint(-9, -18, 2000, {.forwards = false, .maxSpeed = 50, .minSpeed = 40});
    chassis.waitUntil(13);
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    robot.set_both(-12000);
    pros::delay(100);
    robot.set_intakef(12000);
    robot.set_intakeb(0); 
    pros::delay(1500);
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_COAST);
    
    chassis.moveToPoint(-43.5, -49, 2000, {.minSpeed = 10 , .earlyExitRange = 2});
    chassis.turnToHeading(-180, 1000, {.minSpeed = 10, .earlyExitRange = 5});
    robot.toggle_matchload();
    chassis.waitUntilDone();
    pros::delay(50);
    distance.resetcoord(3, 180, chassis);

    pros::delay(50);
    chassis.moveToPoint(-47, -64, 1200);
    chassis.waitUntilDone();
    pros::delay(10);
    chassis.moveToPoint(-47.5, -30, 1000, {.forwards = false});
    chassis.waitUntil(20);
    robot.set_both(12000);
    chassis.waitUntilDone();
    pros::delay(1300);
    chassis.moveToPose(chassis.getPose().x - 10, chassis.getPose().y - 15, 200, 1000, {.lead = .2, .maxSpeed = 80, .minSpeed = 1, .earlyExitRange = 2});
    robot.toggle_matchload();
    chassis.moveToPose(-50.8, -23, 180, 1500, {.forwards = false, .maxSpeed = 60, .minSpeed = 40, .earlyExitRange = 2});
    chassis.waitUntilDone();
    chassis.turnToHeading(-230, 1000, {.maxSpeed = 20});
    chassis.waitUntil(30);
    robot.toggle_matchload();
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);


    // chassis.moveToPoint(-43, -66, 1300, {.maxSpeed = 90});
    // chassis.waitUntilDone();
    // chassis.moveToPoint(-43, -34, 1000, {.forwards = false});
    // chassis.waitUntilDone();
    // robot.set_both(12000);
    // pros::delay(1000);
    // chassis.moveToPose(chassis.getPose().x - 11.5, chassis.getPose().y - 9, 200, 1000, {.lead = .1, .maxSpeed = 80, .minSpeed = 1, .earlyExitRange = 2});
    // robot.toggle_matchload();
    // chassis.moveToPose(-46.8, -27, 180, 1500, {.forwards = false, .maxSpeed = 60, .minSpeed = 40, .earlyExitRange = 2});
    // chassis.waitUntilDone();
    // chassis.turnToHeading(-215, 1200, {.maxSpeed = 20});
    // chassis.waitUntil(30);
    // robot.toggle_matchload();
    // chassis.waitUntilDone();
    // chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
    

   


}   

void elims_left(lemlib::Chassis& chassis, Robot robot, Distance distance){
    pros::delay(3000);
    chassis.moveToPose(-3, 19, -11, 1000, {.minSpeed = 70, .earlyExitRange = 2}); 
    robot.set_intakef(12000);
    chassis.waitUntil(20);
    robot.toggle_matchload();
    chassis.moveToPoint(-5.5, 25.5, 1000, {.maxSpeed = 100});

    chassis.turnToHeading(-135, 1000, {.minSpeed = 10, .earlyExitRange = 5});
    chassis.moveToPoint(6, 36, 2000, {.forwards = false});
    robot.set_intakef(-12000);
    pros::delay(200);
    robot.set_intakef(12000);
    pros::delay(2000);
    chassis.moveToPoint(-28, 9, 1000, {.minSpeed = 1,.earlyExitRange = 2});
    chassis.turnToHeading(-180, 1000);
    chassis.moveToPoint(-28, -9, 1500);
    chassis.moveToPoint(-28.5, 24, 1500, {.forwards = false});
    chassis.waitUntil(23);
    robot.set_both(12000);

    //placeholder for test
}

void ball9_wing_right(lemlib::Chassis& chassis, Robot robot, Distance distance){
    chassis.setPose(0, 0, 0);
    distance.resetcoord(4, 0, chassis);

    chassis.moveToPoint(19, -34, 1000, {.minSpeed = 20, .earlyExitRange = 3});
    robot.set_intakef(12000);

    chassis.moveToPoint(38, -18, 2000, {.maxSpeed = 70, .minSpeed = 10, .earlyExitRange = 2});
    chassis.waitUntil(21);
    robot.toggle_matchload();
    chassis.turnToHeading(80, 500, {.minSpeed = 10, .earlyExitRange = 5});
    chassis.moveToPoint(21, -35, 1000, {.forwards = false, .minSpeed = 10, .earlyExitRange = 2});
    chassis.turnToHeading(125, 1000);
    chassis.moveToPoint(41, -52, 1000);
    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();
    distance.resetcoord(4, 180, chassis);
    pros::delay(50);
    chassis.moveToPoint(47, -60, 1500);
    chassis.waitUntilDone();
    pros::delay(300);
    chassis.moveToPoint(47, -30, 1000, {.forwards = false});
    chassis.waitUntil(20);
    robot.set_both(12000);
    chassis.waitUntilDone();
    pros::delay(1300);
    chassis.moveToPoint(47, -43, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.turnToHeading(140, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPoint(40, -35, 1000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1});
    chassis.turnToHeading(180, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPoint(39, -17, 1000, {.forwards = false, .maxSpeed = 100});
    chassis.turnToHeading(145, 1000);


    
}

void right_quals(lemlib::Chassis& chassis, Robot robot, Distance distance){
    chassis.setPose(0, 0, 0);
    distance.resetcoord(4, 0, chassis);
    robot.toggle_descore();

    chassis.moveToPoint(19, -34, 1000, {.minSpeed = 30, .earlyExitRange = 3});
    robot.set_intakef(12000);

    chassis.moveToPoint(38, -18, 2000, {.maxSpeed = 70, .minSpeed = 10, .earlyExitRange = 2});
    chassis.waitUntil(21);
    chassis.turnToHeading(80, 500, {.minSpeed = 10, .earlyExitRange = 5});
    chassis.moveToPoint(21, -39, 1000, {.forwards = false, .minSpeed = 10, .earlyExitRange = 2});
    chassis.turnToHeading(125, 1000, {.minSpeed = 10, .earlyExitRange = 5});
    chassis.moveToPoint(41, -48, 1000, {.minSpeed = 10, .earlyExitRange = 1});
    robot.set_intakef(0);
    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();
    distance.resetcoord(4, 180, chassis);
    pros::delay(50);
    chassis.moveToPoint(47, -31.5, 1000, {.forwards = false});
    chassis.waitUntil(15);
    robot.set_both(12000);
    pros::delay(1300);
    robot.toggle_matchload();

    chassis.moveToPoint(47, -63, 1450, {.maxSpeed = 60, .minSpeed = 40});
    robot.set_intakeb(0);
    chassis.moveToPoint(47, -50, 1000, {.forwards = false});
    robot.toggle_matchload();
    chassis.turnToHeading(315, 1000);
    chassis.moveToPoint(18.6, -23.6, 2000, {.maxSpeed = 80});
    robot.intakeb.move_absolute((robot.intakeb.get_position()+250), 12000);
    chassis.waitUntil(22);
    robot.set_both(-10000);
    pros::delay(1400);
    chassis.moveToPoint(38.5, -31, 1000, {.forwards = false, .maxSpeed = 90});
    chassis.swingToHeading(180, lemlib::DriveSide::RIGHT, 1000, {.minSpeed = 30, .earlyExitRange = 5});
    chassis.waitUntil(50);
    robot.toggle_descore();
    chassis.waitUntilDone();
    // chassis.moveToPoint(43, -22, 1000, {.forwards = false, .maxSpeed = 60});
    // chassis.moveToPose(40.5, -24.5, 180, 2000, {.forwards = false, .lead = .4, .maxSpeed = 60, .minSpeed = 40});
    // robot.toggle_descore();
    // chassis.turnToHeading(145, 1000);
    // chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
    
    // chassis.moveToPoint(15, -18, 1000, {.minSpeed = 100});

    // chassis.moveToPoint(47, -60, 1500);
    // chassis.waitUntilDone();
    // pros::delay(300);
    // chassis.moveToPoint(47, -30, 1000, {.forwards = false});
    // chassis.waitUntil(20);
    // robot.set_intakef(-12000);
    // robot.toggle_matchload();
    // pros::delay(150);

    // robot.set_both(12000);
    // chassis.waitUntilDone();
    // pros::delay(800);




}
void ball9_wing_left(lemlib::Chassis& chassis, Robot robot, Distance distance){
    chassis.setPose(0, 0, 0);
    distance.resetcoord(3, 0, chassis);
    pros::delay(100);

    chassis.moveToPoint(-19, -34, 1000, {.minSpeed = 20, .earlyExitRange = 3});
    robot.set_intakef(12000);

    chassis.moveToPoint(-38, -17, 2000, {.maxSpeed = 70, .minSpeed = 10, .earlyExitRange = 2});
    chassis.waitUntil(21);
    robot.toggle_matchload();
    chassis.turnToHeading(-80, 500, {.minSpeed = 10, .earlyExitRange = 5});


    chassis.moveToPoint(-21, -35, 1000, {.forwards = false, .minSpeed = 10, .earlyExitRange = 2});
    chassis.turnToHeading(-125, 1000);
    chassis.moveToPoint(-43.5, -52, 1000);
    chassis.turnToHeading(-180, 1000);
    chassis.waitUntilDone();
    distance.resetcoord(3, 180, chassis);
    pros::delay(50);
    chassis.moveToPoint(-47, -60, 1500);
    chassis.waitUntilDone();
    pros::delay(300);
    chassis.moveToPoint(-47, -30, 1000, {.forwards = false});
    chassis.waitUntil(20);
    robot.set_both(12000);
    chassis.waitUntilDone();
    pros::delay(1300);
    chassis.moveToPoint(-47, -43, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.turnToHeading(140, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPoint(-54, -35, 1000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1});
    chassis.turnToHeading(180, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPoint(-53, -17, 1000, {.forwards = false, .maxSpeed = 100});
    chassis.turnToHeading(155, 1000);


}
void ball7_left(lemlib::Chassis& chassis, Robot robot, Distance distance){
    chassis.setPose(0, 0, 0);
    distance.resetcoord(3, 0, chassis);
    pros::delay(50);
    //-15, -50
    chassis.moveToPose(-21, -31, -33.0, 1300, {.lead = 0.13, .maxSpeed = 80, .minSpeed = 60});
    robot.set_intakef(12000);
    chassis.waitUntil(15);
    robot.toggle_matchload();
    exit_condition(chassis, {-23, -31, -33}, 3);


    chassis.moveToPose(-40.5, -57, 180, 1500, {.lead = .3, .maxSpeed = 110, .minSpeed = 60});
    exit_condition(chassis, {-41.5, -57, -130}, 1);
    chassis.moveToPose(-40.5, -84, 180.0, 2000, {.lead = 0.1, .maxSpeed = 55, .minSpeed = 30});
    chassis.waitUntilDone();
    distance.resetcoord(3, 180, chassis);
    chassis.moveToPose(-47, -27, 180.0, 2000, {.forwards = false, .lead = 0.1,  .maxSpeed = 60, .minSpeed = 55});
    chassis.waitUntil(17);
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    robot.set_both(12000);
    pros::delay(1800);
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_COAST);
    chassis.moveToPose(chassis.getPose().x - 10, chassis.getPose().y - 11, 200, 1000, {.lead = .1, .maxSpeed = 80, .minSpeed = 1, .earlyExitRange = 2});
    robot.toggle_matchload();
    chassis.moveToPose(-49, -23, 180, 1500, {.forwards = false, .maxSpeed = 60, .minSpeed = 40, .earlyExitRange = 2});
    chassis.waitUntilDone();
    chassis.turnToHeading(-230, 1000, {.maxSpeed = 20});
    chassis.waitUntil(30);
    robot.toggle_matchload();
    chassis.waitUntilDone();             
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);


}

void ball7_right(lemlib::Chassis& chassis, Robot robot, Distance distance){
    chassis.setPose(0, 0, 0);
    distance.resetcoord(4, 0, chassis);
    //-15, -50
    chassis.moveToPose(19.5, -32, 33.0, 1300, {.lead = 0.13, .maxSpeed = 100, .minSpeed = 80});
    robot.set_intakef(12000);
    chassis.waitUntil(14);
    robot.toggle_matchload();
    exit_condition(chassis, {22.5, -32, -33}, 3);


    chassis.moveToPose(39.5, -56, 180, 1400, {.lead = .3, .maxSpeed = 110, .minSpeed = 60});
    exit_condition(chassis, {40.5, -56, 130}, 1);
    chassis.moveToPose(38, -80, 180.0, 1350, {.lead = 0.1, .maxSpeed = 50, .minSpeed = 50});
    chassis.waitUntilDone();
    chassis.turnToHeading(180, 1000, {.maxSpeed = 60, .minSpeed = 60, .earlyExitRange = 1});
    chassis.waitUntilDone();
    distance.resetcoord(4, 180, chassis);
    pros::delay(50);
    chassis.moveToPose(46.8, -26, 180.0, 1800, {.forwards = false, .lead = 0.1,  .maxSpeed = 80, .minSpeed = 60});
    chassis.waitUntil(18);
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    robot.set_both(12000);
    pros::delay(1800);
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_COAST);
    chassis.moveToPose(chassis.getPose().x - 10.5, chassis.getPose().y - 11, 220, 1000, {.lead = .1, .maxSpeed = 100, .minSpeed = 40, .earlyExitRange = 2});
    robot.toggle_matchload();
    chassis.moveToPose(43.4, -23, 180, 1500, {.forwards = false, .maxSpeed = 90, .minSpeed = 80, .earlyExitRange = 2});
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    chassis.waitUntilDone();
    chassis.turnToHeading(-230, 1500, {.maxSpeed = 20});
    chassis.waitUntil(30);      
    robot.toggle_matchload();
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);

}
void pid_tune(lemlib::Chassis& chassis, Robot robot, Distance distance){

    chassis.setPose(0, 0, 0);
    distance.resetcoord(3, 0, chassis);
    pros::delay(50);
    //-15, -50
    chassis.moveToPose(-21, -31, -33.0, 1300, {.lead = 0.13, .maxSpeed = 80, .minSpeed = 80});
    robot.set_intakef(12000);
    chassis.waitUntil(15);
    robot.toggle_matchload();
    exit_condition(chassis, {-23, -31, -33}, 3);


    chassis.moveToPose(-41, -64, 180, 1500, {.lead = .3, .maxSpeed = 110, .minSpeed = 80});
    exit_condition(chassis, {-41.5, -64, -130}, 1);
    // chassis.moveToPose(-40.5, -84, 180.0, 2000, {.lead = 0.1, .maxSpeed = 55, .minSpeed = 30});
    // chassis.waitUntilDone();
    // distance.resetcoord(3, 180, chassis);
    chassis.moveToPose(-40, -35, 180.0, 1300, {.forwards = false, .lead = 0.1,  .maxSpeed = 70, .minSpeed = 70});
    chassis.waitUntil(9);
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    robot.set_both(12000),
    pros::delay(500);
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_COAST);
    chassis.moveToPose(chassis.getPose().x - 10, chassis.getPose().y - 11.5, 200, 1000, {.lead = .1, .maxSpeed = 100, .minSpeed = 1, .earlyExitRange = 2});
    robot.toggle_matchload();
    chassis.moveToPose(-43, -33.5, 180, 1500, {.forwards = false, .maxSpeed = 70, .minSpeed = 70, .earlyExitRange = 2});
    chassis.waitUntilDone();
    chassis.turnToHeading(-230, 1000, {.maxSpeed = 20});
    chassis.waitUntil(30);
    robot.toggle_matchload();
    chassis.waitUntilDone();             
    chassis.setBrakeMode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
}

void skills_auto(lemlib::Chassis& chassis, Robot robot, Distance distance){
    //-15, -50
    chassis.setPose(0, 0, 0);
    distance.resetcoord(3, 0, chassis);
    robot.toggle_descore();
    pros::delay(100);
    chassis.moveToPoint(-17.3, -37, 1000, {.maxSpeed = 90, .minSpeed = 10, .earlyExitRange = 2});
    chassis.waitUntil(5);
    robot.set_intakef(12000);
    chassis.moveToPoint(-23.5, -31, 1500, {.maxSpeed = 70, .minSpeed = 10, .earlyExitRange = 1});
    chassis.waitUntil(5);
    robot.set_intakef(0);
    chassis.turnToHeading(-135, 1000, {.minSpeed = 30, .earlyExitRange = 1});
    chassis.moveToPose(-3.5, -15.5, -135, 3500, {.forwards = false, .maxSpeed = 60, .minSpeed = 50});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.waitUntil(14);
    robot.set_intakef(8000);
    robot.set_intakeb(0);
    pros::delay(1400);
    robot.set_intakef(0);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    chassis.moveToPoint(-17, -27, 1000, {.maxSpeed = 90, .minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToHeading(-60, 1000, {.minSpeed = 50, .earlyExitRange = 2});
    robot.set_intakef(12000);
    chassis.moveToPoint(-36, -15, 1500, {.maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 2});
    chassis.waitUntilDone();
    chassis.moveToPoint(-25, -35, 1000, {.forwards = false, .minSpeed = 50, .earlyExitRange = 2});
    chassis.turnToHeading(-125, 1000, {.minSpeed = 50, .earlyExitRange = 2});
    chassis.moveToPoint(-45, -47, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToHeading(180, 1000);
    chassis.waitUntilDone();
    pros::delay(5);
    distance.resetcoord(3, 180, chassis);
    pros::delay(5);
    chassis.moveToPoint(-47.5, -30, 1000, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntil(10);
    robot.set_both(12000);
    pros::delay(600);
    robot.toggle_matchload();
    chassis.moveToPoint(-47.2, -65, 2600, {.maxSpeed = 50, .minSpeed = 40});
    chassis.waitUntil(10);
    robot.set_intakeb(0);
    chassis.waitUntilDone();
    chassis.moveToPose(-47.2, -51, 180, 1000, {.forwards = false, .maxSpeed = 60, .minSpeed = 30});
    chassis.waitUntilDone();
    pros::delay(5);
    distance.resetcoord(3, 180, chassis);
    pros::delay(5);


    chassis.moveToPoint(-54, -39.2, 1000, {.forwards = false, .minSpeed = 50, .earlyExitRange = 3});
    chassis.waitUntil(10);
    robot.toggle_matchload();
    chassis.turnToHeading(180, 1000, {.minSpeed = 50, .earlyExitRange = 5});
    robot.set_both(0);
    chassis.moveToPoint(-52.6, 19, 3500, {.forwards = false, .maxSpeed = 110, .minSpeed = 30, .earlyExitRange = 3});
    chassis.turnToHeading(-90, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveToPoint(-43.9, 17, 1000, {.forwards = false, .maxSpeed = 100, .minSpeed = 30, .earlyExitRange = 1});
    chassis.turnToHeading(0, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPoint(-44, 1.5, 1300, {.forwards = false, .maxSpeed = 60});
    chassis.waitUntil(6);
    robot.set_both(12000);
    pros::delay(1500);
    chassis.moveToPoint(-44, 40, 2300, {.maxSpeed = 60, .minSpeed = 40});
    robot.toggle_matchload();
    robot.set_intakeb(0);
    chassis.waitUntilDone();
    pros::delay(100);
    chassis.moveToPoint(-44, 0, 2000, {.forwards = false, .maxSpeed = 100});
    chassis.waitUntil(19);
    robot.set_both(12000);
    robot.toggle_matchload();
    pros::delay(1200);
    robot.set_intakeb(8000);
    pros::delay(500);
    chassis.moveToPose(-44, 20, 0, 1000, {.maxSpeed = 100, .minSpeed = 10});
    chassis.waitUntilDone();
    distance.resetcoord(2, 0, chassis);
    pros::delay(50);
    //-47, 41

    chassis.moveToPose(-21.5, 59, 90, 1500, {.lead = .3, .maxSpeed = 100});
    chassis.waitUntilDone();
    robot.toggle_matchload();
    chassis.moveToPose(27, 58.8, 90, 4000, {.maxSpeed = 90});
    chassis.waitUntil(11);
    robot.toggle_matchload();
    robot.set_intakeb(0);
    robot.set_intakef(12000);
    chassis.waitUntilDone();

    chassis.turnToHeading(180, 1500);
    chassis.waitUntilDone();
    pros::delay(50);
    distance.resetcoord(1, 180, chassis);
    pros::delay(50);
    // 26, 60
    chassis.moveToPoint(22.5, 37.5, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPoint(22, 25.5, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.waitUntil(4);
    robot.set_intakef(0);
    chassis.turnToHeading(45, 1000, {.minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPose(10, 15.3, 45, 1300,  {.forwards = false, .maxSpeed = 51, .minSpeed = 50});
    chassis.waitUntil(8);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    robot.set_both(-9000);
    pros::delay(100);
    robot.set_intakef(7500);
    robot.set_intakeb(0);
    pros::delay(3000);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    chassis.moveToPoint(21, 26, 1000, {.maxSpeed = 40, .minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToHeading(110, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    robot.set_intakef(12000);
    chassis.moveToPoint(41, 15, 1500, {.maxSpeed = 90, .minSpeed = 30, .earlyExitRange = 2});
    chassis.waitUntilDone();
    chassis.moveToPoint(23, 33, 1000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToHeading(60, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveToPoint(48.5, 46, 1000);
    chassis.turnToHeading(0, 1000);
    chassis.waitUntilDone();
    distance.resetcoord(1, 0, chassis);

    chassis.moveToPoint(47, 27, 1000, {.forwards = false, .maxSpeed = 80});
    chassis.waitUntil(8);
    robot.set_both(12000);
    pros::delay(00);
    robot.toggle_matchload();
    chassis.moveToPoint(47, 64, 2600, {.maxSpeed = 50, .minSpeed = 50});
    chassis.waitUntil(10);
    robot.set_intakeb(0);
    
    chassis.moveToPoint(55.3, 44, 1000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3});
    chassis.waitUntil(10);
    robot.toggle_matchload();
    chassis.turnToHeading(0, 1000, {.minSpeed = 30, .earlyExitRange = 5});
    robot.set_both(0);
    chassis.moveToPoint(54.8, -19, 4000, {.forwards = false, .maxSpeed = 90, .minSpeed = 30, .earlyExitRange =1 });
    chassis.turnToHeading(90, 1000);
    chassis.waitUntilDone();
    pros::delay(10);
    distance.resetcoord(4, 90, chassis);
    pros::delay(10);


    chassis.moveToPoint(52.3, -37, 1000, {.forwards = false, .maxSpeed = 100, .minSpeed = 30, .earlyExitRange = 1});
    chassis.turnToHeading(180, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveToPoint(52.3, -22, 1000, {.forwards = false, .maxSpeed = 50});
    chassis.waitUntil(4);
    robot.set_both(12000);
    pros::delay(1600);

    pros::delay(50);
    robot.toggle_matchload();
    robot.set_intakeb(0);
    chassis.moveToPoint(52.3, -57, 2500, {.maxSpeed = 65});
    pros::delay(2000);
    chassis.moveToPoint(52.3, -22, 2000, {.forwards = false, .maxSpeed = 70});
    chassis.waitUntil(20);
    robot.set_both(12000);
    robot.set_intakeb(9000);
    pros::delay(1200);
    robot.set_intakeb(9000);
    pros::delay(400);
    robot.toggle_matchload();
    chassis.moveToPose(52.3, -35, 180, 1000, {.maxSpeed = 100});
    chassis.waitUntilDone();
    distance.resetcoord(4, 180, chassis);
    chassis.moveToPose(23, -60, 270, 1000, {.lead = .3, .maxSpeed = 80, .minSpeed = 40});
    chassis.moveToPose(-4, -60, 270, 6000, {.maxSpeed = 90, .minSpeed = 70});
    chassis.waitUntil(6);
    robot.toggle_matchload();
    chassis.waitUntil(23);
    // robot.toggle_matchload();
    
    
}