#pragma once
#include "main.h"
#include "robot.hpp"
#include "distance.hpp"
#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"

void exit_condition(lemlib::Chassis& chassis, lemlib::Pose target, double exitDist);
void moveDist(lemlib::Chassis& chassis, double x, int timeout, bool forwards = true, float maxSpeed = 127);
void print_robot_pos(void *chassisVoid);

void solo_awp_right(lemlib::Chassis& chassis, Robot robot, Distance distance);
void elims_left(lemlib::Chassis& chassis, Robot robot, Distance distance);
void pid_tune(lemlib::Chassis& chassis, Robot robot, Distance distance);
void left_quals(lemlib::Chassis& chassis,Robot robot, Distance distance);
void ball9_wing_right(lemlib::Chassis& chassis, Robot robot, Distance distance);
void right_quals(lemlib::Chassis& chassis,Robot robot, Distance distance);
void ball9_wing_left(lemlib::Chassis& chassis, Robot robot, Distance distance);
void ball7_left(lemlib::Chassis& chassis, Robot robot, Distance distance);
void ball7_right(lemlib::Chassis& chassis, Robot robot, Distance distance);
void solo_awp_push(lemlib::Chassis& chassis, Robot robot, Distance distance);

void skills_auto(lemlib::Chassis& chassis, Robot robot, Distance distance);