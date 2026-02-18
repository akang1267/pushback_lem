#include "main.h"
#include "lemlib/api.hpp"
#include "pros/optical.hpp"
#include "pros/rtos.hpp"
#include "ports.hpp"
#include "distance.hpp"
#include <cmath>

Distance::Distance ()
  : distancer(ports::distancerP),      // from ports.hpp
    distancel(ports::distancelP),
    distanceb(ports::distancebP),    // example: ADI port definitions
    distancef(ports::distancefP) {
}



const double FIELD_WIDTH  = 144.0;
const double FIELD_HEIGHT = 144.0;

//to be edited
const double FRONT_OFFSET = 4.5;
const double BACK_OFFSET  = 5.0;
const double LEFT_OFFSET  = 6;
const double RIGHT_OFFSET = 6;



double Distance::mmToIn(double mm) { 
    return mm / 25.4; 
}

double Distance::safeRead(pros::Distance& sensor) {
    int raw = sensor.get();

    // Reject invalid mm readings
    if (raw <= 0 || raw > 2000) return -1;

    double inches = mmToIn(raw);

    // Reject readings under 8 inches
    if (inches < 1) return -1;

    return inches;
}

void Distance::resetcoord(int quadrant, int angle, lemlib::Chassis& chassis) {
    double front = safeRead(distancef) + FRONT_OFFSET;
    double back  = safeRead(distanceb) + BACK_OFFSET;
    double left  = safeRead(distancel) + LEFT_OFFSET;
    double right = safeRead(distancer) + RIGHT_OFFSET;

    // Default to current pose if a reading is invalid
    lemlib::Pose current = chassis.getPose();
    double xPos = current.x;
    double yPos = current.y;

    double theta = current.theta;

    while(theta > 360){
        theta -= 360;
    }

    theta = theta* M_PI / 180.0;
    double cosT = cos(theta);
    double sinT = sin(theta);

    double frontX = front * sin(theta);
    double frontY = front * cos(theta);

    double backX  = -back * sin(theta);
    double backY  = -back * cos(theta);

    double rightX = right * cos(theta);
    double rightY = -right * sin(theta);

    double leftX  = -left * cos(theta);
    double leftY  = left * sin(theta);

    double HALF_FIELD = 72;

    bool red = false;
    bool blue = false;
    bool leftd = false;
    bool rightd = false;

    switch (angle)
    {
    case 0:
        blue = true;
        break;
    case 90:
        rightd = true;
        break;
    case 180:
        red = true;
        break;
    case 270:
        leftd = true;
        break;
    default:
        break;
    }

    // QUAD 1

    if (quadrant == 1){
        if(red){
            xPos = (HALF_FIELD + leftX);
            yPos = (HALF_FIELD + backY);

        }
        else if (blue){
            xPos = (HALF_FIELD + rightX);
            yPos = (HALF_FIELD + frontY);
        }
        else if (rightd){
            xPos = (HALF_FIELD + frontX);
            yPos = (HALF_FIELD + leftY);
        }

        else if (leftd){
            xPos = (HALF_FIELD + backX);
            yPos = (HALF_FIELD + rightY);
        }
    
    }

    // QUAD 2

    if (quadrant == 2){
        if (red){
            xPos = -HALF_FIELD + rightX;
            yPos =  HALF_FIELD + backY;
        }
        else if (blue){
            xPos = -HALF_FIELD + leftX;
            yPos =  HALF_FIELD + frontY;
        }
        else if (rightd){
            xPos = -HALF_FIELD + backX;
            yPos =  HALF_FIELD + leftY;
        }
        else if (leftd){
            xPos = -HALF_FIELD + frontX;
            yPos =  HALF_FIELD + rightY;
        }
    }


    // QUAD 3

    if (quadrant == 3){
        if (red){
            xPos = -HALF_FIELD + rightX;
            yPos = -HALF_FIELD + frontY;
        }
        else if (blue){
            xPos = -HALF_FIELD + leftX;
            yPos = -HALF_FIELD + backY;
        }
        else if (rightd){
            xPos = -HALF_FIELD + backX;
            yPos = -HALF_FIELD + rightY;
        }
        else if (leftd){
            xPos = -HALF_FIELD + frontX;
            yPos = -HALF_FIELD + leftY;
        }
    }


    // QUAD 4

    if (quadrant == 4){
        if (red){
            xPos =  HALF_FIELD + leftX;
            yPos = -HALF_FIELD + frontY;
        }
        else if (blue){
            xPos =  HALF_FIELD + rightX;
            yPos = -HALF_FIELD + backY;
        }
        else if (rightd){
            xPos =  HALF_FIELD + frontX;
            yPos = -HALF_FIELD + rightY;
        }
        else if (leftd){
            xPos =  HALF_FIELD + backX;
            yPos = -HALF_FIELD + leftY;
        }
    }

    chassis.setPose(xPos, yPos, chassis.getPose().theta);
}