#ifndef MOTOR_H
#define MOTOR_H
//#include<aruduino.h>
#include <iostream>
const int direction_pin = 2; //to be changed later
const int step_pin = 3; //to be changed later


//pinMode(direction_pin, OUTPUT);


struct {
    double azimuth;
    double elevation;
} typedef antennaPosition;

struct {
    double Direction;
    uint16_t Speed;
    float TimeStamp;
} typedef setPoint;



class Controller{
    public:
        Controller();
        bool calibrate_position(double azimuth, double angle);
        void setTargetElevation(double angle);
        void setTargetAzimuth(double azimuth);
        void elevationMotorControl(bool direction, uint16_t speed);
        void azimuthMotorControl(bool direction, uint16_t speed);
    private:
        antennaPosition position;
        setPoint elev_setPoint;
        setPoint azim_setPoint;

};



#endif