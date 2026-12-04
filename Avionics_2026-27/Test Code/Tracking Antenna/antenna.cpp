#include "antenna.h"

void antenna::GNSS_Tracking(coordinate rocket_pos, coordinate rec_pos, int rocket_state){
    antennaSetPoint current;
    double bearing = bra.bearing(rec_pos, rocket_pos);
    double angle = bra.angle(rec_pos, rocket_pos);
    current.bearing = bearing;
    current.elvation = angle;
    current.TimeStamp; //= millis();

    motorController.setTargetAzimuth(bearing);
    motorController.setTargetElevation(angle);
    prev_cmd_GNSS.push_back(current);
    if(prev_cmd_GNSS.size()>10) prev_cmd_GNSS.erase(prev_cmd_GNSS.begin());
    lost_iteration = 0;
    
    return;
}


void antenna::signal_Recovery(int rocket_state, int rssi){
    lost_iteration++;
    if(lost_iteration>10){
        signal_Search(rocket_state, rssi);
        return;
    }
    float dt = prev_cmd_GNSS.back().TimeStamp - prev_cmd_GNSS.front().TimeStamp;
    uint16_t average_elevation_w = (prev_cmd_GNSS.back().elvation - prev_cmd_GNSS.front().elvation)/dt;
    uint16_t average_bearing_w = (prev_cmd_GNSS.back().bearing - prev_cmd_GNSS.front().bearing)/dt;

    motorController.elevationMotorControl(average_elevation_w>0, abs(average_elevation_w));
    motorController.azimuthMotorControl(average_bearing_w>0, abs(average_bearing_w));
    return;
}

void antenna::signal_Search(int rocket_state, int rssi){
    
}

void antenna::manualControl(){
    
}

