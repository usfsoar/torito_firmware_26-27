#ifndef ANTENNA_H
#define ANTENNA_H

#include "bra.h"
#include "motor.h"
#include <vector>


struct {
    float elvation;
    float bearing;
    float TimeStamp;
} typedef antennaSetPoint;

class antenna{
    public:
        antenna();
        void GNSS_Tracking(coordinate rocket_pos, coordinate rec_pos, int rocket_state);
        void signal_Recovery(int rocket_state, int rssi);
        void signal_Search(int rocket_state,int rssi);
        void manualControl();
        
    private:
        Controller motorController;
        BRA bra;
        //coordinate rec_pos;
        std::vector<float> elevation_error;
        std::vector<antennaSetPoint> prev_cmd_GNSS;
        int lost_iteration = 0;


};


#endif