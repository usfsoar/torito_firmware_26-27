#ifndef BRA_H
#define BRA_H

#include<math.h>

struct{
    double lat;
    double lon;
    double alt;
}typedef coordinate;

struct{
    double bearing;
    double range;
    double angle;

}typedef braVector;

class BRA{
    public:
        BRA();
        double bearing(coordinate c1, coordinate c2);
        double range(coordinate c1, coordinate c2);
        double angle(coordinate c1, coordinate c2);
};


#endif