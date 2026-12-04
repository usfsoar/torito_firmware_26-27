#include "bra.h"
//https://www.movable-type.co.uk/scripts/latlong.html
BRA::BRA(){}

double BRA::range(coordinate c1, coordinate c2){
    double lat1 = c1.lat * M_PI / 180.0;
    double lat2 = c2.lat * M_PI / 180.0;
    double lon1 = c1.lon * M_PI / 180.0;
    double lon2 = c2.lon * M_PI / 180.0;
    
    double dlat = lat2 - lat1;
    double dlon = lon2 - lon1;  

    double a = pow(sin(dlat/2), 2) + cos(lat1) * cos(lat2) * pow(sin(dlon/2), 2);
    double c = 2 * atan2(sqrt(a), sqrt(1-a));

    return 6371000 * c; // Return distance in meters
}

double BRA::bearing(coordinate c1, coordinate c2){
    double lat1 = c1.lat * M_PI / 180.0;
    double lat2 = c2.lat * M_PI / 180.0;
    double lon1 = c1.lon * M_PI / 180.0;
    double lon2 = c2.lon * M_PI / 180.0;

    double y = sin(lon2 - lon1) * cos(lat2);
    double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(lon2 - lon1);
    double bearing = atan2(y, x) * 180.0 / M_PI; // Convert to degrees

    return bearing;
}

double BRA::angle(coordinate c1, coordinate c2){
    double distance = BRA::range(c1, c2);
    double alt1 = c1.alt;
    double alt2 = c2.alt;

    double angle = atan2(alt2 - alt1, distance) * 180.0 / M_PI; // Convert to degrees
    return angle; // Return angle in degrees
}