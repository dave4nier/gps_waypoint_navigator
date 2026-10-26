#ifndef NAVIGATION_H
#define NAVIGATION_H

#include <stdint.h>

typedef struct
{
    double latitude_deg;
    double longitude_deg;
} waypoint_t;

double navigation_distance_m(double lat1, double lon1, double lat2, double lon2);
double navigation_bearing_deg(double lat1, double lon1, double lat2, double lon2);
double navigation_heading_error_deg(double target_deg, double heading_deg);

#endif
