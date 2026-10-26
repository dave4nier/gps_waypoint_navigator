#include "navigation.h"

#include <math.h>

/* Spherical Earth approximation used for waypoint distances and bearings. */
#define EARTH_RADIUS_M 6371000.0
#define PI_VALUE       3.14159265358979323846

/* Great-circle distance between two latitude/longitude points. */
double navigation_distance_m(double lat1, double lon1, double lat2, double lon2)
{
    double lat1_rad = lat1 * (PI_VALUE / 180.0);
    double lat2_rad = lat2 * (PI_VALUE / 180.0);
    double delta_lat = (lat2 - lat1) * (PI_VALUE / 180.0);
    double delta_lon = (lon2 - lon1) * (PI_VALUE / 180.0);
    double sin_lat = sin(delta_lat * 0.5);
    double sin_lon = sin(delta_lon * 0.5);
    double a = sin_lat * sin_lat +
               cos(lat1_rad) * cos(lat2_rad) * sin_lon * sin_lon;

    if (a > 1.0)
    {
        a = 1.0;
    }
    return 2.0 * EARTH_RADIUS_M * asin(sqrt(a));
}

/* Initial bearing from the current position to the target, clockwise from
 * north, normalized into [0, 360) degrees. */
double navigation_bearing_deg(double lat1, double lon1, double lat2, double lon2)
{
    double lat1_rad = lat1 * (PI_VALUE / 180.0);
    double lat2_rad = lat2 * (PI_VALUE / 180.0);
    double delta_lon = (lon2 - lon1) * (PI_VALUE / 180.0);
    double y = sin(delta_lon) * cos(lat2_rad);
    double x = cos(lat1_rad) * sin(lat2_rad) -
               sin(lat1_rad) * cos(lat2_rad) * cos(delta_lon);
    double bearing = atan2(y, x) * (180.0 / PI_VALUE);

    if (bearing < 0.0)
    {
        bearing += 360.0;
    }
    return bearing;
}

/* Choose the shortest signed turn from current heading to target bearing. */
double navigation_heading_error_deg(double target_deg, double heading_deg)
{
    double error = target_deg - heading_deg;
    while (error > 180.0)
    {
        error -= 360.0;
    }
    while (error < -180.0)
    {
        error += 360.0;
    }
    return error;
}
