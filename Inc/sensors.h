#ifndef SENSORS_H
#define SENSORS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    double latitude_deg;
    double longitude_deg;
    uint32_t last_fix_ms;
    bool fix_valid;
    bool course_valid;
    double course_deg;
} gps_state_t;

typedef struct
{
    uint16_t range_mm;
    uint32_t last_read_ms;
    uint8_t status_code;
    bool valid;
} range_state_t;

typedef struct
{
    float gyro_bias[3];
    float accel_bias[3];
    float mag_offset[3];
    float mag_scale[3];
} imu_calibration_t;

typedef enum
{
    SENSORS_HEADING_OK,
    SENSORS_HEADING_IMU_FAILURE,
    SENSORS_HEADING_COMPASS_FAILURE
} sensors_heading_status_t;

bool sensors_init(void);
bool sensors_calibration_begin(void);
bool sensors_calibration_sample_stationary(bool *complete);
bool sensors_calibration_begin_compass(void);
bool sensors_calibration_sample_compass(void);
bool sensors_calibration_finish_compass(imu_calibration_t *calibration);
void sensors_poll_gps(gps_state_t *gps);
bool sensors_read_compass_heading(double *heading_deg, int16_t *mag_x, int16_t *mag_y,
                                  sensors_heading_status_t *status);
void sensors_poll_range(range_state_t *range);

#endif
