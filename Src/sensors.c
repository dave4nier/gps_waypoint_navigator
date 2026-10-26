#include "sensors.h"

#include "board.h"
#include "vl53l1_api.h"
#include "vl53l1_api_core.h"
#include "vl53l1_platform.h"
#include "ICM_20948_C.h"
#include "AK09916_REGISTERS.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Sensor timing, addresses, and calibration coverage requirements. */
#define GPS_I2C_ADDRESS       0x42U
#define ICM_I2C_ADDRESS       ICM_20948_I2C_ADDR_AD1
#define GPS_LINE_CAPACITY     128U
#define GPS_READ_CHUNK        16U
#define VL53_SAMPLE_PERIOD_MS 60U
#define VL53_POLL_INTERVAL_MS 30U
#define VL53_NO_TARGET_RANGE_MM 4000U
#define IMU_CAL_STATIONARY_SAMPLES 250U
#define IMU_CAL_MIN_COMPASS_SAMPLES 100U
#define IMU_CAL_MIN_HEADING_SPAN 100
#define PI_VALUE              3.14159265358979323846

static VL53L1_Dev_t vl53_device;
static ICM_20948_Device_t icm_device;
static bool vl53_ready;
static bool icm_ready;
static char gps_line[GPS_LINE_CAPACITY];
static uint8_t gps_line_length;
static uint32_t last_range_poll_ms;
static imu_calibration_t imu_calibration = {
    { 0.0F, 0.0F, 0.0F },
    { 0.0F, 0.0F, 0.0F },
    { 0.0F, 0.0F, 0.0F },
    { 1.0F, 1.0F, 1.0F }
};
static double stationary_sum[6];
static uint16_t stationary_sample_count;
static int16_t compass_min[3];
static int16_t compass_max[3];
static uint16_t compass_sample_count;
static int16_t compass_reference_x;
static int16_t compass_reference_y;
static double compass_reference_angle_deg;

/* Read one valid AK09916 sample through the ICM-20948 auxiliary I2C master. */
static bool read_compass_sample(int16_t sample[3])
{
    ICM_20948_AGMT_t measurement;

    if (!icm_ready ||
        (ICM_20948_get_agmt(&icm_device, &measurement) != ICM_20948_Stat_Ok) ||
        ((measurement.magStat1 & 0x01U) == 0U) ||
        ((measurement.magStat2 & 0x08U) != 0U))
    {
        return false;
    }
    sample[0] = measurement.mag.axes.x;
    sample[1] = measurement.mag.axes.y;
    sample[2] = measurement.mag.axes.z;
    return true;
}

static bool sensors_init_failed(const char *stage)
{
    board_uart_write("Sensor init failed: ");
    board_uart_write(stage);
    board_uart_write(".\n");
    return false;
}

static ICM_20948_Status_e icm_write(uint8_t reg, uint8_t *data, uint32_t length, void *user)
{
    uint8_t buffer[17];
    (void)user;
    if ((data == NULL) || (length == 0U) || (length > 16U))
    {
        return ICM_20948_Stat_ParamErr;
    }
    buffer[0] = reg;
    memcpy(&buffer[1], data, length);
    return board_i2c_write(ICM_I2C_ADDRESS, buffer, length + 1U) ?
           ICM_20948_Stat_Ok : ICM_20948_Stat_Err;
}

static ICM_20948_Status_e icm_read(uint8_t reg, uint8_t *data, uint32_t length, void *user)
{
    (void)user;
    if ((data == NULL) || (length == 0U) || (length > 23U))
    {
        return ICM_20948_Stat_ParamErr;
    }
    return board_i2c_read(ICM_I2C_ADDRESS, &reg, 1U, data, length) ?
           ICM_20948_Stat_Ok : ICM_20948_Stat_Err;
}

static const ICM_20948_Serif_t icm_serif = {
    icm_write,
    icm_read,
    NULL
};

/* Configure the magnetometer and auxiliary-master read window. Bounded retries
 * are used for reset and identity transactions to recover the shared bus. */
static bool initialize_magnetometer(void)
{
    uint8_t reset = 0x01U;
    uint8_t mag_id[2] = { 0U, 0U };
    uint8_t master_odr = 0x04U;
    uint8_t mag_mode = (uint8_t)AK09916_mode_cont_100hz;
    uint8_t attempt;
    bool mag_reset_complete = false;

    if (ICM_20948_i2c_master_enable(&icm_device, true) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 magnetometer I2C master enable");
    }
    for (attempt = 0U; attempt < 5U; ++attempt)
    {
        if (ICM_20948_i2c_controller_periph4_txn(&icm_device, MAG_AK09916_I2C_ADDR,
                AK09916_REG_CNTL3, &reset, 1U, false, true) == ICM_20948_Stat_Ok)
        {
            mag_reset_complete = true;
            break;
        }
        if (ICM_20948_i2c_master_reset(&icm_device) != ICM_20948_Stat_Ok)
        {
            return sensors_init_failed("ICM-20948 magnetometer reset");
        }
        board_delay_ms(10U);
    }
    if (!mag_reset_complete)
    {
        return sensors_init_failed("AK09916 magnetometer reset transaction");
    }
    board_delay_ms(10U);

    for (attempt = 0U; attempt < 5U; ++attempt)
    {
        if ((ICM_20948_i2c_controller_periph4_txn(&icm_device, MAG_AK09916_I2C_ADDR,
                 AK09916_REG_WIA1, &mag_id[0], 1U, true, true) == ICM_20948_Stat_Ok) &&
            (ICM_20948_i2c_controller_periph4_txn(&icm_device, MAG_AK09916_I2C_ADDR,
                 AK09916_REG_WIA2, &mag_id[1], 1U, true, true) == ICM_20948_Stat_Ok) &&
            (mag_id[0] == 0x48U) && (mag_id[1] == 0x09U))
        {
            break;
        }
        if (ICM_20948_i2c_master_reset(&icm_device) != ICM_20948_Stat_Ok)
        {
            return sensors_init_failed("AK09916 identity-read bus reset");
        }
        board_delay_ms(10U);
    }
    if (attempt == 5U)
    {
        return sensors_init_failed("AK09916 identity check (expected 0x48, 0x09)");
    }

    if ((ICM_20948_set_bank(&icm_device, 3U) != ICM_20948_Stat_Ok) ||
        (ICM_20948_execute_w(&icm_device, AGB3_REG_I2C_MST_ODR_CONFIG,
                             &master_odr, 1U) != ICM_20948_Stat_Ok) ||
        (ICM_20948_i2c_controller_periph4_txn(&icm_device, MAG_AK09916_I2C_ADDR,
            AK09916_REG_CNTL2, &mag_mode, 1U, false, true) != ICM_20948_Stat_Ok))
    {
        return sensors_init_failed("AK09916 mode configuration");
    }
    board_delay_ms(10U);

    if (ICM_20948_i2c_controller_configure_peripheral(&icm_device, 0U,
        MAG_AK09916_I2C_ADDR, AK09916_REG_ST1, 9U, true, true, false, false, false, 0U) ==
        ICM_20948_Stat_Ok)
    {
        return true;
    }
    return sensors_init_failed("AK09916 continuous-read configuration");
}

static bool initialize_icm(void)
{
    ICM_20948_fss_t full_scale;
    ICM_20948_dlpcfg_t filter;

    if (ICM_20948_init_struct(&icm_device) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 driver setup");
    }
    if (ICM_20948_link_serif(&icm_device, &icm_serif) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 I2C interface setup");
    }
    if (ICM_20948_check_id(&icm_device) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 identity check; configured address is 0x69 (also check 0x68)");
    }
    if (ICM_20948_sw_reset(&icm_device) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 software reset");
    }

    board_delay_ms(250U);
    if (ICM_20948_sleep(&icm_device, false) != ICM_20948_Stat_Ok ||
        ICM_20948_low_power(&icm_device, false) != ICM_20948_Stat_Ok ||
        ICM_20948_set_sample_mode(&icm_device,
            (ICM_20948_InternalSensorID_bm)(ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr),
            ICM_20948_Sample_Mode_Continuous) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 wake-up or sample-mode setup");
    }

    full_scale.a = gpm2;
    full_scale.g = dps250;
    filter.a = acc_d473bw_n499bw;
    filter.g = gyr_d361bw4_n376bw5;
    if (ICM_20948_set_full_scale(&icm_device,
            (ICM_20948_InternalSensorID_bm)(ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr),
            full_scale) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 accelerometer/gyroscope full-scale setup");
    }
    if (ICM_20948_set_dlpf_cfg(&icm_device,
            (ICM_20948_InternalSensorID_bm)(ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr),
            filter) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 accelerometer/gyroscope filter setup");
    }
    if (ICM_20948_enable_dlpf(&icm_device,
            (ICM_20948_InternalSensorID_bm)(ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr),
            true) != ICM_20948_Stat_Ok)
    {
        return sensors_init_failed("ICM-20948 accelerometer/gyroscope DLPF enable");
    }
    if (!initialize_magnetometer())
    {
        return false;
    }

    return true;
}

/* Initialize the ICM/AK09916 first, then reset, configure, and start the
 * VL53L1X ranging state machine. */
bool sensors_init(void)
{
    VL53L1_Error status;
    uint8_t model_id = 0U;
    vl53_device.I2cDevAddr = 0x52U;
    vl53_device.I2cHandle = NULL;

    if (!initialize_icm())
    {
        return false;
    }
    icm_ready = true;

    status = VL53L1_software_reset(&vl53_device);
    if (status == VL53L1_ERROR_NONE)
    {
        status = VL53L1_WaitDeviceBooted(&vl53_device);
    }
    if (status != VL53L1_ERROR_NONE)
    {
        return sensors_init_failed("VL53L1X reset or boot wait (check address 0x29)");
    }
    if ((status == VL53L1_ERROR_NONE) &&
        (VL53L1_RdByte(&vl53_device, 0x010FU, &model_id) == VL53L1_ERROR_NONE) &&
        (model_id == 0xEAU))
    {
        status = VL53L1_DataInit(&vl53_device);
    }
    else
    {
        return sensors_init_failed("VL53L1X model-ID read or check (expected 0xEA at 0x29)");
    }
    if (status == VL53L1_ERROR_NONE)
    {
        status = VL53L1_StaticInit(&vl53_device);
    }
    if (status == VL53L1_ERROR_NONE)
    {
        status = VL53L1_SetDistanceMode(&vl53_device, VL53L1_DISTANCEMODE_LONG);
    }
    if (status == VL53L1_ERROR_NONE)
    {
        status = VL53L1_SetMeasurementTimingBudgetMicroSeconds(&vl53_device, 50000U);
    }
    if (status == VL53L1_ERROR_NONE)
    {
        status = VL53L1_SetInterMeasurementPeriodMilliSeconds(&vl53_device, VL53_SAMPLE_PERIOD_MS);
    }
    if (status == VL53L1_ERROR_NONE)
    {
        status = VL53L1_StartMeasurement(&vl53_device);
    }
    if (status != VL53L1_ERROR_NONE)
    {
        return sensors_init_failed("VL53L1X ranging configuration or start");
    }
    vl53_ready = true;
    last_range_poll_ms = board_millis();
    return true;
}

/* Stationary calibration averages gyro and accelerometer samples; compass
 * calibration records horizontal extrema and a starting heading reference. */
bool sensors_calibration_begin(void)
{
    uint8_t i;
    if (!icm_ready)
    {
        return false;
    }
    for (i = 0U; i < 6U; ++i)
    {
        stationary_sum[i] = 0.0;
    }
    stationary_sample_count = 0U;
    return true;
}

bool sensors_calibration_sample_stationary(bool *complete)
{
    ICM_20948_AGMT_t measurement;
    int16_t sample[6];
    uint8_t i;
    if ((complete == NULL) || !icm_ready ||
        (ICM_20948_get_agmt(&icm_device, &measurement) != ICM_20948_Stat_Ok))
    {
        return false;
    }
    sample[0] = measurement.gyr.axes.x;
    sample[1] = measurement.gyr.axes.y;
    sample[2] = measurement.gyr.axes.z;
    sample[3] = measurement.acc.axes.x;
    sample[4] = measurement.acc.axes.y;
    sample[5] = measurement.acc.axes.z;
    for (i = 0U; i < 6U; ++i)
    {
        stationary_sum[i] += sample[i];
    }
    ++stationary_sample_count;
    *complete = stationary_sample_count >= IMU_CAL_STATIONARY_SAMPLES;
    if (*complete)
    {
        for (i = 0U; i < 3U; ++i)
        {
            imu_calibration.gyro_bias[i] =
                (float)(stationary_sum[i] / stationary_sample_count);
            imu_calibration.accel_bias[i] =
                (float)(stationary_sum[i + 3U] / stationary_sample_count);
        }
        imu_calibration.accel_bias[2] -= 16384.0F;
    }
    return true;
}

bool sensors_calibration_begin_compass(void)
{
    int16_t reference[3];
    uint8_t i;
    if (!read_compass_sample(reference))
    {
        return false;
    }
    for (i = 0U; i < 3U; ++i)
    {
        compass_min[i] = INT16_MAX;
        compass_max[i] = INT16_MIN;
    }
    compass_sample_count = 0U;
    compass_reference_x = reference[0];
    compass_reference_y = reference[1];
    return true;
}

bool sensors_calibration_sample_compass(void)
{
    int16_t sample[3];
    uint8_t i;
    if (!read_compass_sample(sample))
    {
        return false;
    }
    for (i = 0U; i < 3U; ++i)
    {
        if (sample[i] < compass_min[i]) compass_min[i] = sample[i];
        if (sample[i] > compass_max[i]) compass_max[i] = sample[i];
    }
    ++compass_sample_count;
    return true;
}

bool sensors_calibration_finish_compass(imu_calibration_t *calibration)
{
    float span[3];
    float offset[3];
    float scale[3] = { 1.0F, 1.0F, 1.0F };
    float average_span;
    double reference_x;
    double reference_y;
    uint8_t i;
    if ((calibration == NULL) || (compass_sample_count < IMU_CAL_MIN_COMPASS_SAMPLES))
    {
        return false;
    }
    for (i = 0U; i < 3U; ++i)
    {
        span[i] = (float)compass_max[i] - (float)compass_min[i];
        offset[i] =
            ((float)compass_max[i] + (float)compass_min[i]) * 0.5F;
    }
    if ((span[0] < IMU_CAL_MIN_HEADING_SPAN) ||
        (span[1] < IMU_CAL_MIN_HEADING_SPAN))
    {
        return false;
    }
    average_span = (span[0] + span[1]) * 0.5F;
    for (i = 0U; i < 2U; ++i)
    {
        scale[i] = average_span / span[i];
    }
    reference_x = ((double)compass_reference_x - offset[0]) * scale[0];
    reference_y = ((double)compass_reference_y - offset[1]) * scale[1];
    compass_reference_angle_deg = atan2(reference_y, reference_x) *
                                  (180.0 / PI_VALUE);
    for (i = 0U; i < 3U; ++i)
    {
        imu_calibration.mag_offset[i] = offset[i];
        imu_calibration.mag_scale[i] = scale[i];
    }
    *calibration = imu_calibration;
    return true;
}

/* NMEA helpers validate sentence checksums, convert degrees/minutes, and
 * update only fields from recognized GGA/RMC sentences. */
static double nmea_coordinate(const char *value, const char *hemisphere)
{
    char *end;
    double raw = strtod(value, &end);
    double minutes;
    if (end == value)
    {
        return 1000.0;
    }
    double degrees = floor(raw / 100.0);
    minutes = raw - degrees * 100.0;
    if ((*end != '\0') || (hemisphere[0] == '\0') || (hemisphere[1] != '\0') ||
        (minutes < 0.0) || (minutes >= 60.0) ||
        ((hemisphere[0] != 'N') && (hemisphere[0] != 'S') &&
         (hemisphere[0] != 'E') && (hemisphere[0] != 'W')))
    {
        return 1000.0;
    }
    double decimal = degrees + minutes / 60.0;
    if ((hemisphere[0] == 'S') || (hemisphere[0] == 'W'))
    {
        decimal = -decimal;
    }
    return decimal;
}

static bool nmea_valid_checksum(char *line)
{
    char *star = strchr(line, '*');
    uint8_t checksum = 0U;
    char *p;
    char *end;
    long expected;

    if ((line[0] != '$') || (star == NULL) || (strlen(star) < 3U))
    {
        return false;
    }
    for (p = line + 1; p < star; ++p)
    {
        checksum ^= (uint8_t)*p;
    }
    expected = strtol(star + 1, &end, 16);
    if ((end == star + 1) || (checksum != (uint8_t)expected))
    {
        return false;
    }
    *star = '\0';
    return true;
}

static void parse_nmea_sentence(char *line, gps_state_t *gps)
{
    char *fields[20];
    char *cursor;
    uint8_t count = 0U;

    if (!nmea_valid_checksum(line))
    {
        return;
    }
    fields[count++] = line;
    for (cursor = line; (*cursor != '\0') && (count < 20U); ++cursor)
    {
        if (*cursor == ',')
        {
            *cursor = '\0';
            fields[count++] = cursor + 1;
        }
    }

    if ((count >= 7U) &&
        ((strcmp(fields[0], "$GPGGA") == 0) || (strcmp(fields[0], "$GNGGA") == 0)))
    {
        if (((fields[3][0] != 'N') && (fields[3][0] != 'S')) ||
            ((fields[5][0] != 'E') && (fields[5][0] != 'W')))
        {
            gps->fix_valid = false;
            return;
        }
        double latitude = nmea_coordinate(fields[2], fields[3]);
        double longitude = nmea_coordinate(fields[4], fields[5]);
        if ((atoi(fields[6]) > 0) && (latitude >= -90.0) && (latitude <= 90.0) &&
            (longitude >= -180.0) && (longitude <= 180.0))
        {
            gps->latitude_deg = latitude;
            gps->longitude_deg = longitude;
            gps->last_fix_ms = board_millis();
            gps->fix_valid = true;
        }
        else
        {
            gps->fix_valid = false;
        }
    }
    else if ((count >= 9U) &&
             ((strcmp(fields[0], "$GPRMC") == 0) || (strcmp(fields[0], "$GNRMC") == 0)))
    {
        if ((fields[2][0] == 'A') && (fields[8][0] != '\0'))
        {
            char *end;
            double course = strtod(fields[8], &end);
            if ((end != fields[8]) && (*end == '\0') && (course >= 0.0) && (course < 360.0))
            {
                gps->course_deg = course;
                gps->course_valid = true;
            }
        }
        else
        {
            gps->course_valid = false;
        }
    }
}

static void feed_gps_byte(char value, gps_state_t *gps)
{
    if (value == '\n')
    {
        if (gps_line_length > 0U)
        {
            gps_line[gps_line_length] = '\0';
            parse_nmea_sentence(gps_line, gps);
        }
        gps_line_length = 0U;
    }
    else if (value != '\r')
    {
        if (gps_line_length < (GPS_LINE_CAPACITY - 1U))
        {
            gps_line[gps_line_length++] = value;
        }
        else
        {
            gps_line_length = 0U;
        }
    }
}

/* Read a small bounded chunk from the GNSS DDC FIFO each pass, then feed its
 * bytes to the sentence parser without blocking for an entire NMEA message. */
void sensors_poll_gps(gps_state_t *gps)
{
    uint8_t count_register = 0xFDU;
    uint8_t count_data[2];
    uint8_t data_register = 0xFFU;
    uint8_t data[GPS_READ_CHUNK];
    uint16_t available;
    uint8_t amount;
    uint8_t i;
    uint32_t now;

    if (board_i2c_read(GPS_I2C_ADDRESS, &count_register, 1U, count_data, sizeof(count_data)))
    {
        available = (uint16_t)(((uint16_t)count_data[0] << 8) | count_data[1]);
        amount = (available > GPS_READ_CHUNK) ? GPS_READ_CHUNK : (uint8_t)available;
        if ((amount > 0U) &&
            board_i2c_read(GPS_I2C_ADDRESS, &data_register, 1U, data, amount))
        {
            for (i = 0; i < amount; ++i)
            {
                feed_gps_byte((char)data[i], gps);
            }
        }
    }

    now = board_millis();
    if ((uint32_t)(now - gps->last_fix_ms) > 2500U)
    {
        gps->fix_valid = false;
    }
}

/* Validate magnetometer-ready/status bits, apply calibrated hard-iron and
 * scale correction, then express clockwise heading from the captured north. */
bool sensors_read_compass_heading(double *heading_deg, int16_t *mag_x, int16_t *mag_y,
                                  sensors_heading_status_t *status)
{
    ICM_20948_AGMT_t measurement;
    ICM_20948_Status_e read_status;
    double corrected_x;
    double corrected_y;
    double heading;

    if (status != NULL)
    {
        *status = SENSORS_HEADING_OK;
    }
    if (!icm_ready || (heading_deg == NULL) || (mag_x == NULL) || (mag_y == NULL))
    {
        if (status != NULL) *status = SENSORS_HEADING_IMU_FAILURE;
        return false;
    }
    read_status = ICM_20948_get_agmt(&icm_device, &measurement);
    if (read_status != ICM_20948_Stat_Ok)
    {
        if (status != NULL) *status = SENSORS_HEADING_IMU_FAILURE;
        return false;
    }
    if (((measurement.magStat1 & 0x01U) == 0U) ||
        ((measurement.magStat2 & 0x08U) != 0U))
    {
        if (status != NULL) *status = SENSORS_HEADING_COMPASS_FAILURE;
        return false;
    }

    corrected_x = ((double)measurement.mag.axes.x - imu_calibration.mag_offset[0]) *
                  imu_calibration.mag_scale[0];
    corrected_y = ((double)measurement.mag.axes.y - imu_calibration.mag_offset[1]) *
                  imu_calibration.mag_scale[1];
    heading = compass_reference_angle_deg -
              atan2(corrected_y, corrected_x) * (180.0 / PI_VALUE);
    while (heading < 0.0) heading += 360.0;
    while (heading >= 360.0) heading -= 360.0;
    *heading_deg = heading;
    *mag_x = measurement.mag.axes.x;
    *mag_y = measurement.mag.axes.y;
    return true;
}

/* Poll VL53L1X at a rate aligned with its measurement cadence; retain distinct
 * valid, no-target, sensor-status, and bus-restart outcomes for safety logic. */
void sensors_poll_range(range_state_t *range)
{
    uint8_t ready = 0U;
    VL53L1_RangingMeasurementData_t reading;
    uint32_t now = board_millis();
    VL53L1_Error status;

    if (!vl53_ready ||
        ((uint32_t)(now - last_range_poll_ms) < VL53_POLL_INTERVAL_MS))
    {
        return;
    }
    last_range_poll_ms = now;

    status = VL53L1_GetMeasurementDataReady(&vl53_device, &ready);
    if (status != VL53L1_ERROR_NONE)
    {
        range->valid = false;
        range->status_code = 0xFFU;
        (void)VL53L1_ClearInterruptAndStartMeasurement(&vl53_device);
        return;
    }
    if (ready == 0U)
    {
        return;
    }
    if (VL53L1_GetRangingMeasurementData(&vl53_device, &reading) != VL53L1_ERROR_NONE)
    {
        range->valid = false;
        range->status_code = 0xFFU;
        (void)VL53L1_ClearInterruptAndStartMeasurement(&vl53_device);
        return;
    }
    range->last_read_ms = now;
    range->status_code = reading.RangeStatus;
    if ((reading.RangeStatus == VL53L1_RANGESTATUS_RANGE_VALID) ||
        (reading.RangeStatus == VL53L1_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED) ||
        (reading.RangeStatus == VL53L1_RANGESTATUS_RANGE_VALID_MERGED_PULSE))
    {
        range->range_mm = (uint16_t)reading.RangeMilliMeter;
        range->valid = true;
    }
    else if ((reading.RangeStatus == VL53L1_RANGESTATUS_SIGNAL_FAIL) ||
             (reading.RangeStatus == VL53L1_RANGESTATUS_OUTOFBOUNDS_FAIL))
    {
        range->range_mm = VL53_NO_TARGET_RANGE_MM;
        range->valid = true;
    }
    else
    {
        range->valid = false;
    }
    if (VL53L1_ClearInterruptAndStartMeasurement(&vl53_device) != VL53L1_ERROR_NONE)
    {
        range->valid = false;
        range->status_code = 0xFEU;
    }
}
