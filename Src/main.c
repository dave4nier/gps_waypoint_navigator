#include "board.h"
#include "navigation.h"
#include "sensors.h"

#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* Control intervals and safety thresholds are expressed in milliseconds,
 * except geographic distances (meters) and sensor range thresholds (mm). */
#define MAX_WAYPOINTS          5U
#define WAYPOINT_RADIUS_M      4.0
#define OBSTACLE_STOP_MM       1000U
#define OBSTACLE_CLEAR_MM      1300U
#define OBSTACLE_CLEAR_TIME_MS 2000U
#define GPS_TIMEOUT_MS         2500U
#define RANGE_TIMEOUT_MS       500U
#define HEADING_TIMEOUT_MS     1000U
#define SENSOR_RECOVERY_TIMEOUT_MS 60000U
#define GPS_LOSS_PAUSE_DELAY_MS 5000U
#define SENSOR_LOSS_PAUSE_DELAY_MS 1000U
#define MOTOR_UPDATE_MS        20U
#define NAV_UPDATE_MS          100U
#define START_DEBOUNCE_MS      30U
#define IMU_CAL_HOLD_MS         3000U
#define IMU_CAL_SAMPLE_MS       20U
#define IMU_CAL_LED_PERIOD_MS   250U
#define MANUAL_HEADING_STEP_DEG 5.0
#define MANUAL_HEADING_GAIN     0.8
#define MANUAL_HEADING_MAX_CORRECTION 20
#define MAX_LINE_LENGTH        112U
#define BLE_COMMAND_IDLE_MS     100U

typedef enum
{
    IMU_CAL_IDLE,
    IMU_CAL_STATIONARY,
    IMU_CAL_WAIT_COMPASS,
    IMU_CAL_COMPASS
} imu_calibration_mode_t;

typedef enum
{
    NAV_READY,
    NAV_RUNNING,
    NAV_OBSTACLE,
    NAV_SENSOR_PAUSED,
    NAV_COMPLETE,
    NAV_FAULT
} navigation_state_t;

typedef enum
{
    SENSOR_FAILURE_NONE,
    SENSOR_FAILURE_GPS,
    SENSOR_FAILURE_RANGE,
    SENSOR_FAILURE_IMU,
    SENSOR_FAILURE_COMPASS
} navigation_sensor_failure_t;

typedef enum
{
    WAYPOINT_ENTRY_IDLE,
    WAYPOINT_ENTRY_LATITUDE,
    WAYPOINT_ENTRY_LONGITUDE
} waypoint_entry_mode_t;

typedef enum
{
    TEST_MODE_OFF,
    TEST_MODE_WAIT_POSITION,
    TEST_MODE_WAIT_ACK,
    TEST_MODE_READY
} test_mode_state_t;

/* Main-loop state: route, latest sensor samples, operator input, and the
 * transient sensor-loss timer are all updated cooperatively in main(). */
static waypoint_t waypoints[MAX_WAYPOINTS];
static uint8_t waypoint_count;
static uint8_t current_waypoint;
static navigation_state_t nav_state = NAV_READY;
static gps_state_t gps;
static range_state_t range;
static double compass_heading_deg;
static bool compass_heading_valid;
static sensors_heading_status_t heading_read_status = SENSORS_HEADING_OK;
static int16_t compass_mag_x;
static int16_t compass_mag_y;
static uint32_t last_heading_ms;
static uint32_t obstacle_clear_since_ms;
static uint32_t last_gps_led_toggle_ms;
static uint32_t sensor_recovery_started_ms;
static navigation_sensor_failure_t sensor_recovery_failure;
static uint32_t sensor_loss_started_ms;
static navigation_sensor_failure_t sensor_loss_failure;
static bool gps_led_on;
static waypoint_entry_mode_t waypoint_entry_mode;
static char coordinate_entry[20];
static uint8_t coordinate_entry_length;
static bool coordinate_entry_negative;
static double pending_latitude;
static test_mode_state_t test_mode_state;
static double test_latitude_deg;
static double test_longitude_deg;
static bool test_calibration_override;
static char command_line[MAX_LINE_LENGTH + 1U];
static uint8_t command_length;
static bool command_overflow;
static char ble_command_line[MAX_LINE_LENGTH + 1U];
static uint8_t ble_command_length;
static bool ble_command_overflow;
static uint32_t ble_last_rx_ms;
static bool ble_ready_reported;
static bool remote_drive_active;
static int16_t remote_left_percent;
static int16_t remote_right_percent;
static bool manual_heading_hold;
static double manual_heading_target_deg;
static bool manual_buttons_active;
static int16_t manual_buttons_left;
static int16_t manual_buttons_right;
static bool sensors_available;
static imu_calibration_mode_t imu_calibration_mode;
static bool imu_calibration_complete;
static uint32_t last_imu_cal_sample_ms;
static uint32_t last_imu_cal_led_ms;

static void start_imu_calibration(void);
static void begin_compass_calibration(void);
static void finish_compass_calibration(void);
static void keypad_calibration_action(void);
static void navigation_start(void);
static bool process_manual_drive_command(char *line);
static void poll_ble_commands(void);
static void manual_heading_capture(void);

/* Central predicates keep start interlocks and status indicators consistent. */
static bool imu_calibration_is_complete(void)
{
    return imu_calibration_complete || test_calibration_override;
}

static bool navigation_route_active(void)
{
    return (nav_state == NAV_RUNNING) || (nav_state == NAV_OBSTACLE) ||
           (nav_state == NAV_SENSOR_PAUSED);
}

/* Shared serial-format and input parsing helpers. */
static void print_numbered_coordinate(char label, double coordinate)
{
    int32_t microdegrees = (int32_t)(coordinate * 1000000.0);
    int32_t absolute_value = (microdegrees < 0) ? -microdegrees : microdegrees;
    char output[40];
    (void)snprintf(output, sizeof(output), "%c%c%ld.%06ld",
                   label, (microdegrees < 0) ? '-' : '+',
                   (long)(absolute_value / 1000000),
                   (long)(absolute_value % 1000000));
    board_uart_write(output);
}

static void print_waypoints(void)
{
    uint8_t i;
    char output[48];
    (void)snprintf(output, sizeof(output), "Waypoints: %u/%u\n",
                   (unsigned)waypoint_count, (unsigned)MAX_WAYPOINTS);
    board_uart_write(output);
    for (i = 0U; i < waypoint_count; ++i)
    {
        (void)snprintf(output, sizeof(output), "%u: ", i + 1U);
        board_uart_write(output);
        print_numbered_coordinate(' ', waypoints[i].latitude_deg);
        board_uart_write(", ");
        print_numbered_coordinate(' ', waypoints[i].longitude_deg);
        board_uart_write("\n");
    }
}

static bool parse_coordinate(char **cursor, double *coordinate, char delimiter)
{
    char *end;
    while ((**cursor == ' ') || (**cursor == '\t'))
    {
        ++*cursor;
    }
    *coordinate = strtod(*cursor, &end);
    if ((end == *cursor) || ((*end != delimiter) && (*end != '\0') &&
                             (*end != ' ') && (*end != '\t')))
    {
        return false;
    }
    *cursor = end;
    if ((delimiter != '\0') && (*end == delimiter))
    {
        ++*cursor;
    }
    while ((**cursor == ' ') || (**cursor == '\t'))
    {
        ++*cursor;
    }
    return true;
}

static void command_add_waypoint(char *arguments)
{
    double latitude;
    double longitude;
    char *cursor = arguments;

    if (navigation_route_active() ||
        (waypoint_entry_mode != WAYPOINT_ENTRY_IDLE))
    {
        board_uart_write("Cannot add waypoint in current mode.\n");
        return;
    }
    if (waypoint_count >= MAX_WAYPOINTS)
    {
        board_uart_write("Waypoint limit reached. Use CLEAR first.\n");
        return;
    }
    if (!parse_coordinate(&cursor, &latitude, ',') ||
        !parse_coordinate(&cursor, &longitude, '\0') ||
    (*cursor != '\0') || !isfinite(latitude) || !isfinite(longitude) ||
    (latitude < -90.0) || (latitude > 90.0) ||
    (longitude < -180.0) || (longitude > 180.0))
    {
        board_uart_write("Use: ADD <latitude>,<longitude>\n");
        return;
    }

    waypoints[waypoint_count].latitude_deg = latitude;
    waypoints[waypoint_count].longitude_deg = longitude;
    ++waypoint_count;
    board_uart_write("Waypoint accepted.\n");
    print_waypoints();
}

static void print_status(void)
{
    char output[22];
    uint32_t range_age = board_millis() - range.last_read_ms;

    if (imu_calibration_mode != IMU_CAL_IDLE)
    {
        board_uart_write("Cal: active\n");
    }
    else if (imu_calibration_complete)
    {
        board_uart_write("Cal: done\n");
    }
    else if (test_calibration_override)
    {
        board_uart_write("Cal: simulated\n");
    }
    else
    {
        board_uart_write("Cal: not run\n");
    }
    if (test_mode_state >= TEST_MODE_WAIT_ACK)
    {
        board_uart_write("GPS: test\n");
    }
    else
    {
        board_uart_write(gps.fix_valid ? "GPS: fix\n" : "GPS: no fix\n");
    }
    if (compass_heading_valid)
    {
        int32_t heading_tenths = (int32_t)(compass_heading_deg * 10.0);
        (void)snprintf(output, sizeof(output), "Hdg: %ld.%ld deg\n",
                       (long)(heading_tenths / 10),
                       (long)(heading_tenths % 10));
        board_uart_write(output);
    }
    else
    {
        board_uart_write("Hdg: unavailable\n");
    }
    if (range.valid && (range_age <= RANGE_TIMEOUT_MS))
    {
        (void)snprintf(output, sizeof(output), "Rng: %u mm %lums\n",
                       (unsigned)range.range_mm, (unsigned long)range_age);
        board_uart_write(output);
    }
    else if ((range.last_read_ms != 0U) && (range_age > RANGE_TIMEOUT_MS))
    {
        (void)snprintf(output, sizeof(output), "Rng: stale %lus\n",
                       (unsigned long)(range_age / 1000U));
        board_uart_write(output);
    }
    else if (range.last_read_ms != 0U)
    {
        if (range.status_code >= 0xFEU)
        {
            (void)snprintf(output, sizeof(output), "Rng: I2C err %lums\n",
                           (unsigned long)range_age);
        }
        else
        {
            (void)snprintf(output, sizeof(output), "Rng: inv s%02X %lums\n",
                           (unsigned)range.status_code, (unsigned long)range_age);
        }
        board_uart_write(output);
    }
    else
    {
        board_uart_write("Rng: unavailable\n");
    }
}

/* Keypad entry is a two-stage latitude/longitude transaction: only commit a
 * waypoint after both coordinates pass validation. */
static void show_coordinate_entry(void)
{
    char value[21];
    const char *name = (waypoint_entry_mode == WAYPOINT_ENTRY_LATITUDE)
                           ? "Latitude" : "Longitude";

    (void)snprintf(value, sizeof(value), "%s%s%s",
                   coordinate_entry_negative ? "-" : "",
                   (coordinate_entry_length > 0U) ? coordinate_entry : "",
                   (coordinate_entry_length == 0U) ? "_" : "");
    board_lcd_show(name, value, "* decimal  D sign", "# next  A status");
}

static void start_waypoint_entry(void)
{
    if (navigation_route_active())
    {
        board_uart_write("Stop navigation before entering a waypoint.\n");
        return;
    }
    if (imu_calibration_mode != IMU_CAL_IDLE)
    {
        board_uart_write("Finish IMU calibration before waypoint entry.\n");
        return;
    }
    if (waypoint_count >= MAX_WAYPOINTS)
    {
        board_uart_write("Waypoint limit reached. Use CLEAR first.\n");
        return;
    }
    waypoint_entry_mode = WAYPOINT_ENTRY_LATITUDE;
    coordinate_entry_length = 0U;
    coordinate_entry[0] = '\0';
    coordinate_entry_negative = false;
    board_uart_write("Keypad waypoint entry: enter latitude; * is decimal, D toggles sign, # continues.\n");
    show_coordinate_entry();
}

static bool finish_coordinate_entry(double *coordinate)
{
    char value[21];
    char *end;

    if (coordinate_entry_length == 0U)
    {
        board_uart_write("Enter digits before pressing #.\n");
        return false;
    }
    (void)snprintf(value, sizeof(value), "%s%s",
                   coordinate_entry_negative ? "-" : "", coordinate_entry);
    *coordinate = strtod(value, &end);
    if ((*end != '\0') || !isfinite(*coordinate))
    {
        board_uart_write("Invalid coordinate; enter it again.\n");
        coordinate_entry_length = 0U;
        coordinate_entry[0] = '\0';
        coordinate_entry_negative = false;
        return false;
    }
    if (((waypoint_entry_mode == WAYPOINT_ENTRY_LATITUDE) &&
         ((*coordinate < -90.0) || (*coordinate > 90.0))) ||
        ((waypoint_entry_mode == WAYPOINT_ENTRY_LONGITUDE) &&
         ((*coordinate < -180.0) || (*coordinate > 180.0))))
    {
        board_uart_write("Coordinate out of range; enter it again.\n");
        coordinate_entry_length = 0U;
        coordinate_entry[0] = '\0';
        coordinate_entry_negative = false;
        return false;
    }
    return true;
}

static void handle_waypoint_entry_key(char key)
{
    if (key >= '0' && key <= '9')
    {
        if (coordinate_entry_length < (sizeof(coordinate_entry) - 1U))
        {
            coordinate_entry[coordinate_entry_length++] = key;
            coordinate_entry[coordinate_entry_length] = '\0';
        }
    }
    else if (key == '*')
    {
        if (strchr(coordinate_entry, '.') == NULL)
        {
            if (coordinate_entry_length == 0U)
            {
                coordinate_entry[coordinate_entry_length++] = '0';
            }
            if (coordinate_entry_length < (sizeof(coordinate_entry) - 1U))
            {
                coordinate_entry[coordinate_entry_length++] = '.';
                coordinate_entry[coordinate_entry_length] = '\0';
            }
        }
    }
    else if (key == 'D')
    {
        coordinate_entry_negative = !coordinate_entry_negative;
    }
    else if (key == '#')
    {
        double coordinate;
        if (!finish_coordinate_entry(&coordinate))
        {
            show_coordinate_entry();
            return;
        }
        if (waypoint_entry_mode == WAYPOINT_ENTRY_LATITUDE)
        {
            pending_latitude = coordinate;
            waypoint_entry_mode = WAYPOINT_ENTRY_LONGITUDE;
            coordinate_entry_length = 0U;
            coordinate_entry[0] = '\0';
            coordinate_entry_negative = false;
            board_uart_write("Latitude accepted; enter longitude and press #.\n");
        }
        else
        {
            waypoints[waypoint_count].latitude_deg = pending_latitude;
            waypoints[waypoint_count].longitude_deg = coordinate;
            ++waypoint_count;
            waypoint_entry_mode = WAYPOINT_ENTRY_IDLE;
            board_uart_write("Waypoint accepted.\n");
            print_waypoints();
            return;
        }
    }
    show_coordinate_entry();
}

/* Diagnostic guidance output exposes the same bearing and heading-error
 * values used by route steering. */
static void print_guidance(void)
{
    char output[96];
    uint32_t now = board_millis();
    uint8_t target_index = navigation_route_active() ?
                           current_waypoint : 0U;
    bool gps_current = gps.fix_valid &&
                       ((uint32_t)(now - gps.last_fix_ms) <= GPS_TIMEOUT_MS);
    bool heading_current = compass_heading_valid &&
                           ((uint32_t)(now - last_heading_ms) <=
                            HEADING_TIMEOUT_MS);

    if (gps_current)
    {
        (void)snprintf(output, sizeof(output), "GPS: %.6f,%.6f\n",
                       gps.latitude_deg, gps.longitude_deg);
    }
    else
    {
        (void)snprintf(output, sizeof(output), "GPS: no fresh fix\n");
    }
    board_uart_write(output);

    if (heading_current)
    {
        (void)snprintf(output, sizeof(output), "Heading: %.1f deg\n",
                       compass_heading_deg);
    }
    else
    {
        (void)snprintf(output, sizeof(output), "Heading: unavailable\n");
    }
    board_uart_write(output);

    if (waypoint_count == 0U)
    {
        board_uart_write("Waypoint: none entered\n");
        return;
    }
    if ((nav_state == NAV_COMPLETE) || (target_index >= waypoint_count))
    {
        board_uart_write("Waypoint: route complete\n");
        return;
    }
    (void)snprintf(output, sizeof(output), "Target: WP %u %.6f,%.6f\n",
                   (unsigned)(target_index + 1U),
                   waypoints[target_index].latitude_deg,
                   waypoints[target_index].longitude_deg);
    board_uart_write(output);

    if (gps_current)
    {
        double bearing = navigation_bearing_deg(
            gps.latitude_deg, gps.longitude_deg,
            waypoints[target_index].latitude_deg,
            waypoints[target_index].longitude_deg);
        if (heading_current)
        {
            double error = navigation_heading_error_deg(
                bearing, compass_heading_deg);
            (void)snprintf(output, sizeof(output),
                           "Bearing: %.1f deg; error: %+.1f\n",
                           bearing, error);
        }
        else
        {
            (void)snprintf(output, sizeof(output), "Bearing: %.1f deg\n",
                           bearing);
        }
        board_uart_write(output);
    }
    else
    {
        board_uart_write("Bearing: unavailable without GPS fix\n");
    }
}

/* Test mode substitutes a stationary GPS fix and optionally calibration
 * status, while retaining live range and compass sensor checks. */
static void stop_navigation(void)
{
    board_motors_stop();
    remote_drive_active = false;
    manual_heading_hold = false;
    nav_state = NAV_READY;
    waypoint_entry_mode = WAYPOINT_ENTRY_IDLE;
    sensor_recovery_failure = SENSOR_FAILURE_NONE;
    sensor_loss_failure = SENSOR_FAILURE_NONE;
    sensor_loss_started_ms = 0U;
    current_waypoint = 0U;
    board_uart_write("Navigation stopped. Motors neutral.\n");
}

static void start_test_mode(bool simulate_calibration)
{
    if (navigation_route_active() || (nav_state != NAV_READY) ||
        (imu_calibration_mode != IMU_CAL_IDLE) ||
        (waypoint_entry_mode != WAYPOINT_ENTRY_IDLE))
    {
        board_uart_write("TEST requires navigation idle; send STOP first.\n");
        return;
    }
    test_mode_state = TEST_MODE_WAIT_POSITION;
    test_calibration_override = simulate_calibration;
    remote_drive_active = false;
    manual_heading_hold = false;
    gps.fix_valid = false;
    board_motors_set_speed_limit(10);
    board_motors_stop();
    board_uart_write("TEST mode: enter simulated GPS position as latitude,longitude.\n");
    if (test_calibration_override)
    {
        board_uart_write("IMU calibration status will be simulated; IMU data remains live.\n");
    }
    board_uart_write("Example: 37.421999,-122.084057\n");
    board_lcd_show("TEST MODE ACTIVE", "Enter GPS position",
                   test_calibration_override ? "Cal: simulated" : "Cal required",
                   "10% motor cap");
}

static bool accept_test_position(char *line)
{
    double latitude;
    double longitude;
    char *cursor = line;

    if (!parse_coordinate(&cursor, &latitude, ',') ||
        !parse_coordinate(&cursor, &longitude, '\0') ||
        (*cursor != '\0') || !isfinite(latitude) || !isfinite(longitude) ||
        (latitude < -90.0) || (latitude > 90.0) ||
        (longitude < -180.0) || (longitude > 180.0))
    {
        board_uart_write("Invalid position; use latitude,longitude.\n");
        board_uart_write("Latitude -90..90, longitude -180..180.\n");
        board_uart_write("Type TEST OFF to cancel test setup.\n");
        return false;
    }

    test_latitude_deg = latitude;
    test_longitude_deg = longitude;
    test_mode_state = TEST_MODE_WAIT_ACK;
    gps.latitude_deg = latitude;
    gps.longitude_deg = longitude;
    gps.fix_valid = true;
    gps.last_fix_ms = board_millis();
    board_uart_write("Simulated GPS position set.\n");
    board_uart_write("WARNING: lift drive wheels before starting; motors capped at 10%.\n");
    board_uart_write("Type ACK to acknowledge and enable navigation start.\n");
    board_lcd_show("WARNING: TEST MODE", "Lift drive wheels", "10% motor limit", "Type ACK on serial");
    return true;
}

static void stop_test_mode(void)
{
    if (navigation_route_active())
    {
        board_uart_write("Send STOP before exiting TEST mode.\n");
        return;
    }
    test_mode_state = TEST_MODE_OFF;
    test_calibration_override = false;
    remote_drive_active = false;
    manual_heading_hold = false;
    gps.fix_valid = false;
    board_motors_set_speed_limit(100);
    board_motors_stop();
    board_uart_write("TEST mode disabled; live GPS restored.\n");
    board_lcd_show("TEST MODE OFF", NULL, NULL, NULL);
}

static void keypad_calibration_action(void)
{
    if (waypoint_entry_mode != WAYPOINT_ENTRY_IDLE)
    {
        waypoint_entry_mode = WAYPOINT_ENTRY_IDLE;
        board_uart_write("Waypoint entry cancelled.\n");
        start_imu_calibration();
    }
    else if (imu_calibration_mode == IMU_CAL_WAIT_COMPASS)
    {
        begin_compass_calibration();
    }
    else if (imu_calibration_mode == IMU_CAL_COMPASS)
    {
        finish_compass_calibration();
    }
    else if (imu_calibration_mode == IMU_CAL_STATIONARY)
    {
        board_uart_write("Stationary IMU capture is still in progress.\n");
    }
    else
    {
        start_imu_calibration();
    }
}

/* Operator interfaces translate keypad events and serial lines into shared
 * commands; state-specific input is handled before general commands. */
static void poll_keypad(void)
{
    char key = board_keypad_get_key();
    if (key == '\0')
    {
        return;
    }
    if (waypoint_entry_mode != WAYPOINT_ENTRY_IDLE)
    {
        if (key == 'A')
        {
            print_status();
            show_coordinate_entry();
        }
        else if (key == 'C')
        {
            waypoint_entry_mode = WAYPOINT_ENTRY_IDLE;
            board_uart_write("Waypoint entry cancelled.\n");
        }
        else if (key == 'B')
        {
            keypad_calibration_action();
        }
        else
        {
            handle_waypoint_entry_key(key);
        }
        return;
    }
    if (key == '1')
    {
        stop_navigation();
    }
    else if (key == 'D')
    {
        navigation_start();
    }
    else if (key == 'A')
    {
        print_status();
    }
    else if (key == 'B')
    {
        keypad_calibration_action();
    }
    else if (key == 'C')
    {
        start_waypoint_entry();
    }
}

static void process_command(char *line)
{
    while ((*line == ' ') || (*line == '\t'))
    {
        ++line;
    }
    if ((strcmp(line, "STOP") == 0) || (strcmp(line, "S") == 0))
    {
        stop_navigation();
        return;
    }
    if (strcmp(line, "START") == 0)
    {
        navigation_start();
        return;
    }
    if (strcmp(line, "CALIBRATE") == 0)
    {
        keypad_calibration_action();
        return;
    }
    if (process_manual_drive_command(line))
    {
        return;
    }
    if (strcmp(line, "TEST OFF") == 0)
    {
        stop_test_mode();
        return;
    }
    if (strcmp(line, "TEST CAL") == 0)
    {
        if (test_mode_state == TEST_MODE_OFF)
        {
            start_test_mode(true);
        }
        else
        {
            board_uart_write("TEST mode is already active; use TEST OFF to exit.\n");
        }
        return;
    }
    if (test_mode_state == TEST_MODE_WAIT_POSITION)
    {
        (void)accept_test_position(line);
        return;
    }
    if (test_mode_state == TEST_MODE_WAIT_ACK)
    {
        if (strcmp(line, "ACK") == 0)
        {
            test_mode_state = TEST_MODE_READY;
            board_uart_write("Test warning acknowledged; navigation start enabled.\n");
            board_lcd_show("TEST MODE READY", "GPS simulated", "10% motor limit", "Press B1 or keypad D");
        }
        else
        {
            board_uart_write("Type ACK to acknowledge test warning, or TEST OFF.\n");
        }
        return;
    }
    if (strcmp(line, "TEST") == 0)
    {
        if (test_mode_state == TEST_MODE_OFF)
        {
            start_test_mode(false);
        }
        else
        {
            board_uart_write("TEST mode is already active; use TEST OFF to exit.\n");
        }
        return;
    }
    if (strncmp(line, "ADD ", 4U) == 0)
    {
        command_add_waypoint(line + 4U);
    }
    else if (strcmp(line, "LIST") == 0)
    {
        print_waypoints();
    }
    else if (strcmp(line, "STATUS") == 0)
    {
        print_status();
    }
    else if (strcmp(line, "GUIDE") == 0)
    {
        print_guidance();
    }
    else if (strcmp(line, "SCAN") == 0)
    {
        uint8_t address;
        bool found = false;
        char output[48];

        if (navigation_route_active())
        {
            board_uart_write("Stop navigation before scanning the I2C bus.\n");
            return;
        }
        board_uart_write("Scanning I2C addresses 0x08-0x77...\n");
        for (address = 0x08U; address <= 0x77U; ++address)
        {
            if (board_i2c_probe(address))
            {
                (void)snprintf(output, sizeof(output),
                               "I2C device found at 0x%02X.\n", (unsigned)address);
                board_uart_write(output);
                found = true;
            }
        }
        if (!found)
        {
            board_uart_write("No I2C devices acknowledged.\n");
        }
        board_uart_write("I2C scan complete.\n");
    }
    else if (strcmp(line, "CLEAR") == 0)
    {
        if (navigation_route_active())
        {
            board_uart_write("Stop navigation before clearing waypoints.\n");
            return;
        }
        waypoint_entry_mode = WAYPOINT_ENTRY_IDLE;
        waypoint_count = 0U;
        current_waypoint = 0U;
        nav_state = NAV_READY;
        remote_drive_active = false;
        manual_heading_hold = false;
        sensor_recovery_failure = SENSOR_FAILURE_NONE;
        board_motors_stop();
        board_uart_write("Waypoint list cleared.\n");
    }
    else if (strcmp(line, "HELP") == 0)
    {
        board_uart_write("ADD <lat>,<lon> | LIST | STATUS | GUIDE | TEST [CAL] | ACK | TEST OFF\n");
        board_uart_write("DRIVE <left>,<right> | FORWARD [0-100] | REVERSE [0-100]\n");
        board_uart_write("LEFT [0-100] | RIGHT [0-100] | SCAN | CLEAR | STOP | HELP\n");
        board_uart_write("FASTER / SLOWER adjusts active manual drive by 5%.\n");
        board_uart_write("Forward/reverse holds heading; moving LEFT/RIGHT turns 5 deg.\n");
        board_uart_write("CALIBRATE maps to keypad B; START maps to keypad D.\n");
        board_uart_write("BLE buttons: F/B/L/R drive; S stops navigation.\n");
        board_uart_write("B1 or keypad D starts route; hold B1 or keypad B calibrates.\n");
        board_uart_write("Keypad A=status C=waypoint 1=STOP; *=decimal D=sign in entry.\n");
        board_uart_write("Indoor test: TEST [CAL], enter lat,lon, ACK; TEST OFF exits.\n");
    }
    else if (*line != '\0')
    {
        board_uart_write("Unknown command. Type HELP.\n");
    }
}

static void poll_serial_commands(void)
{
    char value;

    if (board_uart_take_overrun())
    {
        command_length = 0U;
        command_overflow = false;
        board_uart_write("UART RX overflow; retry command.\n");
        return;
    }

    while (board_uart_read_char(&value))
    {
        if ((value == '\r') || (value == '\n'))
        {
            if (command_overflow)
            {
                board_uart_write("Command too long; discarded.\n");
            }
            else if (command_length > 0U)
            {
                command_line[command_length] = '\0';
                process_command(command_line);
            }
            command_length = 0U;
            command_overflow = false;
        }
        else if (!command_overflow)
        {
            if (command_length < MAX_LINE_LENGTH)
            {
                command_line[command_length++] = value;
            }
            else
            {
                command_overflow = true;
                command_length = 0U;
            }
        }
    }
}

static bool parse_drive_speed(const char *arguments, int16_t *speed)
{
    char *end;
    long parsed;

    while ((*arguments == ' ') || (*arguments == '\t'))
    {
        ++arguments;
    }
    if (*arguments == '\0')
    {
        *speed = 100;
        return true;
    }
    parsed = strtol(arguments, &end, 10);
    while ((*end == ' ') || (*end == '\t'))
    {
        ++end;
    }
    if ((end == arguments) || (*end != '\0') || (parsed < 0L) ||
        (parsed > 100L))
    {
        return false;
    }
    *speed = (int16_t)parsed;
    return true;
}

static bool parse_drive_pair(char *arguments, int16_t *left, int16_t *right)
{
    char *cursor = arguments;
    char *end;
    long parsed_left;
    long parsed_right;

    while ((*cursor == ' ') || (*cursor == '\t'))
    {
        ++cursor;
    }
    parsed_left = strtol(cursor, &end, 10);
    if (end == cursor)
    {
        return false;
    }
    cursor = end;
    while ((*cursor == ' ') || (*cursor == '\t'))
    {
        ++cursor;
    }
    if (*cursor++ != ',')
    {
        return false;
    }
    while ((*cursor == ' ') || (*cursor == '\t'))
    {
        ++cursor;
    }
    parsed_right = strtol(cursor, &end, 10);
    if (end == cursor)
    {
        return false;
    }
    cursor = end;
    while ((*cursor == ' ') || (*cursor == '\t'))
    {
        ++cursor;
    }
    if ((*cursor != '\0') || (parsed_left < -100L) ||
        (parsed_left > 100L) || (parsed_right < -100L) ||
        (parsed_right > 100L))
    {
        return false;
    }
    *left = (int16_t)parsed_left;
    *right = (int16_t)parsed_right;
    return true;
}

static bool manual_drive_allowed(void)
{
    if ((nav_state != NAV_READY) ||
        (imu_calibration_mode != IMU_CAL_IDLE) ||
        (waypoint_entry_mode != WAYPOINT_ENTRY_IDLE) ||
        ((test_mode_state != TEST_MODE_OFF) &&
         (test_mode_state != TEST_MODE_READY)))
    {
        board_uart_write("Manual drive requires idle navigation and completed setup.\n");
        return false;
    }
    return true;
}

static bool request_manual_drive(int16_t left, int16_t right)
{
    if (!manual_drive_allowed())
    {
        return false;
    }
    remote_left_percent = left;
    remote_right_percent = right;
    remote_drive_active = true;
    board_motors_set(left, right);
    return true;
}

static bool manual_heading_is_fresh(uint32_t now)
{
    return compass_heading_valid &&
           ((uint32_t)(now - last_heading_ms) <= HEADING_TIMEOUT_MS);
}

static void manual_heading_capture(void)
{
    if (manual_heading_is_fresh(board_millis()))
    {
        manual_heading_target_deg = compass_heading_deg;
        manual_heading_hold = true;
    }
    else
    {
        manual_heading_hold = false;
        board_uart_write("Compass heading unavailable; manual drive is open loop.\n");
    }
}

static bool manual_drive_is_translating(void)
{
    int16_t left = remote_drive_active ? remote_left_percent :
                   (manual_buttons_active ? manual_buttons_left : 0);
    int16_t right = remote_drive_active ? remote_right_percent :
                    (manual_buttons_active ? manual_buttons_right : 0);

    return (left != 0) && (right != 0) &&
           (((left > 0) && (right > 0)) ||
            ((left < 0) && (right < 0)));
}

static bool manual_heading_step(int direction)
{
    uint32_t now = board_millis();

    if (!manual_heading_is_fresh(now))
    {
        manual_heading_hold = false;
        board_uart_write("Compass heading unavailable; cannot apply a 5-degree turn.\n");
        return false;
    }
    if (!manual_heading_hold)
    {
        manual_heading_target_deg = compass_heading_deg;
        manual_heading_hold = true;
    }
    manual_heading_target_deg +=
        (direction > 0) ? MANUAL_HEADING_STEP_DEG : -MANUAL_HEADING_STEP_DEG;
    if (manual_heading_target_deg >= 360.0)
    {
        manual_heading_target_deg -= 360.0;
    }
    else if (manual_heading_target_deg < 0.0)
    {
        manual_heading_target_deg += 360.0;
    }
    return true;
}

static int16_t clamp_motor_percent(int16_t value)
{
    if (value > 100)
    {
        return 100;
    }
    if (value < -100)
    {
        return -100;
    }
    return value;
}

static void manual_heading_set_motors(int16_t left, int16_t right)
{
    int16_t correction = 0;
    int16_t maximum_correction;
    int16_t left_magnitude;
    int16_t right_magnitude;
    double heading_error;

    if (manual_heading_hold && manual_heading_is_fresh(board_millis()) &&
        (left != 0) && (right != 0) &&
        (((left > 0) && (right > 0)) || ((left < 0) && (right < 0))))
    {
        heading_error = navigation_heading_error_deg(
            manual_heading_target_deg, compass_heading_deg);
        correction = (int16_t)(heading_error * MANUAL_HEADING_GAIN);
        if (correction > MANUAL_HEADING_MAX_CORRECTION)
        {
            correction = MANUAL_HEADING_MAX_CORRECTION;
        }
        else if (correction < -MANUAL_HEADING_MAX_CORRECTION)
        {
            correction = -MANUAL_HEADING_MAX_CORRECTION;
        }

        left_magnitude = (left < 0) ? (int16_t)-left : left;
        right_magnitude = (right < 0) ? (int16_t)-right : right;
        maximum_correction = (left_magnitude < right_magnitude) ?
                             left_magnitude : right_magnitude;
        if (correction > maximum_correction)
        {
            correction = maximum_correction;
        }
        else if (correction < -maximum_correction)
        {
            correction = (int16_t)-maximum_correction;
        }
        if (left < 0)
        {
            correction = (int16_t)-correction;
        }
    }
    board_motors_set(clamp_motor_percent((int16_t)(left + correction)),
                     clamp_motor_percent((int16_t)(right - correction)));
}

static int16_t adjust_drive_speed(int16_t value, bool increase)
{
    int16_t magnitude = (value < 0) ? (int16_t)-value : value;

    if (increase)
    {
        if (magnitude < 100)
        {
            magnitude = (magnitude > 95) ? 100 :
                        (int16_t)(magnitude + 5);
        }
    }
    else if (magnitude > 0)
    {
        magnitude = (magnitude < 5) ? 0 :
                    (int16_t)(magnitude - 5);
    }

    return (value < 0) ? (int16_t)-magnitude : magnitude;
}

static bool process_manual_drive_command(char *line)
{
    const char *arguments = NULL;
    bool increase_speed;
    bool moving_forward_or_reverse;
    int turn_direction = 0;
    int16_t speed;
    int16_t left;
    int16_t right;

    if ((strcmp(line, "FASTER") == 0) || (strcmp(line, "SLOWER") == 0))
    {
        increase_speed = (strcmp(line, "FASTER") == 0);
        if (!remote_drive_active ||
            ((remote_left_percent == 0) && (remote_right_percent == 0)))
        {
            board_uart_write("Start a nonzero manual drive command before adjusting speed.\n");
            return true;
        }
        left = adjust_drive_speed(remote_left_percent, increase_speed);
        right = adjust_drive_speed(remote_right_percent, increase_speed);
        if (request_manual_drive(left, right))
        {
            char output[64];
            (void)snprintf(output, sizeof(output),
                           "Manual speed adjusted: left %d%%, right %d%%.\n",
                           (int)left, (int)right);
            board_uart_write(output);
        }
        return true;
    }
    else if ((strcmp(line, "FORWARD") == 0) ||
        (strncmp(line, "FORWARD ", 8U) == 0) || (strcmp(line, "F") == 0))
    {
        arguments = (strcmp(line, "FORWARD") == 0 || strcmp(line, "F") == 0)
                        ? "" : line + 8U;
        if (!parse_drive_speed(arguments, &speed))
        {
            board_uart_write("Use: FORWARD [0-100]\n");
            return true;
        }
        left = speed;
        right = speed;
    }
    else if ((strcmp(line, "REVERSE") == 0) ||
             (strncmp(line, "REVERSE ", 8U) == 0) || (strcmp(line, "B") == 0))
    {
        arguments = (strcmp(line, "REVERSE") == 0 || strcmp(line, "B") == 0)
                        ? "" : line + 8U;
        if (!parse_drive_speed(arguments, &speed))
        {
            board_uart_write("Use: REVERSE [0-100]\n");
            return true;
        }
        left = (int16_t)-speed;
        right = (int16_t)-speed;
    }
    else if ((strcmp(line, "LEFT") == 0) ||
             (strncmp(line, "LEFT ", 5U) == 0) || (strcmp(line, "L") == 0))
    {
        turn_direction = -1;
        arguments = (strcmp(line, "LEFT") == 0 || strcmp(line, "L") == 0)
                        ? "" : line + 5U;
        if (!parse_drive_speed(arguments, &speed))
        {
            board_uart_write("Use: LEFT [0-100]\n");
            return true;
        }
        left = (int16_t)-speed;
        right = speed;
    }
    else if ((strcmp(line, "RIGHT") == 0) ||
             (strncmp(line, "RIGHT ", 6U) == 0) || (strcmp(line, "R") == 0))
    {
        turn_direction = 1;
        arguments = (strcmp(line, "RIGHT") == 0 || strcmp(line, "R") == 0)
                        ? "" : line + 6U;
        if (!parse_drive_speed(arguments, &speed))
        {
            board_uart_write("Use: RIGHT [0-100]\n");
            return true;
        }
        left = speed;
        right = (int16_t)-speed;
    }
    else if (strncmp(line, "DRIVE ", 6U) == 0)
    {
        if (!parse_drive_pair(line + 6U, &left, &right))
        {
            board_uart_write("Use: DRIVE <-100..100>,<-100..100>\n");
            return true;
        }
    }
    else
    {
        return false;
    }

    if (turn_direction != 0)
    {
        moving_forward_or_reverse = manual_drive_is_translating();
        if (moving_forward_or_reverse)
        {
            if (!manual_drive_allowed())
            {
                return true;
            }
            if (manual_heading_step(turn_direction))
            {
                char output[72];
                (void)snprintf(output, sizeof(output),
                               "Manual heading target: %.1f degrees.\n",
                               manual_heading_target_deg);
                board_uart_write(output);
            }
            return true;
        }
        manual_heading_hold = false;
    }
    else if (((strcmp(line, "FORWARD") == 0) ||
              (strncmp(line, "FORWARD ", 8U) == 0) ||
              (strcmp(line, "F") == 0) ||
              (strcmp(line, "REVERSE") == 0) ||
              (strncmp(line, "REVERSE ", 8U) == 0) ||
              (strcmp(line, "B") == 0)) && (speed > 0))
    {
        manual_heading_capture();
    }
    else if ((strncmp(line, "DRIVE ", 6U) == 0) &&
             (left != 0) && (left == right))
    {
        manual_heading_capture();
    }
    else
    {
        manual_heading_hold = false;
    }

    if (request_manual_drive(left, right))
    {
        board_uart_write("Manual motor command accepted.\n");
    }
    return true;
}

static void poll_ble_commands(void)
{
    char value;
    uint32_t now;

    if (!board_ble_is_ready())
    {
        return;
    }
    if (board_ble_take_overrun())
    {
        ble_command_length = 0U;
        ble_command_overflow = false;
        board_uart_write("BLE RX overflow; retry command.\n");
        return;
    }

    while (board_ble_read_char(&value))
    {
        ble_last_rx_ms = board_millis();
        if ((value == '\r') || (value == '\n'))
        {
            if (ble_command_overflow)
            {
                board_uart_write("BLE command too long; discarded.\n");
            }
            else if (ble_command_length > 0U)
            {
                ble_command_line[ble_command_length] = '\0';
                process_command(ble_command_line);
            }
            ble_command_length = 0U;
            ble_command_overflow = false;
        }
        else if (!ble_command_overflow)
        {
            if (ble_command_length < MAX_LINE_LENGTH)
            {
                ble_command_line[ble_command_length++] = value;
            }
            else
            {
                ble_command_overflow = true;
                ble_command_length = 0U;
            }
        }
    }

    now = board_millis();
    if (((ble_command_length > 0U) || ble_command_overflow) &&
        ((uint32_t)(now - ble_last_rx_ms) >= BLE_COMMAND_IDLE_MS))
    {
        if (ble_command_overflow)
        {
            board_uart_write("BLE command too long; discarded.\n");
        }
        else
        {
            ble_command_line[ble_command_length] = '\0';
            process_command(ble_command_line);
        }
        ble_command_length = 0U;
        ble_command_overflow = false;
    }
}

/* Starting a route is gated by waypoint, calibration/test acknowledgement,
 * and current data from all required sensors. */
static void navigation_start(void)
{
    if (waypoint_entry_mode != WAYPOINT_ENTRY_IDLE)
    {
        board_uart_write("Finish or cancel waypoint entry before starting navigation.\n");
        return;
    }
    if ((test_mode_state != TEST_MODE_OFF) &&
        (test_mode_state != TEST_MODE_READY))
    {
        board_uart_write("Complete TEST position and type ACK before starting.\n");
        return;
    }
    if (navigation_route_active())
    {
        board_uart_write("Navigation is already active or paused.\n");
        return;
    }
    if (waypoint_count == 0U)
    {
        board_uart_write("Enter at least one waypoint before starting.\n");
        return;
    }
    if (!imu_calibration_is_complete())
    {
        board_uart_write("Start refused: calibrate IMU or use TEST CAL.\n");
        return;
    }
    if (!gps.fix_valid ||
        ((uint32_t)(board_millis() - gps.last_fix_ms) > GPS_TIMEOUT_MS) ||
        !compass_heading_valid ||
        !range.valid ||
        ((uint32_t)(board_millis() - range.last_read_ms) > RANGE_TIMEOUT_MS))
    {
        board_uart_write("Start refused: waiting for GPS fix, compass, and range data.\n");
        return;
    }
    board_motors_stop();
    remote_drive_active = false;
    manual_heading_hold = false;
    current_waypoint = 0U;
    nav_state = NAV_RUNNING;
    obstacle_clear_since_ms = 0U;
    sensor_recovery_failure = SENSOR_FAILURE_NONE;
    sensor_loss_failure = SENSOR_FAILURE_NONE;
    sensor_loss_started_ms = 0U;
    board_uart_write("Route started.\n");
}

/* IMU calibration is staged: stationary gyro/accelerometer capture, followed
 * by a north-referenced horizontal magnetometer sweep. */
static void start_imu_calibration(void)
{
    if (nav_state != NAV_READY)
    {
        board_uart_write("IMU calibration requires idle mode. Send STOP first.\n");
        return;
    }
    if (!sensors_available)
    {
        board_uart_write("IMU calibration unavailable: sensor initialization failed.\n");
        return;
    }
    if (!sensors_calibration_begin())
    {
        board_uart_write("IMU calibration could not start.\n");
        return;
    }
    board_motors_stop();
    remote_drive_active = false;
    manual_heading_hold = false;
    manual_buttons_active = false;
    imu_calibration_mode = IMU_CAL_STATIONARY;
    imu_calibration_complete = false;
    last_imu_cal_sample_ms = board_millis();
    board_status_led_set(false);
    board_uart_write("Point rover toward true north before starting; keep it level and still.\n");
    board_uart_write("IMU calibration started. Keep the rover still and level for 5 seconds.\n");
    board_uart_write("When LD1 turns solid, press keypad B for compass calibration.\n");
}

static void begin_compass_calibration(void)
{
    if (!sensors_calibration_begin_compass())
    {
        board_uart_write("Could not begin compass calibration.\n");
        return;
    }
    imu_calibration_mode = IMU_CAL_COMPASS;
    last_imu_cal_sample_ms = board_millis();
    last_imu_cal_led_ms = last_imu_cal_sample_ms;
    board_status_led_set(true);
    board_uart_write("North reference captured. Keep rover level and rotate clockwise 360 degrees.\n");
    board_uart_write("LD1 flashes. Press keypad B after a full level rotation to finish.\n");
}

static void finish_compass_calibration(void)
{
    imu_calibration_t calibration;
    char output[112];
    if (!sensors_calibration_finish_compass(&calibration))
    {
        board_uart_write("Compass coverage insufficient. Keep rotating level, then press B again.\n");
        return;
    }

    imu_calibration_mode = IMU_CAL_IDLE;
    imu_calibration_complete = true;
    board_status_led_set(true);
    board_uart_write("IMU calibration complete (RAM only; lost on reset).\n");
    (void)snprintf(output, sizeof(output), "Gyro bias raw: %.1f, %.1f, %.1f\n",
                   calibration.gyro_bias[0], calibration.gyro_bias[1],
                   calibration.gyro_bias[2]);
    board_uart_write(output);
    (void)snprintf(output, sizeof(output), "Accel bias raw: %.1f, %.1f, %.1f\n",
                   calibration.accel_bias[0], calibration.accel_bias[1],
                   calibration.accel_bias[2]);
    board_uart_write(output);
    (void)snprintf(output, sizeof(output), "Mag offset raw: %.1f, %.1f, %.1f\n",
                   calibration.mag_offset[0], calibration.mag_offset[1],
                   calibration.mag_offset[2]);
    board_uart_write(output);
    (void)snprintf(output, sizeof(output), "Mag scale: %.3f, %.3f, %.3f\n",
                   calibration.mag_scale[0], calibration.mag_scale[1],
                   calibration.mag_scale[2]);
    board_uart_write(output);
}

/* B1 is short-press start and long-press calibration; debounce prevents
 * contact bounce from issuing multiple actions. */
static void update_start_button(void)
{
    static bool stable_pressed;
    static bool candidate_pressed;
    static bool press_consumed;
    static uint32_t candidate_since_ms;
    static uint32_t press_started_ms;
    bool pressed = board_start_button_pressed();
    uint32_t now = board_millis();

    if (pressed != candidate_pressed)
    {
        candidate_pressed = pressed;
        candidate_since_ms = now;
    }
    else if ((pressed != stable_pressed) &&
             ((uint32_t)(now - candidate_since_ms) >= START_DEBOUNCE_MS))
    {
        stable_pressed = pressed;
        if (stable_pressed)
        {
            press_started_ms = now;
            press_consumed = false;
        }
        else
        {
            uint32_t press_duration = now - press_started_ms;
            if ((imu_calibration_mode == IMU_CAL_IDLE) && !press_consumed &&
                (press_duration < IMU_CAL_HOLD_MS))
            {
                if (waypoint_entry_mode == WAYPOINT_ENTRY_IDLE)
                {
                    navigation_start();
                }
            }
            press_consumed = false;
        }
    }
    if (stable_pressed && !press_consumed &&
        (imu_calibration_mode == IMU_CAL_IDLE) &&
        (waypoint_entry_mode == WAYPOINT_ENTRY_IDLE) &&
        ((uint32_t)(now - press_started_ms) >= IMU_CAL_HOLD_MS))
    {
        press_consumed = true;
        start_imu_calibration();
    }
}

static void update_imu_calibration(void)
{
    uint32_t now = board_millis();
    if (imu_calibration_mode == IMU_CAL_STATIONARY)
    {
        bool complete = false;
        if ((uint32_t)(now - last_imu_cal_sample_ms) >= IMU_CAL_SAMPLE_MS)
        {
            last_imu_cal_sample_ms = now;
            if (!sensors_calibration_sample_stationary(&complete))
            {
                imu_calibration_mode = IMU_CAL_IDLE;
                board_status_led_set(false);
                board_uart_write("IMU calibration aborted: accelerometer/gyro read failed.\n");
            }
            else if (complete)
            {
                imu_calibration_mode = IMU_CAL_WAIT_COMPASS;
                board_status_led_set(true);
                board_uart_write("Stationary capture done. Press keypad B for compass calibration.\n");
            }
        }
    }
    else if (imu_calibration_mode == IMU_CAL_COMPASS)
    {
        if ((uint32_t)(now - last_imu_cal_sample_ms) >= IMU_CAL_SAMPLE_MS)
        {
            last_imu_cal_sample_ms = now;
            (void)sensors_calibration_sample_compass();
        }
        if ((uint32_t)(now - last_imu_cal_led_ms) >= IMU_CAL_LED_PERIOD_MS)
        {
            static bool led_on;
            last_imu_cal_led_ms = now;
            led_on = !led_on;
            board_status_led_set(led_on);
        }
    }
    if (imu_calibration_mode != IMU_CAL_IDLE)
    {
        board_motors_stop();
    }
}

/* Sensor faults first stop motion, then allow timed recovery before latching. */
static void set_navigation_fault(const char *message)
{
    board_motors_stop();
    sensor_recovery_failure = SENSOR_FAILURE_NONE;
    if (nav_state != NAV_FAULT)
    {
        nav_state = NAV_FAULT;
        board_uart_write(message);
    }
}

static navigation_sensor_failure_t sensor_failure_now(uint32_t now)
{
    if (!gps.fix_valid || ((uint32_t)(now - gps.last_fix_ms) > GPS_TIMEOUT_MS))
    {
        return SENSOR_FAILURE_GPS;
    }
    if (!range.valid || ((uint32_t)(now - range.last_read_ms) > RANGE_TIMEOUT_MS))
    {
        return SENSOR_FAILURE_RANGE;
    }
    if (!compass_heading_valid ||
        ((uint32_t)(now - last_heading_ms) > HEADING_TIMEOUT_MS))
    {
        return (heading_read_status == SENSORS_HEADING_IMU_FAILURE)
                   ? SENSOR_FAILURE_IMU : SENSOR_FAILURE_COMPASS;
    }
    return SENSOR_FAILURE_NONE;
}

static uint32_t sensor_loss_pause_delay(navigation_sensor_failure_t failure)
{
    return (failure == SENSOR_FAILURE_GPS) ?
           GPS_LOSS_PAUSE_DELAY_MS : SENSOR_LOSS_PAUSE_DELAY_MS;
}

static const char *sensor_failure_name(navigation_sensor_failure_t failure)
{
    switch (failure)
    {
        case SENSOR_FAILURE_GPS:
            return "GPS";
        case SENSOR_FAILURE_RANGE:
            return "range";
        case SENSOR_FAILURE_IMU:
            return "IMU";
        case SENSOR_FAILURE_COMPASS:
            return "compass";
        default:
            return "unknown";
    }
}

static void pause_for_sensor_recovery(navigation_sensor_failure_t failure,
                                      uint32_t now)
{
    char message[96];

    board_motors_stop();
    if (nav_state != NAV_SENSOR_PAUSED || sensor_recovery_failure != failure)
    {
        if (nav_state == NAV_OBSTACLE)
        {
            obstacle_clear_since_ms = 0U;
        }
        nav_state = NAV_SENSOR_PAUSED;
        sensor_recovery_failure = failure;
        sensor_recovery_started_ms = now;
        (void)snprintf(message, sizeof(message),
                       "%s unavailable; navigation paused, retrying.\n",
                       sensor_failure_name(failure));
        board_uart_write(message);
        return;
    }
    if ((uint32_t)(now - sensor_recovery_started_ms) >=
        SENSOR_RECOVERY_TIMEOUT_MS)
    {
        (void)snprintf(message, sizeof(message),
                       "%s not restored in 60s; navigation fault latched.\n",
                       sensor_failure_name(failure));
        set_navigation_fault(message);
        board_lcd_show("Sensor fault latched", sensor_failure_name(failure),
                       "Press B1 to restart", NULL);
    }
}

static void manual_drive(void)
{
    bool pressed[4];
    bool any_pressed;
    int16_t left = 0;
    int16_t right = 0;

    board_read_manual_buttons(pressed);
    if (pressed[0] != pressed[1])
    {
        left = pressed[0] ? 100 : -100;
    }
    if (pressed[2] != pressed[3])
    {
        right = pressed[2] ? 100 : -100;
    }
    any_pressed = pressed[0] || pressed[1] || pressed[2] || pressed[3];
    if (any_pressed)
    {
        remote_drive_active = false;
        if ((left != 0) && (left == right))
        {
            if (!manual_buttons_active ||
                (left != manual_buttons_left) ||
                (right != manual_buttons_right))
            {
                manual_heading_capture();
            }
        }
        else
        {
            manual_heading_hold = false;
        }
        manual_buttons_active = true;
        manual_buttons_left = left;
        manual_buttons_right = right;
    }
    else
    {
        manual_buttons_active = false;
        if (!remote_drive_active)
        {
            manual_heading_hold = false;
        }
    }
    if (remote_drive_active)
    {
        manual_heading_set_motors(remote_left_percent, remote_right_percent);
    }
    else
    {
        manual_heading_set_motors(left, right);
    }
}

/* Navigation validates freshness, applies obstacle/recovery states, advances
 * reached waypoints, then turns toward the active target using forward-only
 * steering commands. */
static void update_navigation(void)
{
    uint32_t now = board_millis();
    navigation_sensor_failure_t sensor_failure;
    double distance;
    double bearing;
    double heading_error;
    int16_t motor1;
    int16_t motor2;

    if ((nav_state != NAV_RUNNING) && (nav_state != NAV_OBSTACLE) &&
        (nav_state != NAV_SENSOR_PAUSED))
    {
        return;
    }
    sensor_failure = sensor_failure_now(now);
    if (sensor_failure != SENSOR_FAILURE_NONE)
    {
        board_motors_stop();
        if (sensor_loss_failure != sensor_failure)
        {
            sensor_loss_failure = sensor_failure;
            sensor_loss_started_ms = now;
        }
        if ((uint32_t)(now - sensor_loss_started_ms) >=
            sensor_loss_pause_delay(sensor_failure))
        {
            pause_for_sensor_recovery(sensor_failure, now);
        }
        return;
    }
    sensor_loss_failure = SENSOR_FAILURE_NONE;
    sensor_loss_started_ms = 0U;
    if (nav_state == NAV_SENSOR_PAUSED)
    {
        nav_state = NAV_RUNNING;
        sensor_recovery_failure = SENSOR_FAILURE_NONE;
        board_uart_write("Sensor data restored; resuming route.\n");
    }

    if (range.range_mm <= OBSTACLE_STOP_MM)
    {
        board_motors_stop();
        if (nav_state != NAV_OBSTACLE)
        {
            nav_state = NAV_OBSTACLE;
            obstacle_clear_since_ms = 0U;
            board_uart_write("Obstacle detected; motors stopped. Waiting for a clear path.\n");
        }
        return;
    }
    if (nav_state == NAV_OBSTACLE)
    {
        if (range.range_mm >= OBSTACLE_CLEAR_MM)
        {
            if (obstacle_clear_since_ms == 0U)
            {
                obstacle_clear_since_ms = now;
            }
            else if ((uint32_t)(now - obstacle_clear_since_ms) >= OBSTACLE_CLEAR_TIME_MS)
            {
                nav_state = NAV_RUNNING;
                board_uart_write("Path clear; resuming route.\n");
            }
        }
        else
        {
            obstacle_clear_since_ms = 0U;
        }
        board_motors_stop();
        return;
    }

    distance = navigation_distance_m(gps.latitude_deg, gps.longitude_deg,
                                     waypoints[current_waypoint].latitude_deg,
                                     waypoints[current_waypoint].longitude_deg);
    if (distance <= WAYPOINT_RADIUS_M)
    {
        ++current_waypoint;
        board_motors_stop();
        if (current_waypoint >= waypoint_count)
        {
            nav_state = NAV_COMPLETE;
            board_uart_write("Final waypoint reached. All motors stopped.\n");
        }
        else
        {
            char output[48];
            (void)snprintf(output, sizeof(output), "Waypoint %u reached.\n",
                           current_waypoint);
            board_uart_write(output);
        }
        return;
    }

    bearing = navigation_bearing_deg(gps.latitude_deg, gps.longitude_deg,
                                     waypoints[current_waypoint].latitude_deg,
                                     waypoints[current_waypoint].longitude_deg);
    heading_error = navigation_heading_error_deg(bearing, compass_heading_deg);
    if (fabs(heading_error) > 30.0)
    {
        motor1 = (heading_error > 0.0) ? 24 : 0;
        motor2 = (heading_error > 0.0) ? 0 : 24;
    }
    else
    {
        int16_t correction = (int16_t)(heading_error * 0.8);
        motor1 = 28 + correction;
        motor2 = 28 - correction;
    }
    board_motors_set(motor1, motor2);
}

/* LEDs summarize GPS freshness and overall route-start readiness. */
static void update_indicator_leds(uint32_t now)
{
    bool gps_current = gps.fix_valid &&
                       ((uint32_t)(now - gps.last_fix_ms) <= GPS_TIMEOUT_MS);
    bool range_clear = range.valid &&
                       ((uint32_t)(now - range.last_read_ms) <= RANGE_TIMEOUT_MS) &&
                       (range.range_mm > OBSTACLE_STOP_MM) &&
                       (nav_state != NAV_OBSTACLE);

    if (gps_current)
    {
        gps_led_on = true;
        last_gps_led_toggle_ms = now;
    }
    else if ((uint32_t)(now - last_gps_led_toggle_ms) >= 500U)
    {
        last_gps_led_toggle_ms = now;
        gps_led_on = !gps_led_on;
    }
    board_gps_led_set(gps_led_on);
    board_ready_led_set(gps_current && range_clear &&
                        imu_calibration_is_complete() && (waypoint_count > 0U));
}

/* The cooperative scheduler services commands and sensor samples frequently,
 * while motor and navigation control run at their independent fixed periods. */
int main(void)
{
    uint32_t last_motor_update;
    uint32_t last_nav_update;
    uint32_t last_gps_poll;
    uint32_t last_heading_poll;

    board_init();
    board_uart_write("\nGPS Waypoint Navigator ready.\n");
    board_uart_write("CN1 USB serial: ADD <latitude>,<longitude> (up to five), LIST, STATUS, SCAN, CLEAR, STOP.\n");
    board_uart_write("BlueSMiRF v2 UART: PA9 TX / PA10 RX, 115200 baud; BLE setup runs in background.\n");
    board_uart_write("B1 or keypad D starts route; hold B1 or keypad B calibrates.\n");
    board_uart_write("Keypad A=status C=waypoint 1=STOP; *=decimal D=sign in entry.\n");

    sensors_available = sensors_init();
    if (sensors_available)
    {
        board_uart_write("VL53L1X and ICM-20948 initialized.\n");
    }
    else
    {
        board_uart_write("Sensor initialization failed; autonomous navigation is disabled.\n");
    }

    last_motor_update = board_millis();
    last_nav_update = last_motor_update;
    last_gps_poll = last_motor_update;
    last_heading_poll = last_motor_update;
    last_gps_led_toggle_ms = last_motor_update;

    for (;;)
    {
        uint32_t now = board_millis();

        board_ble_configure_poll();
        if (board_ble_take_config_error())
        {
            board_uart_write("BlueSMiRF AT setup did not respond; using the module's current mode. Check UART wiring if BLE commands do not work.\n");
        }
        if (board_ble_is_ready() && !ble_ready_reported)
        {
            ble_ready_reported = true;
            board_uart_write("BlueSMiRF UART active. Send HELP over BLE for commands.\n");
        }
        poll_serial_commands();
        poll_ble_commands();
        if (test_mode_state >= TEST_MODE_WAIT_ACK)
        {
            gps.latitude_deg = test_latitude_deg;
            gps.longitude_deg = test_longitude_deg;
            gps.fix_valid = true;
            gps.last_fix_ms = now;
        }
        if (board_lcd_take_error())
        {
            board_uart_write("LCD mirror disabled after I2C write failure.\n");
        }
        poll_keypad();
        update_start_button();
        update_imu_calibration();
        if ((test_mode_state == TEST_MODE_OFF) &&
            (imu_calibration_mode == IMU_CAL_IDLE) &&
            ((uint32_t)(now - last_gps_poll) >= 20U))
        {
            last_gps_poll = now;
            sensors_poll_gps(&gps);
        }
        if (imu_calibration_mode == IMU_CAL_IDLE)
        {
            sensors_poll_range(&range);
        }
        if ((uint32_t)(now - last_heading_poll) >= 100U)
        {
            last_heading_poll = now;
            if (sensors_available && (imu_calibration_mode == IMU_CAL_IDLE))
            {
                compass_heading_valid = sensors_read_compass_heading(
                    &compass_heading_deg, &compass_mag_x, &compass_mag_y,
                    &heading_read_status);
                if (compass_heading_valid)
                {
                    last_heading_ms = now;
                }
            }
        }
        if ((uint32_t)(now - last_motor_update) >= MOTOR_UPDATE_MS)
        {
            last_motor_update = now;
            if (imu_calibration_mode != IMU_CAL_IDLE)
            {
                board_motors_stop();
            }
            else if (nav_state == NAV_READY)
            {
                manual_drive();
            }
            else if (nav_state != NAV_RUNNING)
            {
                board_motors_set(0, 0);
            }
            board_motors_update();
        }
        if ((uint32_t)(now - last_nav_update) >= NAV_UPDATE_MS)
        {
            last_nav_update = now;
            update_navigation();
        }
        update_indicator_leds(now);
    }
}
