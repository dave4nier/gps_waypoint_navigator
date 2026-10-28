#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void board_init(void);
uint32_t board_micros(void);
uint32_t board_millis(void);
void board_delay_ms(uint32_t delay);

bool board_i2c_write(uint8_t address, const uint8_t *data, size_t length);
bool board_i2c_read(uint8_t address, const uint8_t *prefix, size_t prefix_length,
                    uint8_t *data, size_t length);
bool board_i2c_probe(uint8_t address);

bool board_uart_read_char(char *value);
bool board_uart_take_overrun(void);
void board_uart_write_char(char value);
void board_uart_write(const char *text);
void board_ble_configure_poll(void);
bool board_ble_is_ready(void);
bool board_ble_take_config_error(void);
bool board_ble_read_char(char *value);
bool board_ble_take_overrun(void);
bool board_lcd_take_error(void);
bool board_start_button_pressed(void);
char board_keypad_get_key(void);
void board_lcd_show(const char *line0, const char *line1,
                    const char *line2, const char *line3);
void board_status_led_set(bool on);
void board_gps_led_set(bool on);
void board_ready_led_set(bool on);
void board_read_manual_buttons(bool pressed[4]);

void board_motors_set(int16_t left_percent, int16_t right_percent);
void board_motors_set_speed_limit(int16_t percent);
void board_motors_update(void);
void board_motors_stop(void);

#endif
