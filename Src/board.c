#include "board.h"

#include <string.h>

/* Direct register access keeps the board support layer independent of a HAL. */
#define REG32(address) (*(volatile uint32_t *)(address))

#define RCC_BASE       0x40023800UL
#define GPIOA_BASE     0x40020000UL
#define GPIOB_BASE     0x40020400UL
#define GPIOC_BASE     0x40020800UL
#define GPIOD_BASE     0x40020C00UL
#define GPIOE_BASE     0x40021000UL
#define GPIOF_BASE     0x40021400UL
#define GPIOG_BASE     0x40021800UL
#define TIM2_BASE      0x40000000UL
#define TIM3_BASE      0x40000400UL
#define TIM5_BASE      0x40000C00UL
#define I2C1_BASE      0x40005400UL
#define USART3_BASE    0x40004800UL
#define USART1_BASE    0x40011000UL
#define NVIC_ISER1     REG32(0xE000E104UL)
#define LCD_I2C_ADDRESS 0x20U
#define UART_RX_BUFFER_SIZE 128U
#define BLE_RX_BUFFER_SIZE 128U
#define LCD_COLUMNS     20U
#define LCD_ROWS        4U
#define LCD_RS          (1UL << 0)
#define LCD_ENABLE      (1UL << 2)
#define LCD_BACKLIGHT   (1UL << 3)

#define RCC_AHB1ENR    REG32(RCC_BASE + 0x30UL)
#define RCC_APB1ENR    REG32(RCC_BASE + 0x40UL)
#define RCC_APB2ENR    REG32(RCC_BASE + 0x44UL)

#define GPIO_MODER(base)   REG32((base) + 0x00UL)
#define GPIO_OTYPER(base)  REG32((base) + 0x04UL)
#define GPIO_PUPDR(base)   REG32((base) + 0x0CUL)
#define GPIO_IDR(base)     REG32((base) + 0x10UL)
#define GPIO_ODR(base)     REG32((base) + 0x14UL)
#define GPIO_AFRL(base)    REG32((base) + 0x20UL)
#define GPIO_AFRH(base)    REG32((base) + 0x24UL)

#define TIM_CR1(base)      REG32((base) + 0x00UL)
#define TIM_EGR(base)      REG32((base) + 0x14UL)
#define TIM_CCMR1(base)    REG32((base) + 0x18UL)
#define TIM_CCER(base)     REG32((base) + 0x20UL)
#define TIM_CNT(base)      REG32((base) + 0x24UL)
#define TIM_PSC(base)      REG32((base) + 0x28UL)
#define TIM_ARR(base)      REG32((base) + 0x2CUL)
#define TIM_CCR1(base)     REG32((base) + 0x34UL)

#define I2C_CR1            REG32(I2C1_BASE + 0x00UL)
#define I2C_CR2            REG32(I2C1_BASE + 0x04UL)
#define I2C_DR             REG32(I2C1_BASE + 0x10UL)
#define I2C_SR1            REG32(I2C1_BASE + 0x14UL)
#define I2C_SR2            REG32(I2C1_BASE + 0x18UL)
#define I2C_CCR            REG32(I2C1_BASE + 0x1CUL)
#define I2C_TRISE          REG32(I2C1_BASE + 0x20UL)

#define USART_SR           REG32(USART3_BASE + 0x00UL)
#define USART_DR           REG32(USART3_BASE + 0x04UL)
#define USART_BRR          REG32(USART3_BASE + 0x08UL)
#define USART_CR1          REG32(USART3_BASE + 0x0CUL)

#define BLE_USART_SR       REG32(USART1_BASE + 0x00UL)
#define BLE_USART_DR       REG32(USART1_BASE + 0x04UL)
#define BLE_USART_BRR      REG32(USART1_BASE + 0x08UL)
#define BLE_USART_CR1      REG32(USART1_BASE + 0x0CUL)

#define BUTTON_DEBOUNCE_US 20000U
#define I2C_TIMEOUT_US     10000U
#define NEUTRAL_PULSE_US   1500U
#define MIN_PULSE_US       1000U
#define MAX_PULSE_US       2000U
#define SPEED_STEP_PERCENT 2
#define REVERSE_PAUSE_US   250000U
#define BLE_FIRST_COMMAND_DELAY_MS 60000U
#define BLE_COMMAND_TIMEOUT_MS     1500U
#define BLE_REBOOT_SETTLE_MS       2000U
#define BLE_UART_TX_TIMEOUT_US     2000U
#define BLE_RESPONSE_LINE_SIZE    64U

typedef enum
{
    BLE_CONFIG_WAIT_FIRST_ATTEMPT,
    BLE_CONFIG_WAIT_COMMAND_MODE,
    BLE_CONFIG_QUERY_TYPE,
    BLE_CONFIG_SET_TYPE,
    BLE_CONFIG_QUERY_COMMAND_TIME,
    BLE_CONFIG_SET_COMMAND_TIME,
    BLE_CONFIG_SAVE,
    BLE_CONFIG_EXIT,
    BLE_CONFIG_REBOOT,
    BLE_CONFIG_READY,
    BLE_CONFIG_FAILED
} ble_config_state_t;

/* Debounce history and target/ramp state are owned by this low-level module. */
typedef struct
{
    uint8_t stable_pressed;
    uint8_t candidate_pressed;
    uint32_t candidate_since_us;
} button_t;

typedef struct
{
    int16_t speed_percent;
    int16_t target_percent;
    int8_t last_direction;
    uint32_t neutral_since_us;
} motor_t;

static button_t manual_buttons[4];
static motor_t motors[2];
static int16_t motor_speed_limit = 100;
static char keypad_candidate;
static char keypad_stable;
static uint32_t keypad_candidate_since_us;
static volatile uint8_t uart_rx_buffer[UART_RX_BUFFER_SIZE];
static volatile uint8_t uart_rx_head;
static volatile uint8_t uart_rx_tail;
static volatile bool uart_rx_overrun;
static volatile uint8_t ble_rx_buffer[BLE_RX_BUFFER_SIZE];
static volatile uint8_t ble_rx_head;
static volatile uint8_t ble_rx_tail;
static volatile bool ble_rx_overrun;
static ble_config_state_t ble_config_state = BLE_CONFIG_WAIT_FIRST_ATTEMPT;
static uint32_t ble_config_started_ms;
static uint32_t ble_config_deadline_ms;
static bool ble_config_changed;
static uint8_t ble_config_type_value;
static bool ble_config_command_time_is_short;
static bool ble_ready;
static bool ble_config_error;
static char ble_response_line[BLE_RESPONSE_LINE_SIZE];
static uint8_t ble_response_length;
static char lcd_text[LCD_ROWS][LCD_COLUMNS];
static char lcd_shown[LCD_ROWS][LCD_COLUMNS];
static uint8_t lcd_column;
static uint8_t lcd_row;
static bool lcd_ready;
static bool lcd_error;

static void ble_config_fail(void);

/* Keypad wiring and character arrangement are fixed by the board harness. */
typedef struct
{
    uint32_t port;
    uint8_t pin;
} gpio_pin_t;

static const gpio_pin_t keypad_rows[4] = {
    {GPIOG_BASE, 9U}, {GPIOG_BASE, 14U}, {GPIOF_BASE, 15U}, {GPIOE_BASE, 13U}
};

static const gpio_pin_t keypad_columns[4] = {
    {GPIOF_BASE, 14U}, {GPIOE_BASE, 11U}, {GPIOE_BASE, 9U}, {GPIOF_BASE, 13U}
};

static const char keypad_layout[4][4] = {
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'*', '0', '#', 'D'}
};

/* The LCD backpack accepts one expander byte per I2C transaction. */
static bool lcd_expander_write(uint8_t value)
{
    return board_i2c_write(LCD_I2C_ADDRESS, &value, 1U);
}

static bool lcd_write_nibble(uint8_t nibble, bool data)
{
    uint8_t value = (uint8_t)(((nibble & 0x0FU) << 4) | LCD_BACKLIGHT |
                              (data ? LCD_RS : 0U));
    if (!lcd_expander_write((uint8_t)(value | LCD_ENABLE)))
    {
        return false;
    }
    return lcd_expander_write(value);
}

static bool lcd_write_byte(uint8_t value, bool data)
{
    if (!lcd_write_nibble((uint8_t)(value >> 4), data) ||
        !lcd_write_nibble(value, data))
    {
        return false;
    }
    return true;
}

static bool lcd_command(uint8_t command)
{
    if (!lcd_write_byte(command, false))
    {
        return false;
    }
    if ((command == 0x01U) || (command == 0x02U))
    {
        board_delay_ms(2U);
    }
    return true;
}

static bool lcd_initialize(void)
{
    uint8_t row;
    uint8_t column;
    board_delay_ms(50U);
    if (!lcd_write_nibble(0x03U, false))
    {
        return false;
    }
    board_delay_ms(5U);
    if (!lcd_write_nibble(0x03U, false))
    {
        return false;
    }
    board_delay_ms(1U);
    if (!lcd_write_nibble(0x03U, false) ||
        !lcd_write_nibble(0x02U, false) ||
        !lcd_command(0x28U) ||
        !lcd_command(0x08U) ||
        !lcd_command(0x01U) ||
        !lcd_command(0x06U) ||
        !lcd_command(0x0CU))
    {
        return false;
    }
    for (row = 0U; row < LCD_ROWS; ++row)
    {
        for (column = 0U; column < LCD_COLUMNS; ++column)
        {
            lcd_text[row][column] = ' ';
            lcd_shown[row][column] = '\0';
        }
    }
    lcd_column = 0U;
    lcd_row = 0U;
    return true;
}

/* UART output is mirrored into a character-cell buffer for the LCD. */
static void lcd_scroll(void)
{
    uint8_t row;
    uint8_t column;
    for (row = 0U; row < (LCD_ROWS - 1U); ++row)
    {
        for (column = 0U; column < LCD_COLUMNS; ++column)
        {
            lcd_text[row][column] = lcd_text[row + 1U][column];
        }
    }
    for (column = 0U; column < LCD_COLUMNS; ++column)
    {
        lcd_text[LCD_ROWS - 1U][column] = ' ';
    }
    lcd_row = LCD_ROWS - 1U;
    lcd_column = 0U;
}

static void lcd_accept_char(char value)
{
    if (!lcd_ready || (value == '\r'))
    {
        return;
    }
    if (value == '\n')
    {
        while (lcd_column < LCD_COLUMNS)
        {
            lcd_text[lcd_row][lcd_column++] = ' ';
        }
        if (lcd_row < (LCD_ROWS - 1U))
        {
            ++lcd_row;
            lcd_column = 0U;
        }
        else
        {
            lcd_scroll();
        }
        return;
    }
    if ((uint8_t)value < 0x20U)
    {
        value = '?';
    }
    if (lcd_column >= LCD_COLUMNS)
    {
        if (lcd_row < (LCD_ROWS - 1U))
        {
            ++lcd_row;
            lcd_column = 0U;
        }
        else
        {
            lcd_scroll();
        }
    }
    lcd_text[lcd_row][lcd_column++] = value;
}

static void lcd_refresh(void)
{
    static const uint8_t row_address[LCD_ROWS] = {
        0x00U, 0x40U, 0x14U, 0x54U
    };
    uint8_t row;
    uint8_t column;
    if (!lcd_ready)
    {
        return;
    }
    for (row = 0U; row < LCD_ROWS; ++row)
    {
        for (column = 0U; column < LCD_COLUMNS; ++column)
        {
            if (lcd_text[row][column] != lcd_shown[row][column])
            {
                if (!lcd_command((uint8_t)(0x80U | (row_address[row] + column))) ||
                    !lcd_write_byte((uint8_t)lcd_text[row][column], true))
                {
                    lcd_ready = false;
                    lcd_error = true;
                    return;
                }
                lcd_shown[row][column] = lcd_text[row][column];
            }
        }
    }
}

/* USART3 receives in interrupt context into a bounded ring buffer; TX remains
 * polling so diagnostics are simple and can be issued from any control state. */
static void uart_tx_char(char value)
{
    while ((USART_SR & (1UL << 7)) == 0U)
    {
    }
    USART_DR = (uint8_t)value;
}

static bool ble_uart_tx_char(char value)
{
    uint32_t started_us = board_micros();
    while ((BLE_USART_SR & (1UL << 7)) == 0U)
    {
        if ((uint32_t)(board_micros() - started_us) >=
            BLE_UART_TX_TIMEOUT_US)
        {
            return false;
        }
    }
    BLE_USART_DR = (uint8_t)value;
    return true;
}

static bool ble_uart_write_raw(const char *text)
{
    while (*text != '\0')
    {
        if (!ble_uart_tx_char(*text++))
        {
            return false;
        }
    }
    return true;
}

void USART3_IRQHandler(void)
{
    uint32_t status = USART_SR;
    uint8_t value = (uint8_t)USART_DR;
    if ((status & (1UL << 3)) != 0U)
    {
        uart_rx_overrun = true;
    }
    if ((status & (1UL << 5)) != 0U)
    {
        uint8_t next = (uint8_t)((uart_rx_head + 1U) & (UART_RX_BUFFER_SIZE - 1U));
        if (next != uart_rx_tail)
        {
            uart_rx_buffer[uart_rx_head] = value;
            uart_rx_head = next;
        }
        else
        {
            uart_rx_overrun = true;
        }
    }
}

void USART1_IRQHandler(void)
{
    uint32_t status = BLE_USART_SR;
    uint8_t value = (uint8_t)BLE_USART_DR;
    if ((status & (1UL << 3)) != 0U)
    {
        ble_rx_overrun = true;
    }
    if ((status & (1UL << 5)) != 0U)
    {
        uint8_t next = (uint8_t)((ble_rx_head + 1U) & (BLE_RX_BUFFER_SIZE - 1U));
        if (next != ble_rx_tail)
        {
            ble_rx_buffer[ble_rx_head] = value;
            ble_rx_head = next;
        }
        else
        {
            ble_rx_overrun = true;
        }
    }
}

static void ble_config_send_command(const char *command,
                                   ble_config_state_t next_state)
{
    ble_response_length = 0U;
    ble_response_line[0] = '\0';
    if (!ble_uart_write_raw(command) || !ble_uart_write_raw("\r"))
    {
        ble_config_fail();
        return;
    }
    ble_config_state = next_state;
    ble_config_deadline_ms = board_millis() + BLE_COMMAND_TIMEOUT_MS;
}

static void ble_config_send_entry(void)
{
    ble_response_length = 0U;
    ble_response_line[0] = '\0';
    if (!ble_uart_write_raw("$$$"))
    {
        ble_config_fail();
        return;
    }
    ble_config_state = BLE_CONFIG_WAIT_COMMAND_MODE;
    ble_config_deadline_ms = board_millis() + BLE_COMMAND_TIMEOUT_MS;
}

static void ble_config_fail(void)
{
    ble_config_state = BLE_CONFIG_FAILED;
    ble_config_error = true;
    ble_ready = false;
}

static void ble_config_fallback_to_current_mode(void)
{
    ble_config_state = BLE_CONFIG_FAILED;
    ble_config_error = true;
    ble_rx_tail = ble_rx_head;
    ble_rx_overrun = false;
    ble_ready = true;
}

static void ble_config_report_line(const char *line)
{
    board_uart_write("BlueSMiRF response: ");
    board_uart_write(line);
    board_uart_write("\n");
}

static void ble_config_mark_ready(void)
{
    ble_response_length = 0U;
    ble_response_line[0] = '\0';
    ble_rx_tail = ble_rx_head;
    ble_rx_overrun = false;
    ble_config_state = BLE_CONFIG_READY;
    ble_ready = true;
}

static void ble_config_handle_line(const char *line)
{
    if (ble_config_state == BLE_CONFIG_WAIT_COMMAND_MODE)
    {
        if (strcmp(line, "OK") == 0)
        {
            ble_config_send_command("AT-BluetoothType",
                                    BLE_CONFIG_QUERY_TYPE);
        }
    }
    else if (ble_config_state == BLE_CONFIG_QUERY_TYPE)
    {
        if ((strcmp(line, "0") == 0) || (strcmp(line, "1") == 0) ||
            (strcmp(line, "2") == 0))
        {
            ble_config_type_value = (uint8_t)(line[0] - '0');
        }
        else if (strcmp(line, "OK") == 0)
        {
            if (ble_config_type_value == 1U)
            {
                ble_config_send_command("AT-MaxCommandTimeMs",
                                        BLE_CONFIG_QUERY_COMMAND_TIME);
            }
            else
            {
                ble_config_changed = true;
                ble_config_send_command("AT-BluetoothType=1",
                                        BLE_CONFIG_SET_TYPE);
            }
        }
    }
    else if (ble_config_state == BLE_CONFIG_SET_TYPE)
    {
        if (strcmp(line, "OK") == 0)
        {
            ble_config_send_command("AT-MaxCommandTimeMs=1000",
                                    BLE_CONFIG_SET_COMMAND_TIME);
        }
    }
    else if (ble_config_state == BLE_CONFIG_QUERY_COMMAND_TIME)
    {
        if ((line[0] >= '0') && (line[0] <= '9'))
        {
            ble_config_command_time_is_short =
                (strcmp(line, "1000") == 0);
        }
        else if (strcmp(line, "OK") == 0)
        {
            if (ble_config_command_time_is_short)
            {
                ble_config_send_command(ble_config_changed ? "ATW" : "ATX",
                                        ble_config_changed ? BLE_CONFIG_SAVE :
                                                             BLE_CONFIG_EXIT);
            }
            else
            {
                ble_config_changed = true;
                ble_config_send_command("AT-MaxCommandTimeMs=1000",
                                        BLE_CONFIG_SET_COMMAND_TIME);
            }
        }
    }
    else if (ble_config_state == BLE_CONFIG_SET_COMMAND_TIME)
    {
        if (strcmp(line, "OK") == 0)
        {
            ble_config_send_command("ATW", BLE_CONFIG_SAVE);
        }
    }
    else if (ble_config_state == BLE_CONFIG_SAVE)
    {
        if (strcmp(line, "OK") == 0)
        {
            ble_response_length = 0U;
            if (!ble_uart_write_raw("ATZ\r"))
            {
                ble_config_fail();
                return;
            }
            ble_config_state = BLE_CONFIG_REBOOT;
            ble_config_deadline_ms = board_millis() + BLE_REBOOT_SETTLE_MS;
        }
    }
    else if (ble_config_state == BLE_CONFIG_EXIT)
    {
        if ((strcmp(line, "OK") == 0) || (strcmp(line, "EXIT") == 0))
        {
            ble_config_mark_ready();
        }
    }
}

void board_ble_configure_poll(void)
{
    uint32_t now = board_millis();
    char value;

    if ((ble_config_state == BLE_CONFIG_READY) ||
        (ble_config_state == BLE_CONFIG_FAILED))
    {
        return;
    }

    while (board_ble_read_char(&value))
    {
        if ((value == '\r') || (value == '\n'))
        {
            if (ble_response_length > 0U)
            {
                ble_response_line[ble_response_length] = '\0';
                ble_config_report_line(ble_response_line);
                ble_config_handle_line(ble_response_line);
                ble_response_length = 0U;
            }
        }
        else if (ble_response_length < (BLE_RESPONSE_LINE_SIZE - 1U))
        {
            ble_response_line[ble_response_length++] = value;
        }
        else
        {
            ble_response_length = 0U;
        }
    }

    if (ble_config_state == BLE_CONFIG_WAIT_FIRST_ATTEMPT)
    {
        if ((uint32_t)(now - ble_config_started_ms) >=
            BLE_FIRST_COMMAND_DELAY_MS)
        {
            board_uart_write("BlueSMiRF: entering AT command mode.\n");
            ble_config_send_entry();
        }
    }
    else if ((ble_config_state == BLE_CONFIG_WAIT_COMMAND_MODE) ||
             (ble_config_state == BLE_CONFIG_QUERY_TYPE) ||
             (ble_config_state == BLE_CONFIG_SET_TYPE) ||
             (ble_config_state == BLE_CONFIG_QUERY_COMMAND_TIME) ||
             (ble_config_state == BLE_CONFIG_SET_COMMAND_TIME) ||
             (ble_config_state == BLE_CONFIG_SAVE))
    {
        if ((int32_t)(now - ble_config_deadline_ms) >= 0)
        {
            if (ble_config_state == BLE_CONFIG_WAIT_COMMAND_MODE)
            {
                board_uart_write("BlueSMiRF: no OK response to $$$; stopping AT setup and using the module's current mode.\n");
                ble_config_fallback_to_current_mode();
            }
            else
            {
                board_uart_write("BlueSMiRF: AT configuration command timed out.\n");
                ble_config_fail();
            }
        }
    }
    else if ((ble_config_state == BLE_CONFIG_EXIT) &&
             ((int32_t)(now - ble_config_deadline_ms) >= 0))
    {
        ble_config_mark_ready();
    }
    else if ((ble_config_state == BLE_CONFIG_REBOOT) &&
             ((int32_t)(now - ble_config_deadline_ms) >= 0))
    {
        ble_config_mark_ready();
    }
}

bool board_ble_is_ready(void)
{
    return ble_ready;
}

bool board_ble_take_config_error(void)
{
    bool error = ble_config_error;
    ble_config_error = false;
    return error;
}

bool board_ble_read_char(char *value)
{
    uint8_t tail = ble_rx_tail;
    if (tail == ble_rx_head)
    {
        return false;
    }
    *value = (char)ble_rx_buffer[tail];
    ble_rx_tail = (uint8_t)((tail + 1U) & (BLE_RX_BUFFER_SIZE - 1U));
    return true;
}

bool board_ble_take_overrun(void)
{
    uint32_t primask;
    bool overrun;

    __asm volatile ("mrs %0, primask" : "=r" (primask));
    __asm volatile ("cpsid i" ::: "memory");
    overrun = ble_rx_overrun;
    if (overrun)
    {
        ble_rx_overrun = false;
        ble_rx_tail = ble_rx_head;
    }
    __asm volatile ("msr primask, %0" :: "r" (primask) : "memory");
    return overrun;
}

void SystemInit(void)
{
    /* The firmware uses hard-float ABI, so enable the FPU before main runs. */
    REG32(0xE000ED88UL) |= (0xFUL << 20);
    __asm volatile ("dsb\n\tisb" ::: "memory");
}

/* TIM5 is a free-running 1 MHz counter used for deadlines and short delays. */
uint32_t board_micros(void)
{
    return TIM_CNT(TIM5_BASE);
}

uint32_t board_millis(void)
{
    static uint32_t previous_us;
    static uint32_t elapsed_ms;
    static uint32_t remainder_us;
    uint32_t now_us = board_micros();
    uint32_t elapsed_us = now_us - previous_us;
    uint32_t total_us = remainder_us + elapsed_us;

    previous_us = now_us;
    elapsed_ms += total_us / 1000U;
    remainder_us = total_us % 1000U;
    return elapsed_ms;
}

void board_delay_ms(uint32_t delay)
{
    uint32_t start = board_micros();
    while ((uint32_t)(board_micros() - start) < delay * 1000U)
    {
    }
}

static uint8_t button_update(button_t *button, uint8_t raw_pressed, uint32_t now)
{
    if (raw_pressed != button->candidate_pressed)
    {
        button->candidate_pressed = raw_pressed;
        button->candidate_since_us = now;
    }
    else if ((raw_pressed != button->stable_pressed) &&
             ((uint32_t)(now - button->candidate_since_us) >= BUTTON_DEBOUNCE_US))
    {
        button->stable_pressed = raw_pressed;
    }

    return button->stable_pressed;
}

static int16_t approach_speed(int16_t current, int16_t target)
{
    if (current < target)
    {
        int16_t next = (int16_t)(current + SPEED_STEP_PERCENT);
        return (next > target) ? target : next;
    }
    if (current > target)
    {
        int16_t next = (int16_t)(current - SPEED_STEP_PERCENT);
        return (next < target) ? target : next;
    }
    return current;
}

static uint32_t speed_to_pulse(int16_t speed_percent)
{
    int32_t pulse = (int32_t)NEUTRAL_PULSE_US + ((int32_t)speed_percent * 5);
    if (pulse < (int32_t)MIN_PULSE_US)
    {
        pulse = (int32_t)MIN_PULSE_US;
    }
    else if (pulse > (int32_t)MAX_PULSE_US)
    {
        pulse = (int32_t)MAX_PULSE_US;
    }
    return (uint32_t)pulse;
}

/* I2C1 uses bounded polling: all waits terminate on either the expected flag,
 * a peripheral error, or the transaction timeout. */
static bool i2c_wait_flag(uint32_t flag)
{
    uint32_t start = board_micros();
    while ((I2C_SR1 & flag) == 0U)
    {
        uint32_t errors = I2C_SR1 & ((1UL << 8) | (1UL << 9) | (1UL << 10) | (1UL << 11));
        if (errors != 0U)
        {
            I2C_SR1 &= ~errors;
            return false;
        }
        if ((uint32_t)(board_micros() - start) >= I2C_TIMEOUT_US)
        {
            return false;
        }
    }
    return true;
}

static bool i2c_start_address(uint8_t address, bool read)
{
    uint32_t start = board_micros();
    while ((I2C_SR2 & (1UL << 1)) != 0U)
    {
        if ((uint32_t)(board_micros() - start) >= I2C_TIMEOUT_US)
        {
            return false;
        }
    }

    if (read)
    {
        I2C_CR1 |= (1UL << 10);
    }
    I2C_CR1 |= (1UL << 8);
    if (!i2c_wait_flag(1UL << 0))
    {
        return false;
    }

    I2C_DR = (uint32_t)((address << 1) | (read ? 1U : 0U));
    if (!i2c_wait_flag(1UL << 1))
    {
        return false;
    }
    if (!read)
    {
        (void)I2C_SR1;
        (void)I2C_SR2;
    }
    return true;
}

static void i2c_stop(void)
{
    I2C_CR1 |= (1UL << 9);
}

static void i2c_read_abort(void)
{
    I2C_CR1 &= ~(1UL << 11);
    I2C_CR1 |= (1UL << 10);
    i2c_stop();
}

bool board_i2c_probe(uint8_t address)
{
    if (address > 0x7FU)
    {
        return false;
    }
    if (!i2c_start_address(address, false))
    {
        i2c_stop();
        return false;
    }
    i2c_stop();
    return true;
}

bool board_i2c_write(uint8_t address, const uint8_t *data, size_t length)
{
    size_t i;
    if ((data == NULL) || (length == 0U) || !i2c_start_address(address, false))
    {
        i2c_stop();
        return false;
    }

    for (i = 0; i < length; ++i)
    {
        if (!i2c_wait_flag(1UL << 7))
        {
            i2c_stop();
            return false;
        }
        I2C_DR = data[i];
    }
    if (!i2c_wait_flag(1UL << 2))
    {
        i2c_stop();
        return false;
    }
    i2c_stop();
    return true;
}

bool board_i2c_read(uint8_t address, const uint8_t *prefix, size_t prefix_length,
                    uint8_t *data, size_t length)
{
    size_t i;
    if ((data == NULL) || (length == 0U))
    {
        return false;
    }
    if (prefix_length != 0U)
    {
        if ((prefix == NULL) || !i2c_start_address(address, false))
        {
            i2c_read_abort();
            return false;
        }
        for (i = 0; i < prefix_length; ++i)
        {
            if (!i2c_wait_flag(1UL << 7))
            {
                i2c_read_abort();
                return false;
            }
            I2C_DR = prefix[i];
        }
        if (!i2c_wait_flag(1UL << 2))
        {
            i2c_read_abort();
            return false;
        }
        I2C_CR1 |= (1UL << 10);
        I2C_CR1 |= (1UL << 8);
        if (!i2c_wait_flag(1UL << 0))
        {
            i2c_read_abort();
            return false;
        }
        I2C_DR = (uint32_t)((address << 1) | 1U);
        if (!i2c_wait_flag(1UL << 1))
        {
            i2c_read_abort();
            return false;
        }
    }
    else if (!i2c_start_address(address, true))
    {
        i2c_read_abort();
        return false;
    }

    if (length == 1U)
    {
        I2C_CR1 &= ~(1UL << 11);
        I2C_CR1 &= ~(1UL << 10);
        (void)I2C_SR1;
        (void)I2C_SR2;
        i2c_stop();
        if (!i2c_wait_flag(1UL << 6))
        {
            I2C_CR1 |= (1UL << 10);
            return false;
        }
        data[0] = (uint8_t)I2C_DR;
    }
    else if (length == 2U)
    {
        I2C_CR1 |= (1UL << 11);
        I2C_CR1 &= ~(1UL << 10);
        (void)I2C_SR1;
        (void)I2C_SR2;
        if (!i2c_wait_flag(1UL << 2))
        {
            i2c_read_abort();
            return false;
        }
        i2c_stop();
        data[0] = (uint8_t)I2C_DR;
        data[1] = (uint8_t)I2C_DR;
        I2C_CR1 &= ~(1UL << 11);
    }
    else
    {
        I2C_CR1 &= ~(1UL << 11);
        I2C_CR1 |= (1UL << 10);
        (void)I2C_SR1;
        (void)I2C_SR2;
        for (i = 0; i < length - 3U; ++i)
        {
            if (!i2c_wait_flag(1UL << 6))
            {
                i2c_read_abort();
                return false;
            }
            data[i] = (uint8_t)I2C_DR;
        }
        if (!i2c_wait_flag(1UL << 2))
        {
            i2c_read_abort();
            return false;
        }
        I2C_CR1 &= ~(1UL << 10);
        data[length - 3U] = (uint8_t)I2C_DR;
        if (!i2c_wait_flag(1UL << 2))
        {
            i2c_read_abort();
            return false;
        }
        i2c_stop();
        data[length - 2U] = (uint8_t)I2C_DR;
        data[length - 1U] = (uint8_t)I2C_DR;
    }

    I2C_CR1 &= ~(1UL << 11);
    I2C_CR1 |= (1UL << 10);
    return true;
}

/* Public serial/LCD interfaces. LCD writes are buffered and only changed
 * character cells are sent to avoid unnecessary I2C traffic. */
void board_uart_write_char(char value)
{
    uart_tx_char(value);
    if (ble_ready)
    {
        if (!ble_uart_tx_char(value))
        {
            ble_config_fail();
        }
    }
    lcd_accept_char(value);
    lcd_refresh();
}

void board_uart_write(const char *text)
{
    while (*text != '\0')
    {
        if (*text == '\n')
        {
            uart_tx_char('\r');
            if (ble_ready)
            {
                if (!ble_uart_tx_char('\r'))
                {
                    ble_config_fail();
                }
            }
        }
        uart_tx_char(*text);
        if (ble_ready)
        {
            if (!ble_uart_tx_char(*text))
            {
                ble_config_fail();
            }
        }
        lcd_accept_char(*text++);
    }
    lcd_refresh();
}

bool board_lcd_take_error(void)
{
    bool error = lcd_error;
    lcd_error = false;
    return error;
}

bool board_uart_read_char(char *value)
{
    uint8_t tail = uart_rx_tail;
    if (tail == uart_rx_head)
    {
        return false;
    }
    *value = (char)uart_rx_buffer[tail];
    uart_rx_tail = (uint8_t)((tail + 1U) & (UART_RX_BUFFER_SIZE - 1U));
    return true;
}

bool board_uart_take_overrun(void)
{
    uint32_t primask;
    bool overrun;

    __asm volatile ("mrs %0, primask" : "=r" (primask));
    __asm volatile ("cpsid i" ::: "memory");
    overrun = uart_rx_overrun;
    if (overrun)
    {
        uart_rx_overrun = false;
        uart_rx_tail = uart_rx_head;
    }
    __asm volatile ("msr primask, %0" :: "r" (primask) : "memory");
    return overrun;
}

bool board_start_button_pressed(void)
{
    return (GPIO_IDR(GPIOC_BASE) & (1UL << 13)) != 0U;
}

/* GPIO helpers are shared by the keypad scanner and board initialization. */
static void gpio_pin_mode(const gpio_pin_t *pin, uint32_t mode, uint32_t pull)
{
    uint32_t shift = (uint32_t)pin->pin * 2U;
    GPIO_MODER(pin->port) = (GPIO_MODER(pin->port) & ~(3UL << shift)) |
                            (mode << shift);
    GPIO_PUPDR(pin->port) = (GPIO_PUPDR(pin->port) & ~(3UL << shift)) |
                            (pull << shift);
}

static void gpio_pin_write(const gpio_pin_t *pin, bool high)
{
    if (high)
    {
        GPIO_ODR(pin->port) |= 1UL << pin->pin;
    }
    else
    {
        GPIO_ODR(pin->port) &= ~(1UL << pin->pin);
    }
}

static bool gpio_pin_read(const gpio_pin_t *pin)
{
    return (GPIO_IDR(pin->port) & (1UL << pin->pin)) != 0U;
}

char board_keypad_get_key(void)
{
    char key = '\0';
    uint8_t row;
    uint8_t column;
    uint32_t now;

    for (row = 0U; row < 4U; ++row)
    {
        uint32_t settled_since_us;
        gpio_pin_write(&keypad_rows[row], false);
        settled_since_us = board_micros();
        while ((uint32_t)(board_micros() - settled_since_us) < 2U)
        {
        }
        for (column = 0U; column < 4U; ++column)
        {
            if (!gpio_pin_read(&keypad_columns[column]))
            {
                key = keypad_layout[row][column];
                break;
            }
        }
        gpio_pin_write(&keypad_rows[row], true);
        if (key != '\0')
        {
            break;
        }
    }

    now = board_micros();
    if (key != keypad_candidate)
    {
        keypad_candidate = key;
        keypad_candidate_since_us = now;
    }
    else if ((key != keypad_stable) &&
             ((uint32_t)(now - keypad_candidate_since_us) >= BUTTON_DEBOUNCE_US))
    {
        keypad_stable = key;
        if (key != '\0')
        {
            return key;
        }
    }
    return '\0';
}

/* Display a bounded four-row screen without changing serial output. */
void board_lcd_show(const char *line0, const char *line1,
                    const char *line2, const char *line3)
{
    const char *lines[LCD_ROWS] = {line0, line1, line2, line3};
    uint8_t row;
    uint8_t column;

    if (!lcd_ready)
    {
        return;
    }
    for (row = 0U; row < LCD_ROWS; ++row)
    {
        const char *text = lines[row];
        for (column = 0U; column < LCD_COLUMNS; ++column)
        {
            lcd_text[row][column] = (text != NULL && *text != '\0') ? *text++ : ' ';
        }
    }
    lcd_column = 0U;
    lcd_row = 0U;
    lcd_refresh();
}

void board_status_led_set(bool on)
{
    if (on)
    {
        GPIO_ODR(GPIOB_BASE) |= 1UL;
    }
    else
    {
        GPIO_ODR(GPIOB_BASE) &= ~1UL;
    }
}

void board_gps_led_set(bool on)
{
    if (on)
    {
        GPIO_ODR(GPIOB_BASE) |= (1UL << 14);
    }
    else
    {
        GPIO_ODR(GPIOB_BASE) &= ~(1UL << 14);
    }
}

void board_ready_led_set(bool on)
{
    if (on)
    {
        GPIO_ODR(GPIOB_BASE) |= (1UL << 7);
    }
    else
    {
        GPIO_ODR(GPIOB_BASE) &= ~(1UL << 7);
    }
}

void board_read_manual_buttons(bool pressed[4])
{
    uint32_t now = board_micros();
    uint32_t c = GPIO_IDR(GPIOC_BASE);
    uint32_t f = GPIO_IDR(GPIOF_BASE);
    pressed[0] = button_update(&manual_buttons[0], (uint8_t)((c & (1UL << 0)) == 0U), now);
    pressed[1] = button_update(&manual_buttons[1], (uint8_t)((c & (1UL << 3)) == 0U), now);
    pressed[2] = button_update(&manual_buttons[2], (uint8_t)((f & (1UL << 3)) == 0U), now);
    pressed[3] = button_update(&manual_buttons[3], (uint8_t)((f & (1UL << 5)) == 0U), now);
}

/* Motor targets are logical left/right percentages. The update function
 * applies speed limiting, ramps, reversal dead-time, and electrical polarity. */
void board_motors_set(int16_t left_percent, int16_t right_percent)
{
    if (left_percent > motor_speed_limit) left_percent = motor_speed_limit;
    if (left_percent < -motor_speed_limit) left_percent = (int16_t)-motor_speed_limit;
    if (right_percent > motor_speed_limit) right_percent = motor_speed_limit;
    if (right_percent < -motor_speed_limit) right_percent = (int16_t)-motor_speed_limit;
    if (left_percent < -100) left_percent = -100;
    if (left_percent > 100) left_percent = 100;
    if (right_percent < -100) right_percent = -100;
    if (right_percent > 100) right_percent = 100;
    motors[0].target_percent = left_percent;
    motors[1].target_percent = right_percent;
}

void board_motors_set_speed_limit(int16_t percent)
{
    if (percent < 0)
    {
        percent = 0;
    }
    else if (percent > 100)
    {
        percent = 100;
    }
    motor_speed_limit = percent;
    if (motors[0].speed_percent > percent) motors[0].speed_percent = percent;
    if (motors[0].speed_percent < -percent) motors[0].speed_percent = (int16_t)-percent;
    if (motors[1].speed_percent > percent) motors[1].speed_percent = percent;
    if (motors[1].speed_percent < -percent) motors[1].speed_percent = (int16_t)-percent;
    if (motors[0].target_percent > percent) motors[0].target_percent = percent;
    if (motors[0].target_percent < -percent) motors[0].target_percent = (int16_t)-percent;
    if (motors[1].target_percent > percent) motors[1].target_percent = percent;
    if (motors[1].target_percent < -percent) motors[1].target_percent = (int16_t)-percent;
}

void board_motors_update(void)
{
    uint32_t now = board_micros();
    uint8_t i;
    for (i = 0; i < 2U; ++i)
    {
        motor_t *motor = &motors[i];
        int8_t current_direction = (motor->speed_percent > 0) ? 1 :
                                   (motor->speed_percent < 0) ? -1 : 0;
        int8_t target_direction = (motor->target_percent > 0) ? 1 :
                                  (motor->target_percent < 0) ? -1 : 0;

        if ((target_direction != 0) && (current_direction != 0) &&
            (target_direction != current_direction))
        {
            motor->speed_percent = approach_speed(motor->speed_percent, 0);
            if (motor->speed_percent == 0)
            {
                motor->last_direction = current_direction;
                motor->neutral_since_us = now;
            }
        }
        else if ((target_direction != 0) && (motor->speed_percent == 0) &&
                 (motor->last_direction != 0) && (motor->last_direction != target_direction) &&
                 ((uint32_t)(now - motor->neutral_since_us) < REVERSE_PAUSE_US))
        {
        }
        else
        {
            motor->speed_percent = approach_speed(motor->speed_percent, motor->target_percent);
            if (motor->speed_percent != 0)
            {
                motor->last_direction = (motor->speed_percent > 0) ? 1 : -1;
            }
            else if (current_direction != 0)
            {
                motor->last_direction = current_direction;
                motor->neutral_since_us = now;
            }
        }
    }
    TIM_CCR1(TIM3_BASE) = speed_to_pulse(motors[0].speed_percent);
    TIM_CCR1(TIM2_BASE) = speed_to_pulse((int16_t)-motors[1].speed_percent);
}

void board_motors_stop(void)
{
    motors[0].speed_percent = 0;
    motors[0].target_percent = 0;
    motors[0].neutral_since_us = board_micros();
    motors[1].speed_percent = 0;
    motors[1].target_percent = 0;
    motors[1].neutral_since_us = motors[0].neutral_since_us;
    TIM_CCR1(TIM3_BASE) = NEUTRAL_PULSE_US;
    TIM_CCR1(TIM2_BASE) = NEUTRAL_PULSE_US;
}

/* Configure clocks, GPIO alternate functions, serial, I2C, display, keypad,
 * timer timebase, and neutral motor PWM before handing off to the app. */
void board_init(void)
{
    RCC_AHB1ENR |= (1UL << 0) | (1UL << 1) | (1UL << 2) |
                   (1UL << 3) | (1UL << 4) | (1UL << 5) | (1UL << 6);
    RCC_APB1ENR |= (1UL << 0) | (1UL << 1) | (1UL << 3) |
                   (1UL << 18) | (1UL << 21);
    (void)RCC_APB1ENR;

    TIM_CR1(TIM5_BASE) = 0U;
    TIM_PSC(TIM5_BASE) = 15U;
    TIM_ARR(TIM5_BASE) = 0xFFFFFFFFUL;
    TIM_EGR(TIM5_BASE) = 1U;
    TIM_CR1(TIM5_BASE) = 1U;

    GPIO_MODER(GPIOA_BASE) =
        (GPIO_MODER(GPIOA_BASE) & ~((3UL << 10) | (3UL << 12) | (3UL << 14))) |
        (2UL << 10) | (2UL << 12);
    GPIO_AFRL(GPIOA_BASE) =
        (GPIO_AFRL(GPIOA_BASE) & ~((0xFUL << 20) | (0xFUL << 24) | (0xFUL << 28))) |
        (1UL << 20) | (2UL << 24);

    GPIO_MODER(GPIOB_BASE) =
        (GPIO_MODER(GPIOB_BASE) & ~((3UL << 0) | (3UL << 14) | (3UL << 16) |
                                    (3UL << 18) | (3UL << 28))) |
        (1UL << 0) | (1UL << 14) | (2UL << 16) | (2UL << 18) |
        (1UL << 28);
    GPIO_ODR(GPIOB_BASE) &= ~((1UL << 0) | (1UL << 7) | (1UL << 14));
    GPIO_OTYPER(GPIOB_BASE) |= (1UL << 8) | (1UL << 9);
    GPIO_PUPDR(GPIOB_BASE) =
        (GPIO_PUPDR(GPIOB_BASE) & ~((3UL << 16) | (3UL << 18))) |
        (1UL << 16) | (1UL << 18);
    GPIO_AFRH(GPIOB_BASE) =
        (GPIO_AFRH(GPIOB_BASE) & ~((0xFUL << 0) | (0xFUL << 4))) |
        (4UL << 0) | (4UL << 4);

    GPIO_MODER(GPIOD_BASE) =
        (GPIO_MODER(GPIOD_BASE) & ~((3UL << 16) | (3UL << 18))) |
        (2UL << 16) | (2UL << 18);
    GPIO_AFRH(GPIOD_BASE) =
        (GPIO_AFRH(GPIOD_BASE) & ~((0xFUL << 0) | (0xFUL << 4))) |
        (7UL << 0) | (7UL << 4);

    GPIO_MODER(GPIOC_BASE) &= ~((3UL << 0) | (3UL << 6) | (3UL << 26));
    GPIO_PUPDR(GPIOC_BASE) =
        (GPIO_PUPDR(GPIOC_BASE) & ~((3UL << 0) | (3UL << 6) | (3UL << 26))) |
        (1UL << 0) | (1UL << 6) | (2UL << 26);
    GPIO_MODER(GPIOF_BASE) &= ~(3UL << 6);
    GPIO_PUPDR(GPIOF_BASE) =
        (GPIO_PUPDR(GPIOF_BASE) & ~(3UL << 6)) | (1UL << 6);

    {
        uint8_t pin;
        for (pin = 0U; pin < 4U; ++pin)
        {
            gpio_pin_write(&keypad_rows[pin], true);
            gpio_pin_mode(&keypad_rows[pin], 1U, 0U);
            gpio_pin_mode(&keypad_columns[pin], 0U, 1U);
        }
    }

    USART_CR1 = 0U;
    USART_BRR = 0x008BUL;
    USART_CR1 = (1UL << 13) | (1UL << 5) | (1UL << 3) | (1UL << 2);

    RCC_APB2ENR |= 1UL << 4;
    (void)RCC_APB2ENR;
    GPIO_MODER(GPIOA_BASE) =
        (GPIO_MODER(GPIOA_BASE) & ~((3UL << 18) | (3UL << 20))) |
        (2UL << 18) | (2UL << 20);
    GPIO_AFRH(GPIOA_BASE) =
        (GPIO_AFRH(GPIOA_BASE) & ~((0xFUL << 4) | (0xFUL << 8))) |
        (7UL << 4) | (7UL << 8);
    BLE_USART_CR1 = 0U;
    BLE_USART_BRR = 0x008BUL;
    BLE_USART_CR1 = (1UL << 13) | (1UL << 5) | (1UL << 3) | (1UL << 2);
    NVIC_ISER1 = (1UL << 5) | (1UL << 7);
    ble_config_started_ms = board_millis();

    I2C_CR1 = 0U;
    I2C_CR2 = 16U;
    I2C_CCR = 80U;
    I2C_TRISE = 17U;
    I2C_CR1 = 1U;

    lcd_ready = lcd_initialize();
    if (!lcd_ready)
    {
        static const char lcd_error_message[] = "\r\nLCD mirror unavailable at I2C 0x20.\r\n";
        const char *message = lcd_error_message;
        while (*message != '\0')
        {
            uart_tx_char(*message++);
        }
    }

    TIM_CR1(TIM2_BASE) = 0U;
    TIM_PSC(TIM2_BASE) = 15U;
    TIM_ARR(TIM2_BASE) = 19999U;
    TIM_CCR1(TIM2_BASE) = NEUTRAL_PULSE_US;
    TIM_CCMR1(TIM2_BASE) = (6UL << 4) | (1UL << 3);
    TIM_CCER(TIM2_BASE) = 1UL;
    TIM_EGR(TIM2_BASE) = 1U;
    TIM_CR1(TIM2_BASE) = (1UL << 7) | 1UL;

    TIM_CR1(TIM3_BASE) = 0U;
    TIM_PSC(TIM3_BASE) = 15U;
    TIM_ARR(TIM3_BASE) = 19999U;
    TIM_CCR1(TIM3_BASE) = NEUTRAL_PULSE_US;
    TIM_CCMR1(TIM3_BASE) = (6UL << 4) | (1UL << 3);
    TIM_CCER(TIM3_BASE) = 1UL;
    TIM_EGR(TIM3_BASE) = 1U;
    TIM_CR1(TIM3_BASE) = (1UL << 7) | 1UL;

    board_motors_stop();
}
