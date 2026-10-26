#include "board.h"
#include "vl53l1_platform.h"

#include <stddef.h>

/* Adapt the VL53L1 vendor API to the firmware's blocking I2C and timer
 * primitives. The device stores its address in the vendor API's 8-bit form. */
#define VL53_I2C_ADDRESS(dev) ((uint8_t)((dev)->I2cDevAddr >> 1))

/* I2C register access: the sensor uses a 16-bit register index followed by
 * big-endian values; board_i2c_read/write own transaction-level recovery. */
VL53L1_Error VL53L1_CommsInitialise(VL53L1_Dev_t *dev, uint8_t comms_type,
                                    uint16_t comms_speed_khz)
{
    dev->comms_type = comms_type;
    dev->comms_speed_khz = comms_speed_khz;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_CommsClose(VL53L1_Dev_t *dev)
{
    (void)dev;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WriteMulti(VL53L1_Dev_t *dev, uint16_t index,
                               uint8_t *data, uint32_t count)
{
    uint8_t buffer[258];
    uint32_t i;

    if ((data == NULL) || (count > 256U))
    {
        return VL53L1_ERROR_CONTROL_INTERFACE;
    }
    buffer[0] = (uint8_t)(index >> 8);
    buffer[1] = (uint8_t)index;
    for (i = 0; i < count; ++i)
    {
        buffer[i + 2U] = data[i];
    }
    return board_i2c_write(VL53_I2C_ADDRESS(dev), buffer, count + 2U) ?
           VL53L1_ERROR_NONE : VL53L1_ERROR_CONTROL_INTERFACE;
}

VL53L1_Error VL53L1_ReadMulti(VL53L1_Dev_t *dev, uint16_t index,
                              uint8_t *data, uint32_t count)
{
    uint8_t address[2] = { (uint8_t)(index >> 8), (uint8_t)index };
    if ((data == NULL) || (count == 0U))
    {
        return VL53L1_ERROR_CONTROL_INTERFACE;
    }
    return board_i2c_read(VL53_I2C_ADDRESS(dev), address, sizeof(address), data, count) ?
           VL53L1_ERROR_NONE : VL53L1_ERROR_CONTROL_INTERFACE;
}

VL53L1_Error VL53L1_WrByte(VL53L1_Dev_t *dev, uint16_t index, uint8_t value)
{
    return VL53L1_WriteMulti(dev, index, &value, 1U);
}

VL53L1_Error VL53L1_WrWord(VL53L1_Dev_t *dev, uint16_t index, uint16_t value)
{
    uint8_t data[2] = { (uint8_t)(value >> 8), (uint8_t)value };
    return VL53L1_WriteMulti(dev, index, data, sizeof(data));
}

VL53L1_Error VL53L1_WrDWord(VL53L1_Dev_t *dev, uint16_t index, uint32_t value)
{
    uint8_t data[4] = {
        (uint8_t)(value >> 24), (uint8_t)(value >> 16),
        (uint8_t)(value >> 8), (uint8_t)value
    };
    return VL53L1_WriteMulti(dev, index, data, sizeof(data));
}

VL53L1_Error VL53L1_RdByte(VL53L1_Dev_t *dev, uint16_t index, uint8_t *value)
{
    return VL53L1_ReadMulti(dev, index, value, 1U);
}

VL53L1_Error VL53L1_RdWord(VL53L1_Dev_t *dev, uint16_t index, uint16_t *value)
{
    uint8_t data[2];
    VL53L1_Error status = VL53L1_ReadMulti(dev, index, data, sizeof(data));
    if (status == VL53L1_ERROR_NONE)
    {
        *value = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    }
    return status;
}

VL53L1_Error VL53L1_RdDWord(VL53L1_Dev_t *dev, uint16_t index, uint32_t *value)
{
    uint8_t data[4];
    VL53L1_Error status = VL53L1_ReadMulti(dev, index, data, sizeof(data));
    if (status == VL53L1_ERROR_NONE)
    {
        *value = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
                 ((uint32_t)data[2] << 8) | data[3];
    }
    return status;
}

/* Vendor timing hooks are backed by the free-running microsecond timer. */
VL53L1_Error VL53L1_WaitUs(VL53L1_Dev_t *dev, int32_t wait_us)
{
    uint32_t start = board_micros();
    (void)dev;
    if (wait_us < 0)
    {
        return VL53L1_ERROR_INVALID_PARAMS;
    }
    while ((uint32_t)(board_micros() - start) < (uint32_t)wait_us)
    {
    }
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_WaitMs(VL53L1_Dev_t *dev, int32_t wait_ms)
{
    if (wait_ms < 0)
    {
        return VL53L1_ERROR_INVALID_PARAMS;
    }
    board_delay_ms((uint32_t)wait_ms);
    (void)dev;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GetTimerFrequency(int32_t *frequency_hz)
{
    if (frequency_hz == NULL)
    {
        return VL53L1_ERROR_INVALID_PARAMS;
    }
    *frequency_hz = 1000000;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GetTimerValue(int32_t *timer_count)
{
    if (timer_count == NULL)
    {
        return VL53L1_ERROR_INVALID_PARAMS;
    }
    *timer_count = (int32_t)board_micros();
    return VL53L1_ERROR_NONE;
}

/* This board uses fixed sensor wiring and polls data-ready over I2C, so the
 * optional platform GPIO hooks intentionally have no hardware side effects. */
VL53L1_Error VL53L1_GpioSetMode(uint8_t pin, uint8_t mode)
{
    (void)pin;
    (void)mode;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GpioSetValue(uint8_t pin, uint8_t value)
{
    (void)pin;
    (void)value;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GpioGetValue(uint8_t pin, uint8_t *value)
{
    (void)pin;
    if (value == NULL)
    {
        return VL53L1_ERROR_INVALID_PARAMS;
    }
    *value = 0U;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GpioXshutdown(uint8_t value)
{
    (void)value;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GpioCommsSelect(uint8_t value)
{
    (void)value;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GpioPowerEnable(uint8_t value)
{
    (void)value;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GpioInterruptEnable(void (*function)(void), uint8_t edge_type)
{
    (void)function;
    (void)edge_type;
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GpioInterruptDisable(void)
{
    return VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_GetTickCount(uint32_t *time_ms)
{
    if (time_ms == NULL)
    {
        return VL53L1_ERROR_INVALID_PARAMS;
    }
    *time_ms = board_millis();
    return VL53L1_ERROR_NONE;
}

/* Poll a register until its masked bits match, a bus error occurs, or the
 * caller-supplied timeout expires. */
VL53L1_Error VL53L1_WaitValueMaskEx(VL53L1_Dev_t *dev, uint32_t timeout_ms,
                                    uint16_t index, uint8_t value, uint8_t mask,
                                    uint32_t poll_delay_ms)
{
    uint32_t start = board_millis();
    uint8_t current;
    while ((uint32_t)(board_millis() - start) <= timeout_ms)
    {
        if ((VL53L1_RdByte(dev, index, &current) != VL53L1_ERROR_NONE))
        {
            return VL53L1_ERROR_CONTROL_INTERFACE;
        }
        if ((current & mask) == value)
        {
            return VL53L1_ERROR_NONE;
        }
        board_delay_ms(poll_delay_ms);
    }
    return VL53L1_ERROR_TIME_OUT;
}
