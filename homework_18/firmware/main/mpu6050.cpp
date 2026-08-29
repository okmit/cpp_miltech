#include "mpu6050.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"

#include <cstdint>

// MPU-6050, ті самі регістри що в ДЗ-16
const int MPU_ADDR = 0x68;
const uint8_t REG_WHO_AM_I = 0x75;
const uint8_t WHO_AM_I_OK = 0x68;
const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;

const int PIN_SDA = 8;
const int PIN_SCL = 9;

static i2c_master_dev_handle_t imu = nullptr;

int16_t be16(uint8_t hi, uint8_t lo)
{
    return (int16_t)((hi << 8) | lo);
}

bool mpu6050_init()
{
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = (gpio_num_t)PIN_SDA;
    bus_cfg.scl_io_num = (gpio_num_t)PIN_SCL;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
        return false;
    }

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = MPU_ADDR;
    dev_cfg.scl_speed_hz = 400000;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &imu) != ESP_OK) {
        return false;
    }

    uint8_t who = 0;
    uint8_t reg = REG_WHO_AM_I;
    if (i2c_master_transmit_receive(imu, &reg, 1, &who, 1, 50) != ESP_OK) {
        return false;
    }
    if (who != WHO_AM_I_OK) {
        return false;
    }

    // chip starts in sleep, wake it up
    uint8_t wake[2] = {REG_PWR_MGMT_1, 0x00};
    return i2c_master_transmit(imu, wake, 2, 50) == ESP_OK;
}

bool mpu6050_read(float* ax, float* ay, float* az)
{
    if (imu == nullptr) {
        return false;
    }

    uint8_t raw[6];
    uint8_t start = REG_ACCEL_XOUT_H;
    if (i2c_master_transmit_receive(imu, &start, 1, raw, 6, 50) != ESP_OK) {
        return false;
    }

    // ±2 g → 16384 LSB/g
    *ax = be16(raw[0], raw[1]) / 16384.0f;
    *ay = be16(raw[2], raw[3]) / 16384.0f;
    *az = be16(raw[4], raw[5]) / 16384.0f;
    return true;
}
