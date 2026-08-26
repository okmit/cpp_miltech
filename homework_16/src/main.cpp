#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

// MPU-6050 registers
const int MPU_ADDR = 0x68;
const uint8_t REG_WHO_AM_I = 0x75;
const uint8_t WHO_AM_I_OK = 0x68;
const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;

// two-phase read: write register address, then read data
bool read_regs(int fd, uint8_t start, uint8_t* buf, int n)
{
    if (write(fd, &start, 1) != 1) {
        std::cerr << "no ACK writing register 0x" << std::hex
                  << (int)start << std::dec << ": " << std::strerror(errno) << '\n';
        return false;
    }
    if (read(fd, buf, n) != n) {
        std::cerr << "read failed: " << std::strerror(errno) << '\n';
        return false;
    }
    return true;
}

int16_t be16(uint8_t hi, uint8_t lo)
{
    return (int16_t)((hi << 8) | lo);
}

int main(int argc, char** argv)
{
    const char* bus = "/dev/i2c-1";
    int addr = MPU_ADDR;

    if (argc >= 2) {
        bus = argv[1];
    }
    if (argc >= 3) {
        addr = (int)strtol(argv[2], nullptr, 0);
    }

    int fd = open(bus, O_RDWR);
    if (fd < 0) {
        std::cerr << "failed to open " << bus << ": " << std::strerror(errno) << '\n';
        std::cerr << "without hardware: LD_PRELOAD=sim/libi2csim.so " << argv[0]
                  << " /dev/i2c-1 0x68\n";
        return 1;
    }

    if (ioctl(fd, I2C_SLAVE, addr) < 0) {
        std::cerr << "ioctl I2C_SLAVE: " << std::strerror(errno) << '\n';
        close(fd);
        return 1;
    }

    uint8_t who = 0;
    if (!read_regs(fd, REG_WHO_AM_I, &who, 1)) {
        close(fd);
        return 1;
    }
    if (who != WHO_AM_I_OK) {
        std::cerr << "wrong WHO_AM_I: 0x" << std::hex << (int)who
                  << " (expected 0x" << (int)WHO_AM_I_OK << ")\n";
        close(fd);
        return 1;
    }
    std::cout << "MPU-6050, WHO_AM_I=0x" << std::hex << (int)who << std::dec << std::endl;

    // chip starts in sleep, wake it up
    uint8_t wake[2] = {REG_PWR_MGMT_1, 0x00};
    if (write(fd, wake, 2) != 2) {
        std::cerr << "failed to wake sensor: " << std::strerror(errno) << '\n';
        close(fd);
        return 1;
    }

    // a few samples ~5 times per second, then exit
    for (int i = 0; i < 10; i++) {
        uint8_t raw[14];
        if (!read_regs(fd, REG_ACCEL_XOUT_H, raw, 14)) {
            close(fd);
            return 1;
        }

        int16_t ax = be16(raw[0], raw[1]);
        int16_t ay = be16(raw[2], raw[3]);
        int16_t az = be16(raw[4], raw[5]);
        int16_t temp = be16(raw[6], raw[7]);
        int16_t gx = be16(raw[8], raw[9]);
        int16_t gy = be16(raw[10], raw[11]);
        int16_t gz = be16(raw[12], raw[13]);

        // ±2 g → 16384 LSB/g; ±250 deg/s → 131 LSB/(deg/s)
        std::cout << "accel: " << ax / 16384.0 << " " << ay / 16384.0 << " " << az / 16384.0
                  << " g" << std::endl;
        std::cout << "gyro:  " << gx / 131.0 << " " << gy / 131.0 << " " << gz / 131.0
                  << " deg/s" << std::endl;
        std::cout << "temp:  " << (temp / 340.0 + 36.53) << " C" << std::endl
                  << std::endl;

        usleep(200000);  // ~5 times per second
    }

    close(fd);
    return 0;
}
