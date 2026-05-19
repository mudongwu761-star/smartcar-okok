#include "voice_broadcast.h"
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <thread>
#include <cstdio>

static int i2c_fd = -1;
static bool is_initialized = false;

#define I2C_DEVICE "/dev/i2c-2"
#define I2C_SLAVE_ADDR 0x34
#define REG_PLAY 0x6E
#define REG_STATUS 0x64

void VoiceBroadcastInit(void) {
    if (is_initialized) return;

    i2c_fd = open(I2C_DEVICE, O_RDWR);
    if (i2c_fd < 0) {
        perror("Failed to open I2C device for voice broadcast");
        return;
    }

    if (ioctl(i2c_fd, I2C_SLAVE, I2C_SLAVE_ADDR) < 0) {
        perror("Failed to set I2C slave address");
        close(i2c_fd);
        i2c_fd = -1;
        return;
    }

    is_initialized = true;
}

void PlayCrosswalkYieldVoice(void) {
    // 使用独立线程执行 I2C 操作，避免阻塞元素检测主逻辑
    std::thread([]() {
        if (!is_initialized || i2c_fd < 0) {
            VoiceBroadcastInit();
            if (!is_initialized || i2c_fd < 0) return;
        }

        // 检查播放状态 (0x64)，0x00 为空闲，0x01 为播放中
        unsigned char reg = REG_STATUS;
        if (write(i2c_fd, &reg, 1) != 1) return;
        
        unsigned char status = 0;
        if (read(i2c_fd, &status, 1) != 1) return;
        
        // 若正在播放则不重复触发
        if (status != 0x00) return;

        // 发送播放指令
        unsigned char buf[3] = {REG_PLAY, 0xFF, 0x11};
        if (write(i2c_fd, buf, 3) != 3) {
            // I2C 写入失败，静默忽略
        }
    }).detach();
}
