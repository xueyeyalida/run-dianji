#include "arm_io.h"
#include "driver/gpio.h"

// 实际引脚尚未确定，全部先禁用。填入真实 GPIO 后再按接线电平修改。
static const int s_estop_gpio = ARM_IO_UNCONFIGURED;
static const int s_brake_gpio[ARM_JOINT_COUNT] = {
    ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED,
};
static const int s_limit_min_gpio[ARM_JOINT_COUNT] = {
    ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED,
};
static const int s_limit_max_gpio[ARM_JOINT_COUNT] = {
    ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED, ARM_IO_UNCONFIGURED,
};

static void arm_io_config_input(int pin)
{
    if (pin < 0) return;
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << (unsigned)pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&cfg);
}

static void arm_io_config_brake(int pin)
{
    if (pin < 0) return;
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << (unsigned)pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&cfg);
    gpio_set_level(pin, 1); // 默认先施加抱闸
}

void arm_io_init(void)
{
    arm_io_config_input(s_estop_gpio);
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        arm_io_config_input(s_limit_min_gpio[i]);
        arm_io_config_input(s_limit_max_gpio[i]);
        arm_io_config_brake(s_brake_gpio[i]);
    }
}

bool arm_io_estop_active(void)
{
    if (s_estop_gpio < 0) return false;
    return gpio_get_level(s_estop_gpio) == 0; // 低电平急停
}

bool arm_io_limit_min(uint8_t joint)
{
    if (joint >= ARM_JOINT_COUNT || s_limit_min_gpio[joint] < 0) return false;
    return gpio_get_level(s_limit_min_gpio[joint]) == 0;
}

bool arm_io_limit_max(uint8_t joint)
{
    if (joint >= ARM_JOINT_COUNT || s_limit_max_gpio[joint] < 0) return false;
    return gpio_get_level(s_limit_max_gpio[joint]) == 0;
}

void arm_io_brake_release(uint8_t joint)
{
    if (joint >= ARM_JOINT_COUNT || s_brake_gpio[joint] < 0) return;
    gpio_set_level(s_brake_gpio[joint], 0);
}

void arm_io_brake_apply(uint8_t joint)
{
    if (joint >= ARM_JOINT_COUNT || s_brake_gpio[joint] < 0) return;
    gpio_set_level(s_brake_gpio[joint], 1);
}
