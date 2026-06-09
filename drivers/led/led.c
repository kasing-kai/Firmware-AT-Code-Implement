#include "led.h"
#include "debug.h"
#include <zephyr/drivers/gpio.h>

/* GPIO pins — from your hardware */
const struct gpio_dt_spec led_green = {
    .port = DEVICE_DT_GET(DT_NODELABEL(gpio0)), .pin = 28
};
const struct gpio_dt_spec led_red = {
    .port = DEVICE_DT_GET(DT_NODELABEL(gpio1)), .pin = 14
};

static bool led_red_ok;
static bool led_green_ok;

/* Green ON  → red OFF  (mutually exclusive for clear status signal) */
void led_green_update(bool status)
{
    if (!led_green_ok) return;
    DEBUG("LED green %s\n", status ? "ON" : "OFF");
    gpio_pin_set(led_green.port, led_green.pin, !status);
    gpio_pin_set(led_red.port,   led_red.pin,    1);
}

/* Red ON  → green OFF */
void led_red_update(bool status)
{
    if (!led_red_ok) return;
    DEBUG("LED red %s\n", status ? "ON" : "OFF");
    gpio_pin_set(led_red.port,   led_red.pin,   !status);
    gpio_pin_set(led_green.port, led_green.pin,  1);
}

int led_init(void)
{
    int ret;

    led_green_ok = device_is_ready(led_green.port);
    if (!led_green_ok) {
        DEBUG("Green LED GPIO not ready\n");
        return -ENODEV;
    }

    led_red_ok = device_is_ready(led_red.port);
    if (!led_red_ok) {
        DEBUG("Red LED GPIO not ready\n");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&led_green, GPIO_OUTPUT_ACTIVE);
    if (ret < 0) {
        DEBUG("Green LED configure failed: %d\n", ret);
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&led_red, GPIO_OUTPUT_ACTIVE);
    if (ret < 0) {
        DEBUG("Red LED configure failed: %d\n", ret);
        return -ENODEV;
    }

    DEBUG("LEDs initialized\n");
    return 0;
}
