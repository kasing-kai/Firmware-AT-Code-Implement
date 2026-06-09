#ifndef LED_H
#define LED_H

#include <stdbool.h>

int  led_init(void);
void led_green_update(bool status);
void led_red_update(bool status);

#endif /* LED_H */
