#ifndef RGB_LED_H
#define RGB_LED_H

#include <stdint.h>
#include <stdbool.h>

void rgb_led_init(void);
void rgb_led_set_color(uint8_t r, uint8_t g, uint8_t b);

// Helper functions for discrete debug LEDs on GP27 (Red), GP28 (Green), GP29 (Blue)
void debug_led_set(bool red, bool green, bool blue);
void debug_led_red(bool on);
void debug_led_green(bool on);
void debug_led_blue(bool on);

#endif // RGB_LED_H
