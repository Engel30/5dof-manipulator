#pragma once
using gpio_num_t = int;
enum { GPIO_MODE_INPUT_OUTPUT_OD };
int gpio_get_level(gpio_num_t pin);
inline void gpio_set_level(gpio_num_t, int) {}
inline void gpio_set_direction(gpio_num_t, int) {}
