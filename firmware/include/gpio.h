#ifndef GPIO_H
#define GPIO_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    GPIO_PORT_A = 0,
    GPIO_PORT_B = 1,
    GPIO_PORT_C = 2,
    GPIO_PORT_D = 3,
    GPIO_PORT_E = 4,
    GPIO_PORT_F = 5
} GpioPort;

typedef struct {
    GpioPort port;
    uint8_t pin;
} Gpio;

void gpio_output_init(Gpio gpio, bool initial_high);
void gpio_set(Gpio gpio, bool high);
void gpio_toggle(Gpio gpio);

#endif
