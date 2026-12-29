/*
 * costar_gpio.h — the registers of a GPIO port on a registers device.
 *
 * Bit n of each is pin n.  A port that only reads INPUTS and writes OUTPUTS
 * needs nothing else.  One whose pins are on a wire with other drivers
 * (a scenario's [[gpio]] with `pins`) also says which pins it drives and how it
 * pulls the others.
 */
#ifndef COSTAR_GPIO_H
#define COSTAR_GPIO_H

#define COSTAR_GPIO_INPUTS    0u /* the pins' levels, set by the world */
#define COSTAR_GPIO_OUTPUTS   1u /* the levels of the pins it drives */
#define COSTAR_GPIO_DRIVEN    2u /* the pins it drives (an open-drain pin: while it is low) */
#define COSTAR_GPIO_PULL_UP   3u /* the pins with its pull-up on */
#define COSTAR_GPIO_PULL_DOWN 4u /* ... and its pull-down */
/* The pins that a wire is on, set by the world before the firmware starts.  0:
 * nobody asks for DRIVEN, PULL_UP and PULL_DOWN. */
#define COSTAR_GPIO_WIRED     5u

#endif /* COSTAR_GPIO_H */
