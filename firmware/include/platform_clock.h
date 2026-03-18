#ifndef PLATFORM_CLOCK_H
#define PLATFORM_CLOCK_H

#include <stdint.h>

/* Effective clock is assumed to be exactly 4x lower than nominal. */
#define PLATFORM_CLOCK_DIVIDER           (4UL)
#define PLATFORM_CLOCK_HZ                ((48000000UL) / PLATFORM_CLOCK_DIVIDER)

#endif
