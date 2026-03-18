#ifndef CARRERA_RX_H
#define CARRERA_RX_H

#include <stdbool.h>
#include <stdint.h>

#include "carrera_protocol.h"

typedef enum {
    CARRERA_RX_PULL_NONE = 0,
    CARRERA_RX_PULL_UP,
    CARRERA_RX_PULL_DOWN
} CarreraRxPull;

typedef struct {
    bool invert_signal;
    uint16_t half_bit_min_us;
    uint16_t half_bit_max_us;
    uint16_t sync_gap_min_us;
    uint16_t noise_filter_min_us;
    CarreraRxPull pull;
} CarreraRxConfig;

typedef void (*CarreraRxCallback)(const CarreraDecodedBlock *block, void *context);

void carrera_rx_config_default(CarreraRxConfig *config);
bool carrera_rx_start(const CarreraRxConfig *config, CarreraRxCallback callback, void *context);
void carrera_rx_stop(void);
void carrera_rx_reset(void);
void carrera_rx_process(void);

#endif
