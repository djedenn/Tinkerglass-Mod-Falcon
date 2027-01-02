/* SPDX-License-Identifier: MIT */
#ifndef FALCON_L1C_RXDFE_H
#define FALCON_L1C_RXDFE_H

#include <stdint.h>
#include "../s2/s2_l1c_amt_lite.h"

enum s2_amt_lite_status s2_amt_lite_rxdfe_start(uint32_t ant_mask, uint32_t nco_step,
                                                uint32_t resamp_step, uint32_t rate_mode,
                                                uint32_t use_door2);
uint32_t s2_amt_lite_rxdfe_door2_info(uint32_t *ring_base, uint32_t *lane_stride,
                                      uint32_t *ring_words, uint32_t *wr0);
void s2_amt_lite_rxdfe_poll(uint32_t *done_ant2, uint32_t *done_ant3, uint32_t *dma_cursor);
void s2_amt_lite_rxdfe_set_nco(uint32_t nco_step);
void s2_amt_lite_rxdfe_stop(void);

#endif
