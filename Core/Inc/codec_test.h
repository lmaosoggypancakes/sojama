/**
  * @file    codec_test.h
  * @brief   Board bring-up test: can the STM32 and the ADAU1372 talk to each other?
  *
  * Runs instead of the normal firmware when the CodecTest_Run() line in main() is uncommented.
  * No mics or speakers needed; the codec's outputs are kept muted.
  */
#ifndef CODEC_TEST_H
#define CODEC_TEST_H

#include "adau1372.h"

/* Repeats the test forever (never returns). Call after the SAI1 init; sets up
 * I2C1 (PB8 / PB9), the LEDs and the buttons itself. */
void CodecTest_Run(SAI_HandleTypeDef *sai_rx, SAI_HandleTypeDef *sai_tx,
                   const ADAU1372_ConfigTypeDef *cfg);

#endif /* CODEC_TEST_H */
