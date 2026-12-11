/**
  * @file    board.h
  * @brief   Which hardware the firmware is built for, and its pins.
  *
  * BOARD_NUCLEO  NUCLEO-U575ZI-Q dev board with the ADAU1372 breakout (branch
  *               interim-demo's hardware): the STM32 makes the codec's MCLK (SAI1_MCLK_A,
  *               PE2, 12.288 MHz from PLL2 on HSI), codec on I2C2 (PF1 SCL / PF0 SDA),
  *               SMPS supply. LEDs LD1 green PC7, LD2 blue PB7, LD3 red PG2; B1 (PC13) is
  *               the mode button; extra record (PC8) and play (PC9) buttons to GND.
  * BOARD_PCB     The project PCB: 12.288 MHz oscillator on PH0 (HSE) and the codec's
  *               MCLKIN, codec on I2C1 (PB8 SCL / PB9 SDA), LDO supply (the SMPS switch
  *               times out). LEDs on PC2 / PC3 / PC6 / PC7, mode button PC1, power button PA0.
  *
  * Pick one with -DBOARD_PCB=1 or -DBOARD_NUCLEO=1 (CMake: -DBOARD=PCB / NUCLEO);
  * the default is the Nucleo. Everything else (SAI1 TDM, DMA, mic slots) is the same.
  */
#ifndef BOARD_H
#define BOARD_H

#include "stm32u5xx_hal.h"

#if !defined(BOARD_PCB) && !defined(BOARD_NUCLEO)
#define BOARD_NUCLEO 1
#endif
#if defined(BOARD_PCB) && defined(BOARD_NUCLEO)
#error "Define only one of BOARD_PCB and BOARD_NUCLEO"
#endif

#if defined(BOARD_NUCLEO)
#define BOARD_NAME          "nucleo"
/* LEDs light when high. The Nucleo has no yellow LED: writes to it do nothing. */
#define LED_RED_PORT        GPIOG
#define LED_RED_PIN         GPIO_PIN_2
#define LED_GREEN_PORT      GPIOC
#define LED_GREEN_PIN       GPIO_PIN_7
#define LED_YELLOW_PORT     NULL
#define LED_YELLOW_PIN      0U
#define LED_BLUE_PORT       GPIOB
#define LED_BLUE_PIN        GPIO_PIN_7
/* Mode button: B1 (pressed = high; its level at start-up is taken as "not pressed"). */
#define MODE_BTN_PORT       GPIOC
#define MODE_BTN_PIN        GPIO_PIN_13
/* Record and play buttons to GND (internal pull-ups), as on interim-demo. */
#define BOARD_HAS_REC_PLAY_BTNS 1
/* ANC ears (main.c dual_cfg): reference / error codec input (AIN number) and codec
 * output (0 = L, 1 = R) of loop A and loop B, found with modes 5 and 7. Mode 4 starts on
 * BOARD_ANC_SIDE (0 = A, 1 = B). */
#define BOARD_ANC_A_REF     1U
#define BOARD_ANC_A_ERR     0U
#define BOARD_ANC_A_SPK     0U
#define BOARD_ANC_B_REF     3U
#define BOARD_ANC_B_ERR     2U
#define BOARD_ANC_B_SPK     1U
#define BOARD_ANC_SIDE      1U
#define REC_BTN_PORT        GPIOC
#define REC_BTN_PIN         GPIO_PIN_8
#define PLAY_BTN_PORT       GPIOC
#define PLAY_BTN_PIN        GPIO_PIN_9
#else
#define BOARD_NAME          "pcb"
#define LED_RED_PORT        GPIOC
#define LED_RED_PIN         GPIO_PIN_2
#define LED_GREEN_PORT      GPIOC
#define LED_GREEN_PIN       GPIO_PIN_3
#define LED_YELLOW_PORT     GPIOC
#define LED_YELLOW_PIN      GPIO_PIN_6   /* unused so far */
#define LED_BLUE_PORT       GPIOC
#define LED_BLUE_PIN        GPIO_PIN_7
#define MODE_BTN_PORT       GPIOC
#define MODE_BTN_PIN        GPIO_PIN_1
#define POWER_BTN_PORT      GPIOA
#define POWER_BTN_PIN       GPIO_PIN_0   /* input, unused so far */
#define BOARD_HAS_REC_PLAY_BTNS 0
/* ANC ears, as above. A: ref AIN3, err AIN2, speaker on codec R (mode 5: AIN2 rose on
 * the high tone), so B is assumed on codec L with the other mics (not yet tested). To
 * change a speaker without rebuilding: dual_cfg[i].spk in the debugger, then restart the
 * mode. Mode 4 starts on A. */
#define BOARD_ANC_A_REF     3U
#define BOARD_ANC_A_ERR     2U
#define BOARD_ANC_A_SPK     1U
#define BOARD_ANC_B_REF     1U
#define BOARD_ANC_B_ERR     0U
#define BOARD_ANC_B_SPK     0U
#define BOARD_ANC_SIDE      0U
#endif

/* LED name = RED, GREEN, YELLOW or BLUE. Direct register writes, not the HAL: they run
 * in the audio interrupt every frame, and the HAL is built without optimisation in
 * Debug builds. BSRR sets or clears one pin atomically. */
#define LED_WRITE(name, on)                                                         \
  do {                                                                              \
    if (LED_##name##_PORT != NULL)                                                  \
      ((GPIO_TypeDef *)LED_##name##_PORT)->BSRR =                                   \
        (on) ? (uint32_t)LED_##name##_PIN : ((uint32_t)LED_##name##_PIN << 16);     \
  } while (0)
#define LED_TOGGLE(name)                                                            \
  do {                                                                              \
    if (LED_##name##_PORT != NULL)                                                  \
      ((GPIO_TypeDef *)LED_##name##_PORT)->ODR ^= (uint32_t)LED_##name##_PIN;       \
  } while (0)

#endif /* BOARD_H */
