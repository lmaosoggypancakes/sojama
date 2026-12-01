/**
  * @file    codec_test.c
  * @brief   Board bring-up test: STM32 <-> ADAU1372 communication.
  *
  * Steps (each one that depends on a failed step is skipped):
  *   bus      PB8 (SCL) / PB9 (SDA) idle high, not shorted together, external pull-ups
  *   address  a device ACKs at 0x3C-0x3F
  *   regs     write + read back a register that works without MCLK
  *   hse      12.288 MHz on PH0 (net MCU_HSE_IN, shared with the codec's MCLKIN): present
  *            and the right frequency. The SAI then runs from it, in step with the codec
  *   clkpins  FS (PE4) and BCLK (PE5) toggle at the STM32's own pins
  *   init     ADAU1372_Init()
  *   mclk     the codec's PLL locks to MCLK (pin 39), so it really arrives
  *   stress   100 register writes + read backs
  *   adc      codec ADC data (noise is enough) arrives on PE6. Information only
  *   loopback a 24-bit pattern sent on PE3 comes back bit-exact on PE6, routed inside
  *            the codec (serial input -> serial output). Proves BCLK, FS and both data lines
  *
  * Results in Live Watch: codec_test_overall, codec_test_results, codec_test_buttons.
  * LEDs: green = pass, yellow = pass with warnings. Red blinks the number of each failed
  * step (pause between steps), in the order above: 1 = bus, 2 = address, 3 = regs, 4 = hse,
  * 5 = clkpins, 6 = init, 7 = mclk, 8 = stress, 9 = adc (never fails), 10 = loopback.
  */
#include "codec_test.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* PCB pins. I2C1: PB8 = SCL, PB9 = SDA. */
#define I2C_PORT    GPIOB
#define SCL_PIN     GPIO_PIN_8
#define SDA_PIN     GPIO_PIN_9
/* LEDs, all on port C. Set LED_ACTIVE_LOW to 1 if they light when the pin is low. */
#define LED_RED     GPIO_PIN_2
#define LED_GREEN   GPIO_PIN_3
#define LED_YELLOW  GPIO_PIN_6
#define LED_BLUE    GPIO_PIN_7
#define LED_ALL     (LED_RED | LED_GREEN | LED_YELLOW | LED_BLUE)
#define LED_ACTIVE_LOW 0
/* Buttons: power = PA0, mode = PC1. Only read, never driven. */

#define TEST_PERIOD_MS  2000U
#define LOOP_FRAMES     1024U   /* 21 ms; only the end is checked, after start-up */
#define CHECK_FRAMES    256U
#define MAX_LAG         32U     /* frames the codec may delay the loopback */
#define SAMPLE_MASK     0x00FFFFFFU

typedef enum { T_NOT_RUN, T_PASS, T_WARN, T_FAIL, T_SKIP, T_INFO } Test_Status;
typedef enum { S_BUS, S_ADDRESS, S_REGS, S_HSE, S_CLKPINS, S_INIT, S_MCLK, S_STRESS, S_ADC,
               S_LOOPBACK, S_COUNT } Test_Step;

typedef struct
{
  const char *name;
  Test_Status status;
  char detail[96];
} Test_Result;

/* Live Watch. */
Test_Result codec_test_results[S_COUNT];
Test_Status codec_test_overall;      /* of the last complete run */
volatile uint32_t codec_test_runs;
char codec_test_buttons[48];
uint32_t codec_test_rx[2U * CHECK_FRAMES];   /* last capture: slot 0, slot 1, slot 0, ... */

/* ADAU1372_Init() diagnostics (adau1372.c). */
extern volatile uint8_t adau1372_init_step;
extern volatile uint8_t adau1372_init_readback;
extern volatile uint8_t adau1372_pll_lock;

static const char *const step_names[S_COUNT] = {
  "bus", "address", "regs", "hse", "clkpins", "init", "mclk", "stress", "adc", "loopback"
};


static ADAU1372_HandleTypeDef dev;
static I2C_HandleTypeDef hi2c1;
static I2C_HandleTypeDef *const i2c = &hi2c1;
static SAI_HandleTypeDef *sai_a;     /* master RX */
static SAI_HandleTypeDef *sai_b;     /* synchronous slave TX */

/* Store one step's result. Returns 1 if later steps may go on. */
static uint8_t report(Test_Step step, Test_Status status, const char *fmt, ...)
{
  Test_Result *r = &codec_test_results[step];
  va_list args;

  va_start(args, fmt);
  vsnprintf(r->detail, sizeof(r->detail), fmt, args);
  va_end(args);
  r->name = step_names[step];
  r->status = status;
  return status != T_FAIL;
}

/* ---- I2C ------------------------------------------------------------------- */

static void bus_pins(uint32_t pins, uint32_t mode, uint32_t pull)
{
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = pins;
  gpio.Mode = mode;
  gpio.Pull = pull;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(I2C_PORT, &gpio);
}

/* Same settings as MX_I2C2_Init() (kernel clock = PCLK1). HAL_I2C_MspInit() only knows
 * I2C2, so the clock and pins are set up here. */
static HAL_StatusTypeDef i2c1_init(void)
{
  GPIO_InitTypeDef gpio = {0};
  RCC_PeriphCLKInitTypeDef clk = {0};

  clk.PeriphClockSelection = RCC_PERIPHCLK_I2C1;
  clk.I2c1ClockSelection = RCC_I2C1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&clk) != HAL_OK)
  {
    return HAL_ERROR;
  }
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C1_CLK_ENABLE();
  gpio.Pin = SCL_PIN | SDA_PIN;
  gpio.Mode = GPIO_MODE_AF_OD;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(I2C_PORT, &gpio);

  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x5060689D;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  return HAL_I2C_Init(i2c);
}

static uint8_t test_bus(void)
{
  const uint32_t sda = SDA_PIN, scl = SCL_PIN;

  if (hi2c1.Instance != NULL)
  {
    HAL_I2C_DeInit(i2c);
  }
  __HAL_RCC_GPIOB_CLK_ENABLE();

  bus_pins(sda | scl, GPIO_MODE_INPUT, GPIO_PULLUP);
  HAL_Delay(1);
  uint32_t high = I2C_PORT->IDR;

  /* External pull-ups (a few kohm) win against the internal pull-downs (~40 kohm). */
  bus_pins(sda | scl, GPIO_MODE_INPUT, GPIO_PULLDOWN);
  HAL_Delay(1);
  uint32_t ext = I2C_PORT->IDR;

  /* Pull SCL low: SDA must not follow. */
  I2C_PORT->BSRR = scl << 16;
  bus_pins(sda, GPIO_MODE_INPUT, GPIO_PULLUP);
  bus_pins(scl, GPIO_MODE_OUTPUT_OD, GPIO_NOPULL);
  HAL_Delay(1);
  uint32_t shorted = !(I2C_PORT->IDR & sda);
  bus_pins(scl, GPIO_MODE_INPUT, GPIO_PULLUP);

  if (i2c1_init() != HAL_OK)   /* also puts the pins back on I2C1 */
  {
    return report(S_BUS, T_FAIL, "HAL_I2C_Init failed");
  }
  if (!(high & sda) || !(high & scl))
  {
    return report(S_BUS, T_FAIL, "stuck low:%s%s (short, or codec unpowered)",
                  (high & scl) ? "" : " SCL/PB8", (high & sda) ? "" : " SDA/PB9");
  }
  if (shorted)
  {
    return report(S_BUS, T_FAIL, "SDA follows SCL: shorted together");
  }
  if (!(ext & sda) || !(ext & scl))
  {
    return report(S_BUS, T_WARN, "no external pull-up on:%s%s",
                  (ext & scl) ? "" : " SCL/PB8", (ext & sda) ? "" : " SDA/PB9");
  }
  return report(S_BUS, T_PASS, "idle high with external pull-ups");
}

static uint8_t test_address(void)
{
  for (uint8_t a = ADAU1372_I2C_ADDR_BASE; a < ADAU1372_I2C_ADDR_BASE + 4; a++)
  {
    if (HAL_I2C_IsDeviceReady(i2c, (uint16_t)(a << 1), 3, 10) == HAL_OK)
    {
      dev.addr = a;
      if (a != ADAU1372_I2C_ADDR_BASE)
      {
        return report(S_ADDRESS, T_WARN, "ACK at 0x%02X, but the normal firmware uses 0x%02X",
                      a, ADAU1372_I2C_ADDR_BASE);
      }
      return report(S_ADDRESS, T_PASS, "ACK at 0x%02X", a);
    }
  }
  return report(S_ADDRESS, T_FAIL, "no ACK at 0x3C-0x3F (power, PD pin, ADDR pins, SDA/SCL swapped?)");
}

/* CLK_CTRL is accessible without MCLK; toggling CC_MDIV with the clock off is harmless. */
static uint8_t test_regs(void)
{
  static const uint8_t patterns[] = { ADAU1372_CLK_CTRL_CC_MDIV, 0x00, ADAU1372_CLK_CTRL_CC_MDIV };
  for (uint32_t i = 0; i < sizeof(patterns); i++)
  {
    uint8_t got = 0;
    if (ADAU1372_WriteReg(&dev, ADAU1372_REG_CLK_CTRL, patterns[i]) != HAL_OK
        || ADAU1372_ReadReg(&dev, ADAU1372_REG_CLK_CTRL, &got) != HAL_OK)
    {
      return report(S_REGS, T_FAIL, "I2C error 0x%lX", (unsigned long)i2c->ErrorCode);
    }
    if (got != patterns[i])
    {
      return report(S_REGS, T_FAIL, "wrote 0x%02X, read 0x%02X", patterns[i], got);
    }
  }
  return report(S_REGS, T_PASS, "write and read back OK");
}

static uint8_t test_stress(void)
{
  uint32_t i2c_errors = 0, mismatches = 0;
  for (uint32_t i = 0; i < 100U; i++)
  {
    uint8_t want = (uint8_t)(i * 37U + 0x55U);
    uint8_t got = 0;
    if (ADAU1372_WriteReg(&dev, ADAU1372_REG_DAC_VOL(0), want) != HAL_OK
        || ADAU1372_ReadReg(&dev, ADAU1372_REG_DAC_VOL(0), &got) != HAL_OK)
    {
      i2c_errors++;
    }
    else if (got != want)
    {
      mismatches++;
    }
  }
  return report(S_STRESS, (i2c_errors || mismatches) ? T_FAIL : T_PASS,
                "100 writes: %lu I2C errors; %lu mismatches",
                (unsigned long)i2c_errors, (unsigned long)mismatches);
}

/* ---- SAI ------------------------------------------------------------------- */

static void sai_stop(void)
{
  __HAL_SAI_DISABLE(sai_b);
  __HAL_SAI_DISABLE(sai_a);
  uint32_t start = HAL_GetTick();
  while (((sai_a->Instance->CR1 | sai_b->Instance->CR1) & SAI_xCR1_SAIEN)
         && HAL_GetTick() - start < 3U)
  {
  }
  sai_a->Instance->CR2 |= SAI_xCR2_FFLUSH;
  sai_b->Instance->CR2 |= SAI_xCR2_FFLUSH;
  __HAL_SAI_CLEAR_FLAG(sai_a, SAI_FLAG_OVRUDR);
  __HAL_SAI_CLEAR_FLAG(sai_b, SAI_FLAG_OVRUDR);
}

/* PLL2 (the SAI clock), 98.304 MHz on P from either source, so the SAI's own dividers
 * stay as they are. HSI: same as PeriphCommonClock_Config(). HSE: 12.288 x 40 / 5. */
static HAL_StatusTypeDef sai_clock(uint8_t from_hse)
{
  RCC_PeriphCLKInitTypeDef clk = {0};
  clk.PeriphClockSelection = RCC_PERIPHCLK_SAI1;
  clk.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLL2;
  clk.PLL2.PLL2Source = from_hse ? RCC_PLLSOURCE_HSE : RCC_PLLSOURCE_HSI;
  clk.PLL2.PLL2M = 1;
  clk.PLL2.PLL2N = from_hse ? 40 : 30;
  clk.PLL2.PLL2P = 5;
  clk.PLL2.PLL2Q = 2;
  clk.PLL2.PLL2R = 2;
  clk.PLL2.PLL2RGE = RCC_PLLVCIRANGE_1;
  clk.PLL2.PLL2FRACN = from_hse ? 0 : 5898;
  clk.PLL2.PLL2ClockOut = RCC_PLL2_DIVP;
  return HAL_RCCEx_PeriphCLKConfig(&clk);
}

static HAL_StatusTypeDef hse_set(uint32_t state)
{
  RCC_OscInitTypeDef osc = {0};
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = state;
  osc.PLL.PLLState = RCC_PLL_NONE;
  return HAL_RCC_OscConfig(&osc);
}

/* HSE frequency from the SAI word rate (2 words per frame, 1 frame per 256 HSE cycles),
 * timed with the CPU clock, which comes from HSI (about 1%). 0 = the SAI is not running.
 * Only valid while the SAI runs from HSE. */
static uint32_t measure_hse(void)
{
  SAI_Block_TypeDef *a = sai_a->Instance;
  uint32_t words = 0, start = 0;
  uint32_t t0 = DWT->CYCCNT;

  __HAL_SAI_ENABLE(sai_a);
  while (words < 4801U)
  {
    if ((a->SR & SAI_xSR_FLVL) != 0U)
    {
      (void)a->DR;
      if (words++ == 0U)
      {
        start = DWT->CYCCNT;
      }
    }
    if (DWT->CYCCNT - t0 > SystemCoreClock / 2U)
    {
      sai_stop();
      return 0;
    }
  }
  uint32_t cycles = DWT->CYCCNT - start;
  sai_stop();
  return (uint32_t)((uint64_t)(words - 1U) * 128U * SystemCoreClock / cycles);
}

/* The codec and PH0 share one clock. Try it as a logic-level clock, then a low-swing
 * clock, then a crystal on PH0/PH1. Call with the SAI stopped. */
static uint8_t test_hse(void)
{
  static const struct { uint32_t state; const char *name; } modes[] = {
    { RCC_HSE_BYPASS_DIGITAL, "logic-level clock" },
    { RCC_HSE_BYPASS, "low-swing clock" },
    { RCC_HSE_ON, "crystal" },
  };
  uint32_t found = 0;

  /* Start from scratch each run. HSE can only be turned off once PLL2 has left it. */
  (void)sai_clock(0);
  for (; found < 3U; found++)
  {
    (void)hse_set(RCC_HSE_OFF);
    if (hse_set(modes[found].state) == HAL_OK)
    {
      break;
    }
  }
  if (found == 3U)
  {
    (void)hse_set(RCC_HSE_OFF);
    return report(S_HSE, T_FAIL, "no clock on PH0 (oscillator power/enable, MCU_HSE_IN trace)");
  }

  uint32_t hz = (sai_clock(1) == HAL_OK) ? measure_hse() : 0U;
  if (hz < 11919000U || hz > 12657000U)   /* 12.288 MHz +/- 3% */
  {
    (void)sai_clock(0);
    return report(S_HSE, T_FAIL, "%s on PH0 but about %lu kHz; need 12288",
                  modes[found].name, (unsigned long)(hz / 1000U));
  }
  return report(S_HSE, T_PASS, "%s on PH0; about %lu kHz", modes[found].name,
                (unsigned long)(hz / 1000U));
}

/* The input register follows the pin level even while the SAI drives the pin. */
static uint8_t test_clock_pins(void)
{
  const uint32_t fs = GPIO_PIN_4, bclk = GPIO_PIN_5;
  uint32_t seen_high = 0, seen_low = 0;

  /* FS is high for only 1 of 128 bits, so take many samples. */
  for (uint32_t i = 0; i < 200000U; i++)
  {
    uint32_t v = GPIOE->IDR;
    seen_high |= v;
    seen_low |= ~v;
  }
  uint32_t ok = seen_high & seen_low;
  if ((ok & fs) && (ok & bclk))
  {
    return report(S_CLKPINS, T_PASS, "BCLK and FS toggle at the STM32");
  }
  return report(S_CLKPINS, T_FAIL, "not toggling:%s%s (short?)",
                (ok & bclk) ? "" : " BCLK/PE5",
                (ok & fs) ? "" : " FS/PE4");
}

/* Test word i of the transmit stream (slot 0, slot 1, slot 0, ...): pseudo-random. */
static uint32_t pattern(uint32_t i)
{
  uint32_t v = (i + 1U) * 2654435761U;
  v ^= v >> 15;
  v *= 2246822519U;
  v ^= v >> 13;
  return v & SAMPLE_MASK;
}

/* Send LOOP_FRAMES frames of the pattern while capturing the last CHECK_FRAMES into
 * codec_test_rx. The FIFOs are polled with interrupts off (21 ms). Leaves the SAI
 * running. Returns NULL if OK, else what went wrong. */
static const char *transfer(void)
{
  SAI_Block_TypeDef *a = sai_a->Instance, *b = sai_b->Instance;
  const uint32_t total = 2U * LOOP_FRAMES, first = total - 2U * CHECK_FRAMES;
  uint32_t tx = 0, rx = 0;
  const char *err = NULL;

  sai_stop();
  memset(codec_test_rx, 0, sizeof(codec_test_rx));
  /* FLVL: 0 = empty, 5 = full. */
  while ((b->SR & SAI_xSR_FLVL) != (5U << SAI_xSR_FLVL_Pos) && tx < 8U)
  {
    b->DR = pattern(tx++);
  }

  __disable_irq();
  uint32_t t0 = DWT->CYCCNT;
  __HAL_SAI_ENABLE(sai_b);     /* slave first, so both start on the same frame */
  __HAL_SAI_ENABLE(sai_a);
  while (rx < total)
  {
    if ((b->SR & SAI_xSR_FLVL) != (5U << SAI_xSR_FLVL_Pos))
    {
      b->DR = pattern(tx++);
    }
    if ((a->SR & SAI_xSR_FLVL) != 0U)
    {
      uint32_t v = a->DR & SAMPLE_MASK;
      if (rx >= first)
      {
        codec_test_rx[rx - first] = v;
      }
      rx++;
    }
    if (DWT->CYCCNT - t0 > SystemCoreClock / 10U)   /* 100 ms */
    {
      err = "timeout: the STM32's SAI is not running";
      break;
    }
  }
  if (err == NULL && ((a->SR | b->SR) & SAI_xSR_OVRUDR))
  {
    err = "SAI FIFO overrun/underrun during the test";
  }
  __enable_irq();

  /* Silence from here on: the TX FIFO runs empty. */
  return err;
}

/* Bits that were seen both high and low in slot s. */
static uint32_t toggling_bits(uint32_t s)
{
  uint32_t all_or = 0, all_and = SAMPLE_MASK;
  for (uint32_t i = s; i < 2U * CHECK_FRAMES; i += 2U)
  {
    all_or |= codec_test_rx[i];
    all_and &= codec_test_rx[i];
  }
  return all_or & ~all_and;
}

static void test_adc(void)
{
  const char *err = transfer();
  if (err != NULL)
  {
    report(S_ADC, T_INFO, "%s", err);
  }
  else if (toggling_bits(0) || toggling_bits(1))
  {
    report(S_ADC, T_INFO, "data arrives on PE6 (codec to STM32 works)");
  }
  else
  {
    report(S_ADC, T_INFO, "constant data on PE6: 0x%06lX", (unsigned long)codec_test_rx[0]);
  }
}

/* Ways the received stream can relate to the sent one. */
typedef enum { M_EXACT, M_SWAPPED, M_LATE, M_EARLY, M_COUNT } Match;

static uint32_t count_errors(Match m, uint32_t lag)
{
  const uint32_t first = 2U * (LOOP_FRAMES - CHECK_FRAMES);
  uint32_t errors = 0;
  for (uint32_t i = 0; i < 2U * CHECK_FRAMES; i++)
  {
    uint32_t src = first + i - 2U * lag;
    uint32_t want = pattern((m == M_SWAPPED) ? (src ^ 1U) : src);
    uint32_t got = codec_test_rx[i];
    if (m == M_LATE)
    {
      want >>= 1;
      got &= SAMPLE_MASK >> 1;
    }
    else if (m == M_EARLY)
    {
      want = (want << 1) & SAMPLE_MASK;
      got &= SAMPLE_MASK & ~1U;
    }
    errors += (got != want);
  }
  return errors;
}

static uint8_t test_loopback(void)
{
  uint8_t readback = 0;

  /* Serial output slot 0 <- serial input 0, slot 1 <- serial input 1 (values 8 and 9). */
  if (ADAU1372_WriteReg(&dev, ADAU1372_REG_SOUT_SOURCE_0_1, 0x98) != HAL_OK
      || ADAU1372_ReadReg(&dev, ADAU1372_REG_SOUT_SOURCE_0_1, &readback) != HAL_OK
      || readback != 0x98)
  {
    return report(S_LOOPBACK, T_FAIL, "could not set the routing (read 0x%02X)", readback);
  }

  const char *err = transfer();
  if (err != NULL)
  {
    return report(S_LOOPBACK, T_FAIL, "%s", err);
  }
  if (!toggling_bits(0) && !toggling_bits(1))
  {
    return report(S_LOOPBACK, T_FAIL, "constant 0x%06lX on PE6: check PE3/PE6/BCLK/FS (see adc line)",
                  (unsigned long)codec_test_rx[0]);
  }

  Match best_m = M_EXACT;
  uint32_t best_lag = 0, best = 2U * CHECK_FRAMES + 1U;
  for (uint32_t m = 0; m < M_COUNT; m++)
  {
    for (uint32_t lag = 0; lag <= MAX_LAG; lag++)
    {
      uint32_t e = count_errors((Match)m, lag);
      if (e < best)
      {
        best = e;
        best_m = (Match)m;
        best_lag = lag;
      }
    }
  }
  if (best == 0U && best_m == M_EXACT)
  {
    return report(S_LOOPBACK, T_PASS, "%u words bit-exact; delay %lu frames",
                  (unsigned)(2U * CHECK_FRAMES), (unsigned long)best_lag);
  }
  if (best > CHECK_FRAMES)
  {
    return report(S_LOOPBACK, T_FAIL, "data toggles but does not match (BCLK/FS wiring or format?)");
  }
  static const char *const what[M_COUNT] = {
    "right alignment", "slots swapped", "one bit late", "one bit early"
  };
  return report(S_LOOPBACK, T_FAIL, "%s; %lu of %u words wrong", what[best_m],
                (unsigned long)best, (unsigned)(2U * CHECK_FRAMES));
}

/* ---- Sequence -------------------------------------------------------------- */

/* Keep the test pattern out of the speakers: DACs muted, output stages powered down. */
static uint8_t silence_outputs(void)
{
  uint8_t op = 0, dac = 0;
  return ADAU1372_UpdateBits(&dev, ADAU1372_REG_DAC_CTRL, 0x18, 0x18) == HAL_OK
         && ADAU1372_UpdateBits(&dev, ADAU1372_REG_OP_STAGE_CTRL, 0x0F, 0x0F) == HAL_OK
         && ADAU1372_ReadReg(&dev, ADAU1372_REG_DAC_CTRL, &dac) == HAL_OK
         && ADAU1372_ReadReg(&dev, ADAU1372_REG_OP_STAGE_CTRL, &op) == HAL_OK
         && (dac & 0x18) == 0x18 && (op & 0x0F) == 0x0F;
}

static void run_once(const ADAU1372_ConfigTypeDef *cfg)
{
  /* BCLK and FS run from the start; nothing is sent, so the data is silent. */
  sai_stop();
  (void)test_hse();      /* if it fails, the SAI runs from HSI and the rest still runs */
  __HAL_SAI_ENABLE(sai_a);

  /* Independent of I2C, so the clocks are checked even if the control port is dead. */
  uint8_t clocks_ok = test_clock_pins();

  if (!test_bus() || !test_address() || !test_regs())
  {
    return;
  }

  adau1372_pll_lock = 0;
  adau1372_init_readback = 0;
  HAL_StatusTypeDef st = ADAU1372_Init(&dev, cfg);
  uint8_t init_step = adau1372_init_step;
  uint8_t silent = (st == HAL_OK) && silence_outputs();
  uint8_t init_ok;
  if (st != HAL_OK)
  {
    init_ok = report(S_INIT, T_FAIL, "stopped at step %u; readback 0x%02X; I2C error 0x%lX",
                     init_step, adau1372_init_readback, (unsigned long)i2c->ErrorCode);
  }
  else if (!silent)
  {
    init_ok = report(S_INIT, T_FAIL, "could not mute the outputs");
  }
  else
  {
    init_ok = report(S_INIT, T_PASS, "codec configured");
  }

  if (init_step == 1U || init_step == 2U)
  {
    /* Init failed before or during the lock check, so there is no valid answer. */
    return;
  }
  uint8_t mclk_ok = report(S_MCLK, adau1372_pll_lock ? T_PASS : T_FAIL,
                           adau1372_pll_lock ? "PLL locked" : "PLL not locked: no MCLK at codec pin 39 (MCU_HSE_IN)?");
  if (!init_ok || !mclk_ok)
  {
    return;
  }
  if (!test_stress() || !clocks_ok)
  {
    return;
  }
  test_adc();
  test_loopback();
}

static void leds_set(uint32_t pins, uint8_t on)
{
  uint8_t level = LED_ACTIVE_LOW ? !on : on;
  HAL_GPIO_WritePin(GPIOC, (uint16_t)pins, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* LED check at power-up: red, green, yellow, blue light one after the other. */
static void leds_init(void)
{
  static const uint16_t order[] = { LED_RED, LED_GREEN, LED_YELLOW, LED_BLUE };
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  leds_set(LED_ALL, 0);
  gpio.Pin = LED_ALL;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &gpio);
  for (uint32_t i = 0; i < 4U; i++)
  {
    leds_set(order[i], 1);
    HAL_Delay(400);
    leds_set(order[i], 0);
  }
}

/* Green = pass, yellow = pass with warnings, red blinks = numbers of the failed steps.
 * Green or yellow stays on until the next result. */
static void show_leds(void)
{
  leds_set(LED_GREEN, codec_test_overall == T_PASS);
  leds_set(LED_YELLOW, codec_test_overall == T_WARN);
  for (uint32_t s = 0; s < S_COUNT; s++)
  {
    if (codec_test_results[s].status != T_FAIL)
    {
      continue;
    }
    HAL_Delay(1000);
    for (uint32_t i = 0; i <= s; i++)
    {
      leds_set(LED_RED, 1);
      HAL_Delay(200);
      leds_set(LED_RED, 0);
      HAL_Delay(300);
    }
  }
}

/* Level of a button pin. A pin that follows the internal pull has nothing driving it. */
static const char *button_level(GPIO_TypeDef *port, uint32_t pin)
{
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = pin;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(port, &gpio);
  HAL_Delay(2);
  uint32_t up = port->IDR & pin;
  gpio.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(port, &gpio);
  HAL_Delay(2);
  uint32_t down = port->IDR & pin;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(port, &gpio);
  return (up && down) ? "high" : (!up && !down) ? "low" : "open";
}

/* Information only: hold a button through a run and see its level change. */
static void show_buttons(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  const char *power = button_level(GPIOA, GPIO_PIN_0);
  const char *mode = button_level(GPIOC, GPIO_PIN_1);
  snprintf(codec_test_buttons, sizeof(codec_test_buttons), "power %s; mode %s", power, mode);
}

void CodecTest_Run(SAI_HandleTypeDef *sai_rx, SAI_HandleTypeDef *sai_tx,
                   const ADAU1372_ConfigTypeDef *cfg)
{
  sai_a = sai_rx;
  sai_b = sai_tx;
  dev.hi2c = i2c;

  /* Cycle counter for transfer()'s timeout. */
  DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* The SAI init makes PE2 an MCLK output; the PCB does not use it. */
  HAL_GPIO_DeInit(GPIOE, GPIO_PIN_2);

  leds_init();

  while (1)
  {
    memset(codec_test_results, 0, sizeof(codec_test_results));
    dev.addr = ADAU1372_I2C_ADDR_BASE;
    leds_set(LED_BLUE, 1);
    show_buttons();
    run_once(cfg);
    leds_set(LED_BLUE, 0);

    /* Everything that did not run counts as skipped; a skip means no overall pass. */
    Test_Status overall = T_PASS;
    for (uint32_t s = 0; s < S_COUNT; s++)
    {
      if (codec_test_results[s].status == T_NOT_RUN)
      {
        report((Test_Step)s, T_SKIP, "an earlier step failed");
      }
      Test_Status st = codec_test_results[s].status;
      if (st == T_FAIL || st == T_SKIP)
      {
        overall = T_FAIL;
      }
      else if (st == T_WARN && overall == T_PASS)
      {
        overall = T_WARN;
      }
    }
    codec_test_overall = overall;
    codec_test_runs++;
    show_leds();
    HAL_Delay(TEST_PERIOD_MS);
  }
}
