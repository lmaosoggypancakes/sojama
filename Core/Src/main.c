/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "board.h"
#include "cal_store.h"
#include "adau1372.h"
#include "audio_clip.h"
#include "audio.h"
#include "anc.h"
#include "uart_comm.h"
#include "codec_test.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c2;

SAI_HandleTypeDef hsai_BlockA1;
SAI_HandleTypeDef hsai_BlockB1;

/* USER CODE BEGIN PV */
#if defined(BOARD_PCB)
I2C_HandleTypeDef hi2c1;   /* PCB: the codec is on I2C1 (PB8 SCL, PB9 SDA) */
#define CODEC_I2C (&hi2c1)
#else
#define CODEC_I2C (&hi2c2) /* Nucleo: the codec breakout is on I2C2 (PF1 SCL, PF0 SDA) */
#endif
ADAU1372_HandleTypeDef codec = { .hi2c = CODEC_I2C, .addr = ADAU1372_I2C_ADDR_BASE };

/* Matches SAI1: 48 kHz, 4 x 32-bit TDM slots, STM32 drives BCLK and a
 * 1-bit frame sync pulse. The codec's MCLK is 12.288 MHz: on the PCB from its oscillator,
 * which also feeds PH0 (HSE); on the Nucleo from the STM32 (SAI1_MCLK_A, PE2). */
static const ADAU1372_ConfigTypeDef codec_cfg = {
  .mclk_hz      = 12288000,
  .sample_rate  = 48000,
  .tdm_slots    = 4,
  .slot_bits    = 32,
  .clock_master = 0,
  .lrclk_pulse  = 1,
  .lrclk_invert = 0,   /* datasheet Table 20 says 1 for TDM; try 1 if there is no sound */
  .headphone_out = 1,
};


/* What plays when not recording or playing back, changeable from the debugger:
 * 0 = song clip, 1 = mic passthrough (mic 1 left, mic 2 right), 2 = silence,
 * 3 = test tone on both speakers (TONE_HZ at TONE_LEVEL),
 * 4 = ANC demo (see below), 5 = speaker identification test (see below),
 * 6 = speaker 1 crosstalk test (see below), 7 = four-mic monitor (see mic4_peak).
 * Also set over the UART: a line "0".."7" (see handle_command). */
volatile uint8_t audio_mode = 4;
#define TONE_HZ    1000.0f
#define TONE_LEVEL 0.25f     /* peak, fraction of full scale: -12 dBFS */
static Audio_Tone tone;

/* ANC demo (audio_mode 4), feedforward FxLMS (anc.c):
 *   mic 1 (PA3 / A0)   = reference mic: put it near the noise source (speaker 2)
 *   mic 2 (PA2 / A1)   = error / feedback mic: put it where you want quiet
 *   speaker 1 (left)   = anti-noise: aim it at mic 2
 *   speaker 2 (right)  = noise source: a tone at ANC_HZ
 * Start-up (3.5 s, speaker 2 silent): 0.5 s of silence to measure mic 2's background,
 * then 3 s of quiet white noise on speaker 1 to learn the speaker 1 -> mic 2 path. The
 * result is sent as "ANC,cal,<snr>,<ok>": if mic 2 hears speaker 1 too poorly over its
 * own background (anc.cal_snr_db below -10 dB), the path model is not trusted and ANC
 * stays off (ok = 0) rather than making things worse. Then ANC stays on (blue LED)
 * and mic 2's level is sent every 3 s as "ANC,on,<level>" in tenths of a dB.
 * Set ANC_CONTINUOUS to 0 to alternate 3 s off / 3 s on instead, which also reports
 * "ANC,off,<level>" and "ANC,on,<level>,<reduction>" (anc.reduction_db). */
#define ANC_CONTINUOUS  1
/* 1 = speaker 2 plays the ANC_HZ noise tone; 0 = no built-in noise (use an outside
 * source, e.g. a phone, near mic 1). */
#define ANC_PLAY_NOISE  0
#define ANC_HZ          500.0f
#define ANC_NOISE_LEVEL 0.25f    /* -12 dBFS */
#define ANC_PROBE_LEVEL 0.1f     /* calibration white noise peak, -20 dBFS */
/* Calibration white noise peak per ear, % of full scale (command "probe"): 10 % =
 * ANC_PROBE_LEVEL; each doubling is +6 dB of SNR. An ear whose error mic hears its
 * speaker poorly (sealed padding, weak coupling) calibrates better louder. Up to
 * ANC_PROBE_MAX_PCT, for the ears' sake. The saved model does not depend on it. */
#define ANC_PROBE_MAX_PCT 40U
static uint8_t anc_probe_pct[2] = { 10U, 10U };
/* ANC frequency limit (from esp_anc): the reference is low-passed at this frequency, so
 * the anti-noise only works below it (-3 dB at the cutoff, -12 dB per octave above).
 * ANC cancels low frequencies well; higher up the speaker -> mic model is weakest and the
 * quiet zone is only a few cm, so there the anti-noise mostly adds sound. 0 = no limit.
 * Changeable from Live Watch while ANC runs. */
#define ANC_LP_HZ 400U
volatile uint32_t anc_lp_hz = ANC_LP_HZ;
/* Where mode 4's anti-noise (and the calibration white noise) plays: 0 = codec L output,
 * 1 = codec R output, 2 = both. Set from the ear ("side A" / "side B") each time mode 4
 * starts; from the debugger it can be changed after that, before calibration ends. The
 * ANC_PLAY_NOISE tone uses the other side, so it is off with 2. */
volatile uint8_t anc_speaker = 1;
/* Widest tap spacing of the dilated ANC filter (1..ANC_W_STRIDE_MAX); the spacing in
 * use also depends on anc_lp_hz (see anc.h). 1 = the original 64 adjacent taps. */
volatile uint32_t anc_dil = ANC_W_STRIDE_MAX;
static uint32_t anc_lp_applied = UINT32_MAX;
Anc anc;
/* Set-up handshake: anything that clears or reshapes `anc` (Anc_Init on entering mode 4,
 * Anc_SetLowpass / Anc_SetMaxStride when anc_lp_hz / anc_dil change) is done by the main
 * loop, not the audio interrupt, which it would hold up for several blocks. The interrupt
 * only touches `anc` while anc_ready is set (and plays silence otherwise); the main loop
 * clears anc_ready first. The interrupt can preempt the main loop but not the other way
 * round, so once anc_ready reads 0 in the main loop the interrupt is not using `anc`. */
static volatile uint8_t anc_ready;
static volatile uint8_t anc_setup_req;   /* interrupt -> main loop: entering mode 4 */
/* Saved calibrations (cal_store.c), one slot per ear: 0 = A (right), 1 = B (left). On
 * entering mode 4 / 8 a loop with a saved calibration starts from it, without
 * calibrating; "cal" (or "cal A" / "cal B") calibrates afresh, "save" keeps the current
 * one. Mode 4 runs one ear's loop alone ("side A" / "side B"; it starts on BOARD_ANC_SIDE), the same
 * loop and slot as in mode 8, so each ear can be calibrated and saved on its own. */
static volatile uint8_t anc_side_req = BOARD_ANC_SIDE;  /* command "side": 0 = A, 1 = B */
static uint8_t anc_side = BOARD_ANC_SIDE;  /* mode 4's ear, set with the loop (set-up) */
static volatile uint8_t anc_force_cal;    /* main loop: next mode 4 set-up calibrates */
static uint8_t anc_from_saved;            /* mode 4's loop started from the saved one */
/* Mode 4 calibration diagnostics: largest |error mic sample| (raw, DC included: clipping
 * shows as ~8388608) while calibrating. */
static volatile uint32_t anc_cal_err_peak;

/* Dual ANC (audio_mode 8): two copies of the ANC demo, one per side, using all four mics
 * (pins per board in board.h, BOARD_ANC_*; the Nucleo's, checked with mode 5: AIN0 = R err,
 * AIN1 = R ref, AIN2 = L err, AIN3 = L ref; its codec outputs are crossed, L drives the
 * right speaker):
 *   ANC A (right): reference AIN1, error AIN0, anti-noise on codec output L (0)
 *   ANC B (left):  reference AIN3, error AIN2, anti-noise on codec output R (1)
 * On the PCB, A is reference AIN3, error AIN2, codec R.
 * Both pairings differ from esp_anc's table (different board).
 * As on the ESP, calibration runs one loop at a time so each learns its own speaker ->
 * error mic path without the other speaker in it: A calibrates (B silent), then B
 * (A running but held silent), then both run continuously. Keep the room quiet for the
 * whole 7 s. B1 / "a" pause and resume both loops; "a A" / "a B" switch one. Unlike the
 * ESP, which ran B on its second core, both loops run in the one audio interrupt. */
typedef struct
{
  char name;
  uint8_t ref, err;     /* codec inputs (AIN number) */
  uint8_t spk;          /* codec output: 0 = L, 1 = R */
  const char *side;
} Dual_Cfg;
/* Per board (board.h). Not const: the pins can be changed from the debugger, used from
 * the next mode 4 / 8 start (or "cal"). */
Dual_Cfg dual_cfg[2] = {
  { 'A', BOARD_ANC_A_REF, BOARD_ANC_A_ERR, BOARD_ANC_A_SPK, "right" },
  { 'B', BOARD_ANC_B_REF, BOARD_ANC_B_ERR, BOARD_ANC_B_SPK, "left" },
};
static Anc anc_dual[2];
/* dual_stage: the loop calibrating now (0 = A, 1 = B), or DUAL_RUN when none is. Loops
 * waiting to calibrate (dual_pending) are not run at all; the others run, held silent
 * while one calibrates so it learns only its own speaker. */
#define DUAL_RUN 2U
static volatile uint8_t dual_stage = DUAL_RUN;
static volatile uint8_t dual_pending;     /* bit i: loop i still has to calibrate */
static uint8_t dual_from_saved;           /* bit i: loop i started from its saved calibration */
static volatile uint8_t dual_enabled = 1;             /* both loops on (1) or paused (0) */
/* Each loop on its own ("a A" / "a B"), kept across recalibration. A loop runs when
 * dual_enabled, its dual_loop_on and its cal_ok are all set. */
static volatile uint8_t dual_loop_on[2] = { 1, 1 };
/* Set-up handshake, as for mode 4 (anc_ready): the main loop does Anc_Init.
 * dual_setup_req: bit i = (re)start loop i (entering mode 8: both; "cal A": A only);
 * dual_force_cal: bit i = calibrate it even if a calibration is saved. */
static volatile uint8_t dual_ready;
static volatile uint8_t dual_setup_req;
static volatile uint8_t dual_force_cal;
static uint32_t dual_lp_applied = UINT32_MAX;
/* Mode button (B1) presses in modes 4 / 8, reported by the main loop: the interrupt
 * sets BTN_EV_TOGGLED or BTN_EV_IGNORED. */
#define BTN_EV_TOGGLED 1U
#define BTN_EV_IGNORED 2U
static volatile uint8_t btn_event;

/* Apply dual_enabled / dual_loop_on to the loops. From the audio interrupt, or from the
 * main loop with interrupts off. */
static void dual_apply_enabled(void)
{
  for (uint32_t i = 0; i < 2U; i++)
  {
    anc_dual[i].enabled = (dual_enabled && dual_loop_on[i]) ? 1U : 0U;
  }
}
/* Anc_Process() execution time, from the DWT cycle counter (160 cycles = 1 us; one
 * frame is 3333 cycles, a block of AUDIO_BLOCK_FRAMES 26667). All-time maxima per ANC phase, plus a
 * 1 s window sent over UART as "TIME,<avg>,<max>,<isr max>" (cycles; the window's
 * average and maximum per call, and the longest block processing time). Write 0
 * to the maxima in Live Watch to restart them. */
volatile uint32_t anc_cycles_last;
volatile uint32_t anc_cycles_max_cal;   /* calibration (quiet + white noise) */
volatile uint32_t anc_cycles_max_off;   /* OFF periods (alternating mode only) */
volatile uint32_t anc_cycles_max_on;    /* ANC running */
static uint32_t anc_win_sum;
static uint32_t anc_win_count;
static uint32_t anc_win_max;
static Audio_Tone anc_noise;
static uint8_t anc_last_mode = 0xFF;

/* "Is it cancelling?" for Live Watch (ANC demo, after calibration). Both mics' levels
 * are measured every 0.5 s (dBFS, sine-equivalent; the whole signal, so play a noise
 * louder than the room). Each measurement is filed under ANC on or paused (mode button), and
 * a window in which it was pressed is thrown away.
 *   anc_mic1_db, anc_mic2_db       latest levels (reference mic, error mic)
 *   anc_mic2_on_db / _off_db       latest error mic level with ANC on / paused
 *   anc_reduction_db               _off - _on: how much quieter mic 2 is with ANC (> 0 =
 *                                  cancelling, < 0 = making it louder)
 *   anc_reduction_vs_ref_db        the same, measured relative to mic 1, so it is not
 *                                  fooled by the noise source getting louder or quieter
 * Toggle it a few times, waiting ~3 s each, and watch the reduction.
 * Why it might not cancel (same 0.5 s windows):
 *   anc_out_db       anti-noise level on speaker 1 (the limit, anc.max_out = 0.25, is
 *                    -12 dBFS): near -12 = speaker 1 is as loud as allowed
 *   anc_clip_pct     % of samples at the limit: above a few % = limited by the cap
 *   anc_xf_db        reference mic filtered through the speaker -> mic 2 model, vs
 *   anc_xf_floor_db  the floor on it in the step size: xf below the floor means the
 *                    filter adapts slower than mu says (the leak then holds W small) */
#define ANC_MEAS_FRAMES 24000U   /* 0.5 s */
volatile float anc_mic1_db, anc_mic2_db;
volatile float anc_mic2_on_db, anc_mic2_off_db, anc_reduction_db;
volatile float anc_rel_on_db, anc_rel_off_db, anc_reduction_vs_ref_db;
volatile float anc_out_db, anc_clip_pct, anc_xf_db;
volatile float anc_xf_floor_db;   /* anc.xf_floor in the same units (set by calibration) */
static float anc_meas_out_acc;
static uint32_t anc_meas_clip0;
static float anc_meas_acc[2];
static uint32_t anc_meas_n;
static uint8_t anc_meas_enabled;
static uint8_t anc_meas_have_on, anc_meas_have_off;

/* Speaker identification test (audio_mode 5): 1 s of a low tone (440 Hz) on speaker 1
 * (left, pins 22/21) with the green LED, then 1 s of a high tone (880 Hz) on speaker 2
 * (right, pins 26/25) with the blue LED, repeating. Each switch is also sent over UART
 * as "SPK,1,left,low" / "SPK,2,right,high". */
#define SPK_ID_FRAMES 48000U
static Audio_Tone spk_tone[2];
static uint32_t spk_frames;
static volatile uint8_t spk_report;   /* 1 or 2: speaker that just started, for the UART */

/* Crosstalk test (audio_mode 6): how strongly the anti-noise speaker (speaker 1) reaches
 * each mic. Speaker 1 plays a XTALK_HZ tone for 2 s, then is silent for 2 s, repeating;
 * speaker 2 stays silent. During each period (after XTALK_SETTLE) the level of XTALK_HZ
 * at each mic is measured, so other sounds in the room are ignored. Results, in dBFS:
 * xtalk_on_db[mic] / xtalk_off_db[mic], and their difference xtalk_gain_db[mic] (how far
 * speaker 1 lifts that mic above its background at XTALK_HZ). Sent over UART after
 * each period as "XTALK,<on|off>,<mic1>,<mic2>" in tenths of a dB. */
#define XTALK_HZ       200.0f
#define XTALK_LEVEL    0.25f      /* -12 dBFS */
#define XTALK_FRAMES   96000U     /* 2 s per period */
#define XTALK_SETTLE   9600U      /* 0.2 s ignored at the start of each period */
static Audio_Tone xtalk_tone;
static Audio_ToneLevel xtalk_level[2];
static uint32_t xtalk_frames;
static uint8_t xtalk_on;
volatile float xtalk_on_db[2];
volatile float xtalk_off_db[2];
volatile float xtalk_gain_db[2];
static volatile uint8_t xtalk_report;    /* set when a period's levels are ready */
static uint8_t xtalk_report_on;
/* Mic levels, updated every 100 ms: [0] = mic 1, [1] = mic 2 (PA3 / PA2 on the STM32
 * ADC, or AIN0 / AIN1 on the codec; see MIC_SOURCE_ADC), [2] = codec AIN2, [3] = codec
 * AIN3 (metered only; nothing else uses them yet).
 * Watch mic_meter[n].peak / .peak_pct while talking. */
volatile Audio_Meter mic_meter[4];
/* Four-mic monitor (audio_mode 7, as in esp_anc): the speakers stay silent and, with
 * stream_mode 1, all four codec inputs are sent every 50 ms as
 * "MIC4,<p0>,<p1>,<p2>,<p3>\r\n" (each the largest |sample - dc| of AIN0..AIN3 in the
 * period, 0..8388608 as in the MIC line; Tests/mic4_plot.py). Also sent in mode 5
 * (speaker identification: which mics hear which speaker). */
static uint32_t mic4_peak[4];
/* The last 50 ms peak of AIN0..3 (raw, 0..8388608) in modes 5 / 7 / 8 with stream_mode 1:
 * global so a variable plotter (STM32CubeMonitor) can graph it over SWD. */
volatile uint32_t mic4_report[4];

/* ---- Debugger panel: everything the serial console gives, for Live Watch over SWD
 * (the PCB has no console). Add `dbg` to Live Watch and expand it.
 *
 * Commands: Tests/swd_console.py (type them as on the serial console), or write a
 * number into dbg.cmd. The main loop runs it as the serial command
 * below and sets dbg.cmd back to 0 (dbg.cmd_done counts them); the result shows in
 * dbg.text[0] (newest line first; the same lines the console prints).
 *     1 cal        (mode 4: its ear; mode 8: both)     11 cal A     12 cal B
 *     2 save       (mode 4: its ear; mode 8: both)     21 save A    22 save B
 *     3 side A     4 side B     (mode 4's ear)
 *     5 a          (pause / resume ANC, like the mode button)  41 a A   42 a B
 *     6 saved      (lists the kept calibrations in dbg.log)
 *    31 forget A  32 forget B  33 forget (both)
 *   100..108       mode 0..8 (writing audio_mode directly works too)
 *   500+N          probe N    (calibration hiss, % of full scale, both ears, 1..40)
 *   600+N / 700+N  probe A N / probe B N
 * anc_lp_hz and anc_dil can be written directly, as before ("lp" / "dil").
 *
 * Read-outs (any mode unless noted):
 *   mic_pct[n]     codec input AINn: largest |sample - dc| over the last second, % of
 *                  full scale (the mic test: mode 7 keeps the speakers silent)
 *   mic_clip[n]    blocks in which AINn came within 2 % of full scale (clipping: turn
 *                  that mic's gain down); write 0 to restart the count
 *   spk_L_pct[n] / spk_R_pct[n]   mode 5: AINn's peak while the codec L (440 Hz) /
 *                  codec R (880 Hz) tone played (its last 0.9 s); spk_L_loudest /
 *                  spk_R_loudest = the input that heard it most (its ear's error mic)
 *   loop[0..1]     ANC A (right) / B (left): idle, calibrating, on, paused, kept off
 *   snr_db, residual_db, delay, verdict: each loop's calibration (or the kept one)
 *   cal_err_peak_pct  mode 4: error mic peak during its calibration, % (keep < ~50)
 *   saved_seq[i]   save number of slot i in flash (0 = none saved), builtin[i] = 1 when
 *                  a built-in one is compiled in (cal_builtin_<board>.c)
 *   load_pct / load_max_pct  audio interrupt time, % of a block (modes 4 and 8) */
typedef enum
{
  DBG_LOOP_IDLE,         /* not running in this mode */
  DBG_LOOP_CALIBRATING,
  DBG_LOOP_ON,
  DBG_LOOP_PAUSED,       /* mode button / "a" */
  DBG_LOOP_KEPT_OFF      /* calibration judged it untrustworthy: see verdict */
} Dbg_Loop;
#define DBG_LOG_LINES 6U
#define DBG_LOG_CHARS 160U
typedef struct
{
  uint32_t cmd;
  uint32_t cmd_done;
  /* A serial command as text ("cal", "side A", "lp 300", ...), written over SWD by
   * Tests/swd_console.py (first character last); run and cleared like cmd. */
  char     line[32];
  uint32_t log_seq;      /* log lines so far (the console prints the new ones) */
  /* The log lines as text: text[0] = newest (Live Watch shows a char pointer as a string
   * but a char array as single bytes). log[] holds the characters. */
  const char *text[DBG_LOG_LINES];
  char     log[DBG_LOG_LINES][DBG_LOG_CHARS];
  uint8_t  mode;
  char     side;
  float    mic_pct[4];
  uint32_t mic_clip[4];
  float    spk_L_pct[4];
  float    spk_R_pct[4];
  uint8_t  spk_L_loudest, spk_R_loudest;
  Dbg_Loop loop[2];
  float    snr_db[2];
  float    residual_db[2];
  uint32_t delay[2];
  Anc_CalResult verdict[2];
  uint32_t cal_err_peak_pct;
  uint32_t saved_seq[2];
  uint8_t  builtin[2];
  uint32_t load_pct;
  uint32_t load_max_pct;
} Dbg_Panel;
volatile Dbg_Panel dbg;
/* Audio interrupt -> main loop for the read-outs (raw 0..8388608). */
#define DBG_MIC_BLOCKS  (48000U / AUDIO_BLOCK_FRAMES)       /* 1 s */
#define DBG_CLIP_LEVEL  8220836U                            /* 98 % of full scale */
#define SPK_SETTLE_FRAMES 4800U                             /* 0.1 s ignored per tone */
static uint32_t dbg_mic_acc[4], dbg_mic_blocks;
static volatile uint32_t dbg_mic_raw[4];
static uint32_t dbg_spk_acc[4];
static volatile uint32_t dbg_spk_raw[2][4];
volatile uint32_t audio_frames;
/* Audio runs on SAI1 DMA: each DMA half-buffer is AUDIO_BLOCK_FRAMES frames (167 us),
 * processed in the DMA interrupt by Audio_ProcessBlock(). Diagnostics:
 * audio_blocks: blocks processed. audio_isr_max_cycles: longest block processing time
 * (DWT cycles, 160 = 1 us; a block is 167 us = 26667). audio_tx_underruns: times the
 * speaker FIFO ran empty (each one is a click). audio_sai_errors: SAI/DMA errors. */
/* A mic sample reaches the speaker 2 blocks later (one to fill the receive half, one
 * until the matching transmit half plays), plus the codec's filters. 8 frames = 0.33 ms
 * through the buffers (48 frames was 2 ms), which shortens the speaker -> error mic
 * delay ANC has to work against. Smaller blocks mean more interrupts (6000 / s). */
#define AUDIO_BLOCK_FRAMES 8U
#define AUDIO_BUF_WORDS    (2U * AUDIO_BLOCK_FRAMES * 2U)   /* 2 halves x frames x 2 slots */
/* The codec sends all four ADCs (AIN0-3) in TDM slots 0-3; the receive side takes all
 * four, the speakers use slots 0-1. */
#define AUDIO_RX_SLOTS     4U
/* Which codec input each mic is on: mic[0] = reference (AIN3), mic[1] = error (AIN2).
 * Used by ANC, passthrough and the streams. mic_meter[n] always shows codec input n. */
static const uint8_t mic_slot[2] = { 3U, 2U };
/* The same for mode 4: its ear's reference and error inputs (anc_side; set-up). */
static uint8_t mode4_slot[2] = { 3U, 2U };
#define AUDIO_RX_WORDS     (2U * AUDIO_BLOCK_FRAMES * AUDIO_RX_SLOTS)
volatile uint32_t audio_blocks;
volatile uint32_t audio_isr_max_cycles;
/* Blocks whose processing took longer than a block (the speaker then plays stale data
 * and the timing ANC relies on is broken). Should stay 0. */
volatile uint32_t audio_overruns;
volatile uint32_t audio_tx_underruns;
/* Times the mic FIFO overflowed (a sample was lost because the DMA was late). */
volatile uint32_t audio_rx_overruns;
volatile uint32_t audio_sai_errors;
/* Longest block since the main loop last read it (for the AUDIO,stall line). */
volatile uint32_t audio_win_max_cycles;
/* Block processing time for the once-a-second LOAD line (mode 4): sum, count, maximum,
 * taken and cleared by the main loop. */
static volatile uint32_t audio_load_sum, audio_load_n, audio_load_max;
/* Where a block's time goes, summed over the same window: [0] inputs (conversion,
 * meters, peaks, buttons), [1] mode logic without Anc_Process, [2] Anc_Process,
 * [3] outputs and streams. The rest of the block (SAI flags, bookkeeping) is the LOAD
 * average minus these. */
static volatile uint32_t audio_prof[4];
/* CPU budget, from the DWT cycle counter (runs at the 160 MHz core clock). */
#define AUDIO_FRAME_CYCLES (160000000U / 48000U)   /* 3333 */
static uint32_t audio_rx_buf[AUDIO_RX_WORDS];
static uint32_t audio_tx_buf[AUDIO_BUF_WORDS];
static DMA_HandleTypeDef hdma_sai1_a;
static DMA_HandleTypeDef hdma_sai1_b;
static DMA_NodeTypeDef dma_node_sai1_a;
static DMA_NodeTypeDef dma_node_sai1_b;
static DMA_QListTypeDef dma_queue_sai1_a;
static DMA_QListTypeDef dma_queue_sai1_b;

/* Where the mic samples come from:
 * 1 = the STM32's own ADC1 (14-bit). Mic 1 (reference) on A0 = PA3 (ADC1_IN8), mic 2
 *     (error) on A1 = PA2 (ADC1_IN7). Wire each MAX4466 OUT straight to its pin, with no
 *     coupling capacitor: the ADC needs the MAX4466's mid-supply bias, and the MAX4466
 *     must run from 3.3 V (never 5 V). TIM6 triggers a conversion of both channels at the
 *     audio rate and GPDMA1 channel 3 stores them in adc_buf. The speakers still play
 *     through the ADAU1372 over SAI, which also sets the block timing.
 * 0 = the ADAU1372's ADC (AIN0 / AIN1) over SAI, as before. */
#define MIC_SOURCE_ADC 0
#if MIC_SOURCE_ADC
#error "Not ported to the PCB: needs PA2/PA3 wired to the mics, and retunes PLL2 from HSI"
#endif
/* TIM6 runs at 160 MHz / 3333 = 48004.8 Hz. PLL2 is retuned (Audio_ClockForAdc) so
 * the SAI frame rate matches it to 0.3 ppm, so the ADC and SAI only drift apart by about
 * one sample every 70 s; Adc_ReadBlock() absorbs that by repeating or skipping one. */
#define ADC_TIM_PERIOD   3333U
#define ADC_OVERSAMPLE   1          /* 1 = average 8 conversions per sample (see Adc_Start) */
#define ADC_BUF_FRAMES   256U                    /* 5.3 ms ring of (mic 1, mic 2) pairs */
#define ADC_LAG_TARGET   (AUDIO_BLOCK_FRAMES + 12U)  /* frames between write and read */
#define ADC_LAG_MIN      (AUDIO_BLOCK_FRAMES + 4U)
#define ADC_LAG_MAX      (AUDIO_BLOCK_FRAMES + 20U)
ADC_HandleTypeDef hadc1;
#if MIC_SOURCE_ADC
static DMA_HandleTypeDef hdma_adc1;
static DMA_NodeTypeDef dma_node_adc1;
static DMA_QListTypeDef dma_queue_adc1;
static uint32_t adc_buf[2U * ADC_BUF_FRAMES];
static Audio_AdcIn adc_in[2];
static uint32_t adc_rd;          /* next frame to read */
static uint8_t adc_synced;
#endif
/* Diagnostics: adc_slips = one-sample corrections for clock drift (expect about one a
 * minute), adc_resyncs = big jumps (start-up only; more means blocks were missed),
 * adc_lag = frames between the DMA write position and the read position (about 60). */
volatile uint32_t adc_slips;
volatile uint32_t adc_resyncs;
volatile uint32_t adc_lag;
volatile HAL_StatusTypeDef adc_init_status = HAL_ERROR;
/* Data streamed to the PC over UART, changeable from the debugger. Either stream
 * turns off the UART test counter.
 * 1 = mic levels (Tests/mic_plot.py): every 50 ms "MIC,<peak1>,<peak2>[,<anc>]\r\n", each
 *     peak the largest |sample - dc| of that mic in the period, 0..8388608 (full scale);
 *     <anc> is added while the ANC demo runs: 0 = calibrating, 1 = off, 2 = on.
 * 2 = spectrum (Tests/fft_plot.py): "FFT,<mic 0|1>,<v0>,...,<v255>\r\n", bin k at
 *     k * 93.75 Hz, each value the bin level in -dBFS (0..140). Alternates mics.
 * 3 = compare the STM32 ADC with the ADAU1372 inputs (Tests/compare_plot.py). Four
 *     sources: 0 = ADC mic 1 (PA3), 1 = ADC mic 2 (PA2), 2 = codec AIN0, 3 = codec AIN1.
 *     "LVL,<s0>,<s1>,<s2>,<s3>\r\n" = peaks as in mode 1, and between them
 *     "FFT,<source 0..3>,<v0>,...,<v255>\r\n" as in mode 2, cycling through the sources.
 *     The codec is always captured over SAI, so this works whatever MIC_SOURCE_ADC is
 *     (with MIC_SOURCE_ADC = 0 the ADC is not running and sources 0 and 1 copy 2 and 3). */
volatile uint8_t stream_mode = 1;
#define MIC_STREAM_FRAMES 2400U   /* 50 ms at 48 kHz */
/* Written by the audio interrupt, sent by the main loop. [0..1] = the mics in use,
 * [2..3] = the codec inputs (mode 3 only). */
static uint32_t stream_peak[4];
static uint32_t stream_frames;
static uint32_t mic_report[4];
static volatile uint8_t mic_report_ready;
/* DC of the codec inputs, for their peaks in mode 3. */
static Audio_Meter codec_meter[2];
/* ANC phase at report time (0 = calibrating, 1 = off, 2 = on), or 0xFF when ANC is not running. */
static uint8_t mic_report_anc;

/* Spectrum stream: the audio interrupt collects SPEC_N samples of mic spec_ch while
 * spec_collecting is set; the main loop then runs the FFT, formats and sends it. */
static Audio_Spectrum spectrum;
static volatile uint8_t spec_collecting;
static volatile uint8_t spec_ch;
/* 1 = collect spectrum samples only while the UART is idle (and send nothing during the
 * 10.7 ms collection), so UART TX activity cannot leak into the measurement. Set to 0
 * in Live Watch to compare. */
volatile uint8_t spec_quiet_uart = 1;
static uint8_t spec_line[UART_TX_BUF_SIZE];
static size_t spec_len;
static Audio_Clip clip = { audio_clip, AUDIO_CLIP_LEN, 0, 0, 2 };

/* Record / play back both mics. Record: the mode button (PC1), except in modes 3 and 4
 * where it toggles the tone / ANC. Playback starts automatically when the 10 s recording
 * ends. Red (PC2) flashes while recording, green (PC3) is on during playback. Stored at 16 kHz (1/3 of 48 kHz)
 * so 10 s of both mics fits in RAM. */
#define REC_SECONDS     5U
#define REC_RATIO       3U
#define REC_LEN         (REC_SECONDS * 48000U / REC_RATIO)
/* LED and button pins: board.h (they differ between the Nucleo and the PCB). The colours
 * named in comments here are the PCB's; on the Nucleo red = LD3, green = LD1, blue = LD2. */
static uint32_t mode_btn_idle;       /* level of the mode button at start-up (not pressed) */
#define LED_FLASH_FRAMES 6000U   /* 125 ms at 48 kHz */
typedef enum { APP_IDLE, APP_RECORDING, APP_PLAYING } App_State;
volatile App_State app_state = APP_IDLE;
static int16_t rec_buf[2][REC_LEN];
static Audio_Recorder recorder[2] = {
  { rec_buf[0], REC_LEN, 0, 0, 0, REC_RATIO },
  { rec_buf[1], REC_LEN, 0, 0, 0, REC_RATIO },
};
static Audio_Clip rec_clip[2];
/* Normal recording (0): mic 1 -> speaker 1 (left, HPOUTL), mic 2 -> speaker 2
 * (right, HPOUTR), 10 s each. Test mode (1): one track, mic 1 for the first half and
 * mic 2 for the second, played on both speakers; red flashes during the mic 1
 * half, blue (PC7) during the mic 2 half. */
volatile uint8_t rec_split_test = 0;
/* Mono recording from one codec input, played on both speakers: 0..3 = AIN0..AIN3
 * (mic_meter[n] shows input n). Set to 0xFF for the normal two-mic recording above. */
#define REC_MONO_OFF 0xFFU
volatile uint8_t rec_mono_input = 3;
/* Playback is scaled so the loudest recorded sample reaches REC_PLAY_TARGET of full
 * scale (the mics are much quieter than the song). Live Watch: rec_peak = loudest
 * recorded sample (24-bit counts), rec_play_gain = gain used, rec_count = recordings
 * started (goes up on each mode button press). */
#define REC_PLAY_TARGET  0.5f
#define REC_PLAY_MAX_GAIN 64.0f
volatile uint32_t rec_peak;
volatile float rec_play_gain = 1.0f;
volatile uint32_t rec_count;
#define REC_SPLIT_FRAMES (REC_SECONDS * 48000U / 2U)
static Audio_Button rec_button;
#if BOARD_HAS_REC_PLAY_BTNS
static Audio_Button play_button;
#endif
/* Tone mode (audio_mode = 3): the mode button (PC1) turns the tone on and off
 * instead of starting a recording. Blue (PC7) is on while the tone plays. */
static Audio_Button tone_button;
volatile uint8_t tone_enabled = 0;   /* starts off; the mode button turns it on */
/* Record / playback state, used only by the audio interrupt. */
static uint32_t play_left;
static uint32_t led_count;
static uint32_t rec_frames;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void SystemPower_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_SAI1_Init(void);
static void MX_ICACHE_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ADAU1372 7-bit I2C address is 0x3C-0x3F, set by the ADDR0/ADDR1 pins. */
#define ADAU1372_ADDR_FIRST 0x3C
#define ADAU1372_ADDR_LAST  0x3F

/* Results of the I2C check, readable from the debugger. */
volatile uint8_t i2c_found_addrs[128];
volatile uint8_t i2c_found_count;
volatile uint8_t adau1372_addr;      /* 0 if not found */
volatile uint8_t adau1372_reg0;      /* register 0x0000 (CLK_CONTROL) */
volatile HAL_StatusTypeDef adau1372_read_status = HAL_ERROR;

/* I2C connection test for the ADAU1372. Runs on the default 4 MHz MSI
 * clock, so it does not need the external 12.288 MHz HSE.
 * Result is shown on the Nucleo LEDs and never returns:
 *   green LD1 (PC7) slow blink  -> ADAU1372 ACKed and register read worked
 *   blue  LD2 (PB7) slow blink  -> some device ACKed, but not at 0x3C-0x3F
 *   blue  LD2 (PB7) fast blink  -> nothing on the bus responded */
__attribute__((unused)) static void I2C_ConnectionTest(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  uint16_t led_pin;
  GPIO_TypeDef *led_port;
  uint32_t period;

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* Same settings as MX_I2C2_Init(), but with a timing value for
   * ~100 kHz from a 4 MHz kernel clock (PRESC=0, SCLL=0x13, SCLH=0x0F). */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x00420F13;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /* Enable the internal pull-ups on SDA/SCL in case the breakout has none.
   * They are weak (~40k) but fine at 100 kHz with short wires. */
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /* Scan the whole bus. */
  i2c_found_count = 0;
  adau1372_addr = 0;
  for (uint8_t addr = 0x08; addr < 0x78; addr++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c2, addr << 1, 2, 10) == HAL_OK)
    {
      i2c_found_addrs[i2c_found_count++] = addr;
      if (addr >= ADAU1372_ADDR_FIRST && addr <= ADAU1372_ADDR_LAST && adau1372_addr == 0)
      {
        adau1372_addr = addr;
      }
    }
  }

  /* ADAU1372 registers use a 16-bit subaddress. */
  if (adau1372_addr != 0)
  {
    uint8_t val = 0;
    adau1372_read_status = HAL_I2C_Mem_Read(&hi2c2, adau1372_addr << 1, 0x0000,
                                            I2C_MEMADD_SIZE_16BIT, &val, 1, 100);
    adau1372_reg0 = val;
  }

  if (adau1372_addr != 0 && adau1372_read_status == HAL_OK)
  {
    led_port = GPIOC; led_pin = GPIO_PIN_7; period = 500;
  }
  else if (i2c_found_count > 0)
  {
    led_port = GPIOB; led_pin = GPIO_PIN_7; period = 500;
  }
  else
  {
    led_port = GPIOB; led_pin = GPIO_PIN_7; period = 100;
  }

  while (1)
  {
    HAL_GPIO_TogglePin(led_port, led_pin);
    HAL_Delay(period);
  }
}

#if defined(BOARD_PCB)
/* PCB clock: the 12.288 MHz oscillator on PH0 also feeds the codec's MCLKIN, so run the
 * SAI from it and the two stay in step. PLL2 = 12.288 x 40 / 5 = 98.304 MHz, the same as
 * PeriphCommonClock_Config() makes from HSI. Call while PLL2 is still on HSI. */
static HAL_StatusTypeDef Board_AudioClock(void)
{
  static const uint32_t modes[] = { RCC_HSE_BYPASS_DIGITAL, RCC_HSE_BYPASS, RCC_HSE_ON };
  RCC_OscInitTypeDef osc = {0};
  RCC_PeriphCLKInitTypeDef clk = {0};
  HAL_StatusTypeDef st = HAL_ERROR;

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.PLL.PLLState = RCC_PLL_NONE;
  /* Logic-level clock, low-swing clock, crystal: whichever starts, as in codec_test.c. */
  for (uint32_t i = 0; i < 3U && st != HAL_OK; i++)
  {
    osc.HSEState = RCC_HSE_OFF;
    (void)HAL_RCC_OscConfig(&osc);
    osc.HSEState = modes[i];
    st = HAL_RCC_OscConfig(&osc);
  }
  if (st != HAL_OK)
  {
    return st;
  }
  clk.PeriphClockSelection = RCC_PERIPHCLK_SAI1;
  clk.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLL2;
  clk.PLL2.PLL2Source = RCC_PLLSOURCE_HSE;
  clk.PLL2.PLL2M = 1;
  clk.PLL2.PLL2N = 40;
  clk.PLL2.PLL2P = 5;
  clk.PLL2.PLL2Q = 2;
  clk.PLL2.PLL2R = 2;
  clk.PLL2.PLL2RGE = RCC_PLLVCIRANGE_1;
  clk.PLL2.PLL2FRACN = 0;
  clk.PLL2.PLL2ClockOut = RCC_PLL2_DIVP;
  return HAL_RCCEx_PeriphCLKConfig(&clk);
}

/* PCB control port: I2C1 on PB8 (SCL) / PB9 (SDA), same timing as MX_I2C2_Init(). */
static HAL_StatusTypeDef Board_I2C1_Init(void)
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
  gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  gpio.Mode = GPIO_MODE_AF_OD;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &gpio);

  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x5060689D;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  return HAL_I2C_Init(&hi2c1);
}
#endif /* BOARD_PCB */

/* Stop both SAI1 blocks at the end of the current frame and empty their FIFOs. */
static void Audio_StopSai(void)
{
  __HAL_SAI_DISABLE(&hsai_BlockB1);
  __HAL_SAI_DISABLE(&hsai_BlockA1);
  uint32_t start = HAL_GetTick();
  while (((SAI1_Block_A->CR1 | SAI1_Block_B->CR1) & SAI_xCR1_SAIEN) && (HAL_GetTick() - start < 2U))
  {
  }
  SAI1_Block_A->CR2 |= SAI_xCR2_FFLUSH;
  SAI1_Block_B->CR2 |= SAI_xCR2_FFLUSH;
  __HAL_SAI_CLEAR_FLAG(&hsai_BlockA1, SAI_FLAG_OVRUDR);
  __HAL_SAI_CLEAR_FLAG(&hsai_BlockB1, SAI_FLAG_OVRUDR);
}

/* Circular GPDMA channel with one linked-list node covering the whole buffer.
 * The SAI HAL fills in the node's addresses and size when the transfer starts. */
static HAL_StatusTypeDef Audio_DmaSetup(DMA_HandleTypeDef *hdma, DMA_Channel_TypeDef *channel,
                                        DMA_NodeTypeDef *node, DMA_QListTypeDef *queue,
                                        uint32_t request, uint32_t direction)
{
  DMA_NodeConfTypeDef conf = {0};
  uint8_t to_periph = (direction == DMA_MEMORY_TO_PERIPH);

  conf.NodeType = DMA_GPDMA_LINEAR_NODE;
  conf.Init.Request = request;
  conf.Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
  conf.Init.Direction = direction;
  conf.Init.SrcInc = to_periph ? DMA_SINC_INCREMENTED : DMA_SINC_FIXED;
  conf.Init.DestInc = to_periph ? DMA_DINC_FIXED : DMA_DINC_INCREMENTED;
  conf.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_WORD;
  conf.Init.DestDataWidth = DMA_DEST_DATAWIDTH_WORD;
  conf.Init.SrcBurstLength = 1;
  conf.Init.DestBurstLength = 1;
  conf.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT1;
  conf.Init.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
  conf.Init.Mode = DMA_NORMAL;
  conf.TriggerConfig.TriggerPolarity = DMA_TRIG_POLARITY_MASKED;
  conf.DataHandlingConfig.DataExchange = DMA_EXCHANGE_NONE;
  conf.DataHandlingConfig.DataAlignment = DMA_DATA_RIGHTALIGN_ZEROPADDED;
  if (HAL_DMAEx_List_BuildNode(&conf, node) != HAL_OK
      || HAL_DMAEx_List_InsertNode(queue, NULL, node) != HAL_OK
      || HAL_DMAEx_List_SetCircularMode(queue) != HAL_OK)
  {
    return HAL_ERROR;
  }

  hdma->Instance = channel;
  hdma->InitLinkedList.Priority = DMA_HIGH_PRIORITY;
  hdma->InitLinkedList.LinkStepMode = DMA_LSM_FULL_EXECUTION;
  hdma->InitLinkedList.LinkAllocatedPort = DMA_LINK_ALLOCATED_PORT0;
  hdma->InitLinkedList.TransferEventMode = DMA_TCEM_LAST_LL_ITEM_TRANSFER;
  hdma->InitLinkedList.LinkedListMode = DMA_LINKEDLIST_CIRCULAR;
  if (HAL_DMAEx_List_Init(hdma) != HAL_OK
      || HAL_DMAEx_List_LinkQ(hdma, queue) != HAL_OK
      || HAL_DMA_ConfigChannelAttributes(hdma, DMA_CHANNEL_NPRIV) != HAL_OK)
  {
    return HAL_ERROR;
  }
  return HAL_OK;
}

/* Retune PLL2 (the SAI clock) so the SAI frame rate is 160 MHz / ADC_TIM_PERIOD as
 * closely as possible: VCO = 16 MHz x (18 + 3554/8192) = 294.94 MHz, / 3 = 98.31 MHz,
 * / 2048 = 48004.79 Hz (MCLK 12.289 MHz, 0.01% above 12.288, which the codec ignores).
 * Also clocks the ADC from SYSCLK. Overrides CubeMX's PeriphCommonClock_Config(). */
#if MIC_SOURCE_ADC
static void Audio_ClockForAdc(void)
{
  RCC_PeriphCLKInitTypeDef clk = {0};
  clk.PeriphClockSelection = RCC_PERIPHCLK_SAI1 | RCC_PERIPHCLK_ADCDAC;
  clk.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLL2;
  clk.AdcDacClockSelection = RCC_ADCDACCLKSOURCE_SYSCLK;   /* 160 MHz, / 4 in the ADC */
  clk.PLL2.PLL2Source = RCC_PLLSOURCE_HSI;
  clk.PLL2.PLL2M = 1;
  clk.PLL2.PLL2N = 18;
  clk.PLL2.PLL2P = 3;
  clk.PLL2.PLL2Q = 2;
  clk.PLL2.PLL2R = 2;
  clk.PLL2.PLL2RGE = RCC_PLLVCIRANGE_1;
  clk.PLL2.PLL2FRACN = 3554;
  clk.PLL2.PLL2ClockOut = RCC_PLL2_DIVP;
  if (HAL_RCCEx_PeriphCLKConfig(&clk) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ADC1: both mics converted on every TIM6 update (48 kHz), stored by GPDMA1 channel 3
 * into adc_buf as {mic 1, mic 2} pairs, forever. */
static HAL_StatusTypeDef Adc_Start(void)
{
  GPIO_InitTypeDef gpio = {0};
  ADC_ChannelConfTypeDef ch = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWREx_EnableVddA();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_ADC12_CLK_ENABLE();
  __HAL_RCC_GPDMA1_CLK_ENABLE();
  __HAL_RCC_TIM6_CLK_ENABLE();

  gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &gpio);

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;          /* 40 MHz (max 55) */
  hadc1.Init.Resolution = ADC_RESOLUTION_14B;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
#if ADC_OVERSAMPLE
  /* Each sample is the average of 8 back-to-back conversions: about 9 dB less random
   * noise, and a crude anti-aliasing filter (the codec has a proper one; the ADC has
   * none, so anything above 24 kHz on the pin folds into the audio band). */
  hadc1.Init.OversamplingMode = ENABLE;
  hadc1.Init.Oversampling.Ratio = 7U;                        /* OVSR + 1 = 8 */
  hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_3; /* sum / 8: still 14-bit */
  hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
#else
  hadc1.Init.OversamplingMode = DISABLE;
#endif
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
  hadc1.Init.VrefProtection = ADC_VREF_PPROT_NONE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 20 + ~17 cycles at 40 MHz = 0.93 us per conversion; x 8 oversampling x 2 mics =
   * 14.8 us per frame (a frame is 20.8 us). */
  ch.SamplingTime = ADC_SAMPLETIME_20CYCLES;
  ch.SingleDiff = ADC_SINGLE_ENDED;
  ch.OffsetNumber = ADC_OFFSET_NONE;
  ch.Offset = 0;
  ch.Channel = ADC_CHANNEL_8;          /* PA3 = A0: mic 1 (reference) */
  ch.Rank = ADC_REGULAR_RANK_1;
  if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK)
  {
    return HAL_ERROR;
  }
  ch.Channel = ADC_CHANNEL_7;          /* PA2 = A1: mic 2 (error) */
  ch.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK
      || HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (Audio_DmaSetup(&hdma_adc1, GPDMA1_Channel3, &dma_node_adc1, &dma_queue_adc1,
                     GPDMA1_REQUEST_ADC1, DMA_PERIPH_TO_MEMORY) != HAL_OK)
  {
    return HAL_ERROR;
  }
  __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
  if (HAL_ADC_Start_DMA(&hadc1, adc_buf, 2U * ADC_BUF_FRAMES) != HAL_OK)
  {
    return HAL_ERROR;
  }
  /* The DMA's half / full interrupts are not used (the buffer is read by position). */
  __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT | DMA_IT_TC);

  /* TIM6 update -> TRGO -> ADC conversion of both channels. */
  TIM6->CR1 = 0;
  TIM6->PSC = 0;
  TIM6->ARR = ADC_TIM_PERIOD - 1U;
  TIM6->CR2 = TIM_CR2_MMS_1;           /* MMS = 010: update event as TRGO */
  TIM6->EGR = TIM_EGR_UG;
  TIM6->CR1 = TIM_CR1_CEN;
  return HAL_OK;
}
#endif

/* Start full-duplex audio on SAI1 DMA: Block A receives slots 0 and 1 (the mics),
 * Block B sends slots 0 and 1 (the speakers). The synchronous slave (B) starts before
 * the master (A), so the first word of each buffer is TDM slot 0. */
static HAL_StatusTypeDef Audio_Start(void)
{
  __HAL_RCC_GPDMA1_CLK_ENABLE();
  if (Audio_DmaSetup(&hdma_sai1_a, GPDMA1_Channel1, &dma_node_sai1_a, &dma_queue_sai1_a,
                     GPDMA1_REQUEST_SAI1_A, DMA_PERIPH_TO_MEMORY) != HAL_OK
      || Audio_DmaSetup(&hdma_sai1_b, GPDMA1_Channel2, &dma_node_sai1_b, &dma_queue_sai1_b,
                        GPDMA1_REQUEST_SAI1_B, DMA_MEMORY_TO_PERIPH) != HAL_OK)
  {
    return HAL_ERROR;
  }
  __HAL_LINKDMA(&hsai_BlockA1, hdmarx, hdma_sai1_a);
  __HAL_LINKDMA(&hsai_BlockB1, hdmatx, hdma_sai1_b);

  /* Above the UART (14) so audio is never held up by it. */
  HAL_NVIC_SetPriority(GPDMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);
  /* No interrupt for the speaker DMA (channel 2): see GPDMA1_Channel1_IRQHandler. */

  Audio_StopSai();
  /* Receive all four TDM slots (CubeMX sets up only 0 and 1). The block is disabled here. */
  hsai_BlockA1.SlotInit.SlotActive = (1U << AUDIO_RX_SLOTS) - 1U;
  SAI1_Block_A->SLOTR = (SAI1_Block_A->SLOTR & ~SAI_xSLOTR_SLOTEN)
                        | (((1U << AUDIO_RX_SLOTS) - 1U) << SAI_xSLOTR_SLOTEN_Pos);
  if (HAL_SAI_Transmit_DMA(&hsai_BlockB1, (uint8_t *)audio_tx_buf, AUDIO_BUF_WORDS) != HAL_OK
      || HAL_SAI_Receive_DMA(&hsai_BlockA1, (uint8_t *)audio_rx_buf, AUDIO_RX_WORDS) != HAL_OK)
  {
    return HAL_ERROR;
  }
  return HAL_OK;
}

/* Process one block: rx holds AUDIO_BLOCK_FRAMES frames of mic samples (slot 0,
 * slot 1), tx receives the matching speaker samples. Runs in the DMA interrupt. While
 * this block of rx was being received, the DMA was playing the other half of tx, so
 * this tx half is played one block from now. */
/* Start playing the last recording (called from the audio interrupt). */
static void Audio_StartPlayback(void)
{
  for (uint32_t ch = 0; ch < 2; ch++)
  {
    /* In the split test both outputs play the single track in rec_buf[0]. */
    uint32_t src = (rec_split_test || rec_mono_input != REC_MONO_OFF) ? 0U : ch;
    rec_clip[ch] = (Audio_Clip){ rec_buf[src], recorder[src].len, 0, 0, REC_RATIO };
  }
  play_left = recorder[0].len * REC_RATIO;
  float gain = (rec_peak > 0U) ? (REC_PLAY_TARGET * 8388608.0f) / (float)rec_peak : 1.0f;
  rec_play_gain = (gain > REC_PLAY_MAX_GAIN) ? REC_PLAY_MAX_GAIN : (gain < 1.0f ? 1.0f : gain);
  app_state = APP_PLAYING;
  LED_WRITE(GREEN, 1);
}

#if MIC_SOURCE_ADC
/* Frame index the ADC DMA will write next (the frames before it are complete). */
static uint32_t Adc_WriteFrame(void)
{
  uint32_t left = GPDMA1_Channel3->CBR1 & DMA_CBR1_BNDT;
  uint32_t words = (uint32_t)(sizeof(adc_buf) - left) / 4U;
  return (words / 2U) % ADC_BUF_FRAMES;
}

/* Point frames[] at the next AUDIO_BLOCK_FRAMES ADC frames ({mic 1, mic 2} each). The
 * read position follows the DMA write position at about ADC_LAG_TARGET frames: a small
 * drift is corrected by repeating or skipping one frame, a big one by jumping back. */
static void Adc_ReadBlock(const uint32_t *frames[AUDIO_BLOCK_FRAMES])
{
  uint32_t wr = Adc_WriteFrame();
  uint32_t lag = (wr + ADC_BUF_FRAMES - adc_rd) % ADC_BUF_FRAMES;
  if (!adc_synced || lag < AUDIO_BLOCK_FRAMES || lag > ADC_LAG_MAX + 16U)
  {
    adc_rd = (wr + ADC_BUF_FRAMES - ADC_LAG_TARGET) % ADC_BUF_FRAMES;
    if (adc_synced)
    {
      adc_resyncs++;
    }
    adc_synced = 1;
  }
  else if (lag < ADC_LAG_MIN)
  {
    adc_rd = (adc_rd + ADC_BUF_FRAMES - 1U) % ADC_BUF_FRAMES;   /* repeat a frame */
    adc_slips++;
  }
  else if (lag > ADC_LAG_MAX)
  {
    adc_rd = (adc_rd + 1U) % ADC_BUF_FRAMES;                    /* skip a frame */
    adc_slips++;
  }
  adc_lag = (wr + ADC_BUF_FRAMES - adc_rd) % ADC_BUF_FRAMES;
  for (uint32_t f = 0; f < AUDIO_BLOCK_FRAMES; f++)
  {
    frames[f] = &adc_buf[2U * ((adc_rd + f) % ADC_BUF_FRAMES)];
  }
  adc_rd = (adc_rd + AUDIO_BLOCK_FRAMES) % ADC_BUF_FRAMES;
}
#endif

/* Optimized even in Debug builds: with ANC on, this interrupt uses most of each block,
 * and unoptimized it leaves too little time for the main loop (FFT / UART stream). */
__attribute__((optimize("O2")))
static void Audio_ProcessBlock(const uint32_t *rx, uint32_t *tx)
{
  uint32_t t_start = DWT->CYCCNT;

#if MIC_SOURCE_ADC
  const uint32_t *adc_frames[AUDIO_BLOCK_FRAMES];
  Adc_ReadBlock(adc_frames);
#endif

  /* Settings read once per block (the main loop may change them at any time). */
  const uint8_t mode_blk = audio_mode;
  const uint8_t smode = stream_mode;
  /* Codec inputs of mic[0] (reference) / mic[1] (error): mode 4 follows its ear. */
  const uint8_t *in_slot = (mode_blk == 4U) ? mode4_slot : mic_slot;
  /* Peaks for the MIC / MIC4 / LVL streams, only tracked while a stream can send them. */
  const uint8_t track_mic4 = (smode == 1U) && (mode_blk == 5U || mode_blk == 7U || mode_blk == 8U);
  const uint8_t track_peaks = (smode == 1U || smode == 3U);
  /* Mode 5: this block is inside a tone, past its start (blocks never straddle a tone
   * change: SPK_ID_FRAMES is a whole number of blocks). */
  const uint8_t spk_settled = (mode_blk == 5U) && (anc_last_mode == 5U)
                              && (spk_frames % SPK_ID_FRAMES) >= SPK_SETTLE_FRAMES;
  uint32_t prof_in = 0, prof_mode = 0, prof_out = 0, prof_anc = 0;

  /* ---- Inputs, once per block: the per-frame work below only reads ain_blk. ---- */
  int32_t ain_blk[AUDIO_BLOCK_FRAMES][AUDIO_RX_SLOTS];   /* AIN0..AIN3 per frame */
  uint32_t ain_dev[AUDIO_RX_SLOTS];                       /* block's max |sample - dc| */
  int32_t ain_dc[AUDIO_RX_SLOTS];                         /* meter DC used for it */
  for (uint32_t ch = 0; ch < AUDIO_RX_SLOTS; ch++)
  {
    const int32_t dc = mic_meter[ch].dc;
    int32_t sum = 0;   /* 8 x 2^23 fits */
    uint32_t max_dev = 0;
    for (uint32_t f = 0; f < AUDIO_BLOCK_FRAMES; f++)
    {
      int32_t v = Audio_FromSai24Inline(rx[AUDIO_RX_SLOTS * f + ch]);
      ain_blk[f][ch] = v;
      sum += v;
      int32_t d = v - dc;
      uint32_t mag = (d < 0) ? (uint32_t)(-(int64_t)d) : (uint32_t)d;
      if (mag > max_dev)
      {
        max_dev = mag;
      }
    }
    ain_dc[ch] = dc;
    ain_dev[ch] = max_dev;
    Audio_MeterAddBlock((Audio_Meter *)&mic_meter[ch], sum, max_dev, AUDIO_BLOCK_FRAMES);
    if (track_mic4 && max_dev > mic4_peak[ch])
    {
      mic4_peak[ch] = max_dev;
    }
    /* Debugger read-outs (dbg): 1 s peak hold, clipping (|dc| + max_dev bounds the
     * largest |sample|), and mode 5's per-tone peaks. */
    if (max_dev > dbg_mic_acc[ch])
    {
      dbg_mic_acc[ch] = max_dev;
    }
    if (max_dev + (uint32_t)((dc < 0) ? -dc : dc) >= DBG_CLIP_LEVEL)
    {
      dbg.mic_clip[ch]++;
    }
    if (spk_settled && max_dev > dbg_spk_acc[ch])
    {
      dbg_spk_acc[ch] = max_dev;
    }
  }
  if (++dbg_mic_blocks >= DBG_MIC_BLOCKS)
  {
    dbg_mic_blocks = 0;
    for (uint32_t ch = 0; ch < AUDIO_RX_SLOTS; ch++)
    {
      dbg_mic_raw[ch] = dbg_mic_acc[ch];
      dbg_mic_acc[ch] = 0;
    }
  }
  for (uint32_t ch = 0; ch < 2; ch++)
  {
    const uint32_t slot = in_slot[ch];
    if (smode == 3U)
    {
      /* The codec's own inputs, for comparison with the ADC mics (LVL stream). */
      const int32_t cdc = codec_meter[ch].dc;
      int32_t csum = 0;
      uint32_t cmax = 0;
      for (uint32_t f = 0; f < AUDIO_BLOCK_FRAMES; f++)
      {
        int32_t v = ain_blk[f][slot];
        csum += v;
        int32_t d = v - cdc;
        uint32_t mag = (d < 0) ? (uint32_t)(-(int64_t)d) : (uint32_t)d;
        if (mag > cmax)
        {
          cmax = mag;
        }
      }
      Audio_MeterAddBlock(&codec_meter[ch], csum, cmax, AUDIO_BLOCK_FRAMES);
      if (cmax > stream_peak[2U + ch])
      {
        stream_peak[2U + ch] = cmax;
      }
    }
#if !MIC_SOURCE_ADC
    /* mic[ch] is codec input in_slot[ch], so its peak is that input's block peak. */
    if (track_peaks && ain_dev[slot] > stream_peak[ch])
    {
      stream_peak[ch] = ain_dev[slot];
    }
#endif
  }

  /* Buttons, once per block, straight from the input registers. The mode button toggles
   * the tone (mode 3) or ANC (mode 4, after calibration); in the other modes it starts a
   * recording. */
  {
    uint8_t mode_raw = (MODE_BTN_PORT->IDR & MODE_BTN_PIN) != mode_btn_idle;
    uint8_t tone_mode = (mode_blk == 3) && (app_state == APP_IDLE);
    uint8_t anc_mode = (mode_blk == 4 || mode_blk == 8) && (app_state == APP_IDLE);
    if (Audio_ButtonPressedN(&tone_button, (tone_mode || anc_mode) && mode_raw, AUDIO_BLOCK_FRAMES))
    {
      if (tone_mode)
      {
        tone_enabled = !tone_enabled;
      }
      else if (mode_blk == 8)
      {
        if (dual_ready && dual_stage == DUAL_RUN)
        {
          dual_enabled = !dual_enabled;
          dual_apply_enabled();
          btn_event = BTN_EV_TOGGLED;
        }
        else
        {
          btn_event = BTN_EV_IGNORED;
        }
      }
      else if (anc_ready && anc.phase != ANC_CALIBRATE)
      {
        anc.enabled = !anc.enabled;
        btn_event = BTN_EV_TOGGLED;
      }
      else
      {
        btn_event = BTN_EV_IGNORED;
      }
    }
    if (tone_mode)
    {
      LED_WRITE(BLUE, tone_enabled);
    }
    uint8_t rec_raw = !tone_mode && !anc_mode && mode_raw;
#if BOARD_HAS_REC_PLAY_BTNS
    /* Nucleo: the record button (to GND) records in any mode, as on interim-demo. */
    rec_raw = rec_raw || ((REC_BTN_PORT->IDR & REC_BTN_PIN) == 0U);
#endif
    if (Audio_ButtonPressedN(&rec_button, rec_raw, AUDIO_BLOCK_FRAMES))
    {
      Audio_RecStart(&recorder[0]);
      Audio_RecStart(&recorder[1]);
      app_state = APP_RECORDING;
      rec_peak = 0;
      rec_play_gain = 1.0f;
      rec_count++;
      led_count = 0;
      rec_frames = 0;
      LED_WRITE(GREEN, 0);
    }
#if BOARD_HAS_REC_PLAY_BTNS
    /* Nucleo: the play button replays the last recording. */
    if (Audio_ButtonPressedN(&play_button, (PLAY_BTN_PORT->IDR & PLAY_BTN_PIN) == 0U, AUDIO_BLOCK_FRAMES)
        && app_state != APP_RECORDING && recorder[0].len > 0U)
    {
      Audio_StartPlayback();
    }
#endif
  }
  /* Error-mic / reference DC for the ANC measurement, read once. */
  const int32_t mic_dc[2] = { ain_dc[in_slot[0]], ain_dc[in_slot[1]] };
  prof_in = DWT->CYCCNT - t_start;

  for (uint32_t f = 0; f < AUDIO_BLOCK_FRAMES; f++)
  {
    uint32_t anc_dt_frame = 0;
    const int32_t *ain = ain_blk[f];
    int32_t mic[2];
    int32_t codec_in[2];
    for (uint32_t ch = 0; ch < 2; ch++)
    {
      codec_in[ch] = ain[in_slot[ch]];
#if MIC_SOURCE_ADC
      mic[ch] = Audio_FromAdc14(&adc_in[ch], adc_frames[f][ch]);
      if (track_peaks)
      {
        int32_t dev = mic[ch] - mic_dc[ch];
        uint32_t mag = (dev < 0) ? (uint32_t)(-(int64_t)dev) : (uint32_t)dev;
        if (mag > stream_peak[ch])
        {
          stream_peak[ch] = mag;
        }
      }
#else
      mic[ch] = codec_in[ch];
#endif
    }
    int32_t out[2] = { 0, 0 };
    uint32_t tf1 = DWT->CYCCNT;   /* frame start */
    if (app_state == APP_RECORDING)
    {
      uint8_t second_half = (rec_split_test && rec_frames >= REC_SPLIT_FRAMES) ? 1U : 0U;
      if (rec_frames == REC_SPLIT_FRAMES && rec_split_test)
      {
        LED_WRITE(RED, 0);
        led_count = 0;
      }
      rec_frames++;
      if (++led_count == LED_FLASH_FRAMES)
      {
        led_count = 0;
        if (second_half)
        {
          LED_TOGGLE(BLUE);
        }
        else
        {
          LED_TOGGLE(RED);
        }
      }
      uint8_t full;
      if (rec_mono_input < AUDIO_RX_SLOTS)
      {
        int32_t s_in = ain[rec_mono_input];
        uint32_t mag = (s_in < 0) ? (uint32_t)(-(int64_t)s_in) : (uint32_t)s_in;
        if (mag > rec_peak)
        {
          rec_peak = mag;
        }
        full = Audio_RecAdd(&recorder[0], s_in);
      }
      else if (rec_split_test)
      {
        full = Audio_RecAdd(&recorder[0], second_half ? mic[1] : mic[0]);
      }
      else
      {
        full = Audio_RecAdd(&recorder[0], mic[0]);
        full |= Audio_RecAdd(&recorder[1], mic[1]);
      }
      if (full)
      {
        /* Recording done: play it back straight away. */
        LED_WRITE(RED, 0);
        LED_WRITE(BLUE, 0);
        Audio_StartPlayback();
      }
    }
    else if (app_state == APP_PLAYING)
    {
      out[0] = (int32_t)((float)Audio_ClipNext(&rec_clip[0]) * rec_play_gain);
      out[1] = (int32_t)((float)Audio_ClipNext(&rec_clip[1]) * rec_play_gain);
      if (--play_left == 0U)
      {
        app_state = APP_IDLE;
        LED_WRITE(GREEN, 0);
      }
    }
    else if (mode_blk == 0)
    {
      out[0] = Audio_ClipNext(&clip);
      out[1] = out[0];
    }
    else if (mode_blk == 1)
    {
      out[0] = mic[0];
      out[1] = mic[1];
    }
    else if (mode_blk == 3)
    {
      out[0] = tone_enabled ? Audio_ToneNext(&tone) : 0;
      out[1] = out[0];
    }
    else if (mode_blk == 4)
    {
      if (anc_last_mode != 4)
      {
        /* Entering the demo: start again from calibration. The main loop does the set-up
         * (Anc_Init clears 13 KB, ~100k cycles with newlib-nano's byte-wise memset: four
         * blocks' worth); until then the speakers stay silent. */
        anc_ready = 0;
        anc_setup_req = 1;
      }
      if (!anc_ready)
      {
        LED_WRITE(BLUE, 0);   /* out[] stays 0 */
      }
      else
      {
        Anc_Phase phase_before = anc.phase;
        uint32_t t_anc = DWT->CYCCNT;
        float anti = Anc_Process(&anc, (float)mic[0] * (1.0f / 8388608.0f),
                                 (float)mic[1] * (1.0f / 8388608.0f));
        uint32_t dt = DWT->CYCCNT - t_anc;
        anc_dt_frame = dt;
        anc_cycles_last = dt;
        if (phase_before == ANC_CALIBRATE)
        {
          uint32_t em = (mic[1] < 0) ? (uint32_t)(-(int64_t)mic[1]) : (uint32_t)mic[1];
          if (em > anc_cal_err_peak)
          {
            anc_cal_err_peak = em;
          }
        }
        volatile uint32_t *phase_max = (phase_before == ANC_CALIBRATE) ? &anc_cycles_max_cal
                                       : (phase_before == ANC_OFF) ? &anc_cycles_max_off : &anc_cycles_max_on;
        if (dt > *phase_max)
        {
          *phase_max = dt;
        }
        anc_win_sum += dt;
        anc_win_count++;
        if (dt > anc_win_max)
        {
          anc_win_max = dt;
        }
        /* Live Watch measurement (see anc_reduction_db). */
        if (anc.phase == ANC_CALIBRATE || anc_meas_enabled != anc.enabled)
        {
          /* Calibrating, or mode button pressed: start a fresh window. */
          anc_meas_acc[0] = anc_meas_acc[1] = 0.0f;
          anc_meas_out_acc = 0.0f;
          anc_meas_clip0 = anc.clip_count;
          anc_meas_n = 0;
          anc_meas_enabled = anc.enabled;
        }
        else
        {
          for (uint32_t ch = 0; ch < 2; ch++)
          {
            float v = (float)(mic[ch] - mic_dc[ch]) * (1.0f / 8388608.0f);
            anc_meas_acc[ch] += v * v;
          }
          anc_meas_out_acc += anti * anti;
          if (++anc_meas_n == ANC_MEAS_FRAMES)
          {
            float out_ms = 2.0f * anc_meas_out_acc / (float)ANC_MEAS_FRAMES;
            anc_out_db = (out_ms > 1e-14f) ? 10.0f * log10f(out_ms) : -140.0f;
            anc_clip_pct = 100.0f * (float)(anc.clip_count - anc_meas_clip0) / (float)ANC_MEAS_FRAMES;
            float xf_ms = 2.0f * anc.xf_energy / (float)anc.w_n;
            anc_xf_db = (xf_ms > 1e-14f) ? 10.0f * log10f(xf_ms) : -140.0f;
            anc_xf_floor_db = 10.0f * log10f(2.0f * anc.xf_floor);
            anc_meas_out_acc = 0.0f;
            anc_meas_clip0 = anc.clip_count;
            /* Mean square -> dBFS of a sine with the same power (peak = sqrt(2) * rms). */
            float db[2];
            for (uint32_t ch = 0; ch < 2; ch++)
            {
              float ms = 2.0f * anc_meas_acc[ch] / (float)ANC_MEAS_FRAMES;
              db[ch] = (ms > 1e-14f) ? 10.0f * log10f(ms) : -140.0f;
              anc_meas_acc[ch] = 0.0f;
            }
            anc_meas_n = 0;
            anc_mic1_db = db[0];
            anc_mic2_db = db[1];
            if (anc.enabled && anc.cal_ok)
            {
              anc_mic2_on_db = db[1];
              anc_rel_on_db = db[1] - db[0];
              anc_meas_have_on = 1;
            }
            else
            {
              anc_mic2_off_db = db[1];
              anc_rel_off_db = db[1] - db[0];
              anc_meas_have_off = 1;
            }
            if (anc_meas_have_on && anc_meas_have_off)
            {
              anc_reduction_db = anc_mic2_off_db - anc_mic2_on_db;
              anc_reduction_vs_ref_db = anc_rel_off_db - anc_rel_on_db;
            }
          }
        }

        /* Speaker 1 = anti-noise, speaker 2 = noise source. The noise source must be
         * silent while the speaker 1 -> mic 2 path is learned. */
        int32_t anti_s = (int32_t)(anti * 8388607.0f);
        int32_t noise_s = (ANC_PLAY_NOISE && anc_speaker != 2U && anc.phase != ANC_CALIBRATE)
                          ? Audio_ToneNext(&anc_noise) : 0;
        out[0] = (anc_speaker == 1U) ? noise_s : anti_s;
        out[1] = (anc_speaker == 0U) ? noise_s : anti_s;
        /* Blue LED: ANC actually running (not when calibration was judged untrustworthy,
         * or while paused with the mode button). */
        LED_WRITE(BLUE, anc.phase == ANC_ON && anc.cal_ok && anc.enabled);
      }   /* anc_ready */
    }
    else if (mode_blk == 5)
    {
      if (anc_last_mode != 5)
      {
        Audio_ToneSet(&spk_tone[0], 440.0f, 48000.0f, 0.25f);
        Audio_ToneSet(&spk_tone[1], 880.0f, 48000.0f, 0.25f);
        spk_frames = 0;
        memset(dbg_spk_acc, 0, sizeof(dbg_spk_acc));
      }
      uint32_t which = (spk_frames < SPK_ID_FRAMES) ? 0U : 1U;
      if (spk_frames == 0U || spk_frames == SPK_ID_FRAMES)
      {
        LED_WRITE(GREEN, which == 0U);
        LED_WRITE(BLUE, which == 1U);
        spk_report = (uint8_t)(which + 1U);
      }
      out[which] = Audio_ToneNext(&spk_tone[which]);
      if (++spk_frames == SPK_ID_FRAMES || spk_frames == 2U * SPK_ID_FRAMES)
      {
        /* This tone is over: what each input heard of it (dbg.spk_L_pct / spk_R_pct). */
        for (uint32_t ch = 0; ch < AUDIO_RX_SLOTS; ch++)
        {
          dbg_spk_raw[which][ch] = dbg_spk_acc[ch];
          dbg_spk_acc[ch] = 0;
        }
      }
      if (spk_frames == 2U * SPK_ID_FRAMES)
      {
        spk_frames = 0;
      }
    }
    else if (mode_blk == 6)
    {
      if (anc_last_mode != 6)
      {
        Audio_ToneSet(&xtalk_tone, XTALK_HZ, 48000.0f, XTALK_LEVEL);
        Audio_ToneLevelInit(&xtalk_level[0], XTALK_HZ, 48000.0f);
        Audio_ToneLevelInit(&xtalk_level[1], XTALK_HZ, 48000.0f);
        xtalk_frames = 0;
        xtalk_on = 1;
      }
      out[0] = xtalk_on ? Audio_ToneNext(&xtalk_tone) : 0;
      if (xtalk_frames >= XTALK_SETTLE)
      {
        Audio_ToneLevelAdd(&xtalk_level[0], mic[0]);
        Audio_ToneLevelAdd(&xtalk_level[1], mic[1]);
      }
      if (++xtalk_frames == XTALK_FRAMES)
      {
        volatile float *dst = xtalk_on ? xtalk_on_db : xtalk_off_db;
        for (uint32_t ch = 0; ch < 2; ch++)
        {
          dst[ch] = Audio_ToneLevelTake(&xtalk_level[ch]);
          xtalk_gain_db[ch] = xtalk_on_db[ch] - xtalk_off_db[ch];
        }
        xtalk_report_on = xtalk_on;
        xtalk_report = 1;
        xtalk_on ^= 1U;
        xtalk_frames = 0;
      }
    }
    else if (mode_blk == 8)
    {
      if (anc_last_mode != 8)
      {
        /* Entering dual ANC: both loops from calibration, set up by the main loop
         * (Anc_Init x 2); silent until then. */
        dual_ready = 0;
        dual_setup_req = 3U;
      }
      if (!dual_ready)
      {
        LED_WRITE(BLUE, 0);   /* out[] stays 0 */
      }
      else
      {
        float anti[2] = { 0.0f, 0.0f };
        uint32_t t_anc = DWT->CYCCNT;
        /* One loop calibrates at a time (A first); the others run held silent, as on
         * the ESP; a loop waiting to calibrate does not run yet. */
        const uint8_t stage = dual_stage;
        const uint8_t pending = dual_pending;
        for (uint32_t i = 0; i < 2U; i++)
        {
          if ((pending & (1U << i)) && i != stage)
          {
            continue;
          }
          const Dual_Cfg *c = &dual_cfg[i];
          anti[i] = Anc_Process(&anc_dual[i], (float)ain[c->ref] * (1.0f / 8388608.0f),
                                (float)ain[c->err] * (1.0f / 8388608.0f));
        }
        uint32_t dt = DWT->CYCCNT - t_anc;   /* both loops together */
        anc_dt_frame = dt;
        anc_cycles_last = dt;
        if (dt > anc_cycles_max_on)
        {
          anc_cycles_max_on = dt;
        }
        anc_win_sum += dt;
        anc_win_count++;
        if (dt > anc_win_max)
        {
          anc_win_max = dt;
        }
        if (stage != DUAL_RUN && anc_dual[stage].phase != ANC_CALIBRATE)
        {
          /* That loop is done: the next one waiting, or all run. */
          uint8_t left = (uint8_t)(pending & ~(1U << stage));
          uint8_t next = (left & 1U) ? 0U : (left & 2U) ? 1U : DUAL_RUN;
          dual_pending = left;
          dual_stage = next;
          if (next == DUAL_RUN)
          {
            dual_apply_enabled();
          }
          else
          {
            anc_dual[1U - next].enabled = 0;   /* silent while the next one learns its path */
          }
        }
        out[dual_cfg[0].spk] = (int32_t)(anti[0] * 8388607.0f);
        out[dual_cfg[1].spk] = (int32_t)(anti[1] * 8388607.0f);
        /* Blue LED: at least one loop actually running. */
        uint8_t running = 0;
        for (uint32_t i = 0; i < 2U; i++)
        {
          const Anc *a = &anc_dual[i];
          running |= (a->phase == ANC_ON && a->cal_ok && a->enabled) ? 1U : 0U;
        }
        LED_WRITE(BLUE, running);
      }
    }
    uint8_t mode_now = (app_state == APP_IDLE) ? mode_blk : 0xFF;
    if (anc_last_mode == 5 && mode_now != 5)
    {
      /* Leaving the speaker test: its LEDs off. */
      LED_WRITE(GREEN, 0);
      LED_WRITE(BLUE, 0);
    }
    if (anc_last_mode == 8 && mode_now != 8)
    {
      LED_WRITE(BLUE, 0);
    }
    anc_last_mode = mode_now;
    uint32_t tf2 = DWT->CYCCNT;   /* mode logic (and Anc_Process) done */
    tx[2 * f] = Audio_ToSai24(out[0]);
    tx[2 * f + 1] = Audio_ToSai24(out[1]);

    /* Streams: hand data to the main loop, which does the slow work. */
    if (++stream_frames >= MIC_STREAM_FRAMES)
    {
      mic_report[0] = stream_peak[0];
      mic_report_anc = (mode_blk == 4 && app_state == APP_IDLE)
                         ? (!anc_ready ? (uint8_t)ANC_CALIBRATE   /* being set up */
                            : (anc.phase == ANC_ON && !anc.enabled) ? (uint8_t)ANC_OFF : (uint8_t)anc.phase)
                         : 0xFFU;
      mic_report[1] = stream_peak[1];
      mic_report[2] = stream_peak[2];
      mic_report[3] = stream_peak[3];
      for (uint32_t i = 0; i < 4U; i++)
      {
        mic4_report[i] = mic4_peak[i];
        mic4_peak[i] = 0;
      }
      mic_report_ready = 1;
      for (uint32_t i = 0; i < 4U; i++)
      {
        stream_peak[i] = 0;
      }
      stream_frames = 0;
    }
    int32_t spec_src = (spec_ch < 2U) ? mic[spec_ch] : codec_in[spec_ch - 2U];
    if (spec_collecting && Audio_SpectrumAdd(&spectrum, spec_src))
    {
      spec_collecting = 0;
    }
    uint32_t tf3 = DWT->CYCCNT;   /* outputs and streams done */
    prof_mode += (tf2 - tf1) - anc_dt_frame;
    prof_anc += anc_dt_frame;
    prof_out += tf3 - tf2;
  }
  audio_prof[0] += prof_in;
  audio_prof[1] += prof_mode;
  audio_prof[2] += prof_anc;
  audio_prof[3] += prof_out;

  if (SAI1_Block_B->SR & SAI_xSR_OVRUDR)
  {
    audio_tx_underruns++;
    __HAL_SAI_CLEAR_FLAG(&hsai_BlockB1, SAI_FLAG_OVRUDR);
  }
  if (SAI1_Block_A->SR & SAI_xSR_OVRUDR)
  {
    audio_rx_overruns++;
    __HAL_SAI_CLEAR_FLAG(&hsai_BlockA1, SAI_FLAG_OVRUDR);
  }
  audio_frames += AUDIO_BLOCK_FRAMES;
  audio_blocks++;
  uint32_t cycles = DWT->CYCCNT - t_start;
  if (cycles > AUDIO_BLOCK_FRAMES * AUDIO_FRAME_CYCLES)
  {
    audio_overruns++;
  }
  if (cycles > audio_isr_max_cycles)
  {
    audio_isr_max_cycles = cycles;
  }
  if (cycles > audio_win_max_cycles)
  {
    audio_win_max_cycles = cycles;
  }
  audio_load_sum += cycles;
  audio_load_n++;
  if (cycles > audio_load_max)
  {
    audio_load_max = cycles;
  }
}

void HAL_SAI_ErrorCallback(SAI_HandleTypeDef *hsai)
{
  (void)hsai;
  audio_sai_errors++;
}

/* Mic DMA (SAI1 block A receive): half transfer = first half of the buffer is full,
 * transfer complete = second half. Handled directly instead of through
 * HAL_DMA_IRQHandler, which costs a lot per call in Debug builds and runs 6000 times a
 * second with small blocks. The speaker DMA (channel 2) needs no interrupt: it is kept
 * in step by the same buffer halves. */
__attribute__((optimize("O2")))
void GPDMA1_Channel1_IRQHandler(void)
{
  uint32_t sr = GPDMA1_Channel1->CSR;
  if (sr & (DMA_CSR_DTEF | DMA_CSR_ULEF | DMA_CSR_USEF))
  {
    GPDMA1_Channel1->CFCR = DMA_CFCR_DTEF | DMA_CFCR_ULEF | DMA_CFCR_USEF;
    audio_sai_errors++;
  }
  if (sr & DMA_CSR_HTF)
  {
    GPDMA1_Channel1->CFCR = DMA_CFCR_HTF;
    Audio_ProcessBlock(&audio_rx_buf[0], &audio_tx_buf[0]);
  }
  if (sr & DMA_CSR_TCF)
  {
    GPDMA1_Channel1->CFCR = DMA_CFCR_TCF;
    Audio_ProcessBlock(&audio_rx_buf[AUDIO_RX_WORDS / 2U], &audio_tx_buf[AUDIO_BUF_WORDS / 2U]);
  }
}
/* All LEDs as outputs, off. Enables the GPIO clocks itself, so Error_Handler() can use
 * it at any point of start-up. */
static void Board_LedInit(void)
{
  static GPIO_TypeDef *const ports[] = { LED_RED_PORT, LED_GREEN_PORT, LED_YELLOW_PORT, LED_BLUE_PORT };
  static const uint16_t pins[] = { LED_RED_PIN, LED_GREEN_PIN, LED_YELLOW_PIN, LED_BLUE_PIN };
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  for (uint32_t i = 0; i < 4U; i++)
  {
    if (ports[i] != NULL)
    {
      HAL_GPIO_WritePin(ports[i], pins[i], GPIO_PIN_RESET);
      gpio.Pin = pins[i];
      HAL_GPIO_Init(ports[i], &gpio);
    }
  }
}

/* Log lines in the ESP log format, "<I|W|E> (<ms>) <tag>: <text>", which the PC tools
 * pass through (sweep_capture.py also watches for "W (" / "E ("). Main loop only. Lines
 * are appended to log_buf and sent from the main loop once the UART is free; if the PC
 * is not reading and the buffer is full, newer lines are dropped (log_dropped).
 * printf here is newlib-nano without float support: print tenths with TENTHS(). */
static uint8_t log_buf[1024];
static size_t log_len;
volatile uint32_t log_dropped;

static void app_log(char level, const char *tag, const char *fmt, ...)
{
  char msg[200];
  int n = snprintf(msg, sizeof(msg), "%c (%lu) %s: ", level, (unsigned long)HAL_GetTick(), tag);
  size_t room = sizeof(msg) - (size_t)n - 2U;   /* keep 2 for "\r\n" */
  va_list ap;
  va_start(ap, fmt);
  int m = vsnprintf(&msg[n], room, fmt, ap);
  va_end(ap);
  if (m < 0)
  {
    m = 0;
  }
  else if ((size_t)m >= room)
  {
    m = (int)room - 1;                          /* truncated */
  }
  n += m;
  /* Also into dbg.log (newest first), except the once-a-second LOAD lines and the
   * export lines, which would push everything else out (they have their own fields). */
  if (strncmp(fmt, "LOAD,", 5) != 0 && strncmp(fmt, "CALX,", 5) != 0)
  {
    char (*dl)[DBG_LOG_CHARS] = (char (*)[DBG_LOG_CHARS])dbg.log;
    for (uint32_t i = DBG_LOG_LINES - 1U; i > 0U; i--)
    {
      memcpy(dl[i], dl[i - 1U], DBG_LOG_CHARS);
    }
    size_t k = ((size_t)n < DBG_LOG_CHARS - 1U) ? (size_t)n : DBG_LOG_CHARS - 1U;
    memcpy(dl[0], msg, k);
    dl[0][k] = '\0';
    dbg.log_seq++;
  }
  msg[n++] = '\r';
  msg[n++] = '\n';
  if (log_len + (size_t)n <= sizeof(log_buf))
  {
    memcpy(&log_buf[log_len], msg, (size_t)n);
    log_len += (size_t)n;
  }
  else
  {
    log_dropped++;
  }
}

/* A value in tenths as "%s%lu.%lu" arguments: sign, whole part, tenths. */
#define TENTHS(v) ((v) < 0.0f ? "-" : ""), (unsigned long)(lroundf(fabsf(v) * 10.0f) / 10), \
                  (unsigned long)(lroundf(fabsf(v) * 10.0f) % 10)

/* Serial commands, a first subset of esp_anc's handle_command() (same syntax, so its
 * tools work): "0".."7" = audio_mode, "s0".."s3" = stream_mode. */

/* Dual ANC state for the logs: overall, and why each loop is or is not playing. */
static void log_dual_state(const char *what)
{
  const char *st[2];
  const char *src[2];
  for (uint32_t i = 0; i < 2U; i++)
  {
    const Anc *a = &anc_dual[i];
    st[i] = !a->cal_ok ? "kept off by calibration"
            : !dual_loop_on[i] ? "switched off (a A / a B)"
            : dual_enabled ? "on" : "paused";
    src[i] = (dual_from_saved & (1U << i)) ? " (saved calibration)" : "";
  }
  app_log('I', "main", "%s: dual ANC %s. A (right): %s%s; B (left): %s%s", what,
          dual_enabled ? "on" : "paused", st[0], src[0], st[1], src[1]);
}

/* The calibration a loop starts from: the one saved in flash, else the built-in one
 * (cal_builtin_<board>.c), else NULL (it calibrates). *builtin says which. */
static const Anc_Cal *kept_cal(uint32_t slot, uint8_t *builtin)
{
  const Anc_Cal *c = CalStore_Get(slot, NULL);
  *builtin = 0;
  if (c == NULL)
  {
    c = CalStore_Builtin(slot);
    *builtin = (c != NULL);
  }
  return c;
}

/* "Using the saved calibration" line for a loop. */
static void log_saved_use(char name, const Anc_Cal *c, uint8_t builtin)
{
  app_log('I', "anc", "ANC %c (%s): using the %s calibration (SNR %s%lu.%lu dB, residual "
          "%s%lu.%lu dB, delay %lu samples). \"%s\" calibrates again",
          name, (name == 'A') ? "right" : "left", builtin ? "built-in" : "saved",
          TENTHS(c->snr_db), TENTHS(c->residual_db), (unsigned long)c->path_delay,
          (audio_mode != 8) ? "cal" : (name == 'A') ? "cal A" : "cal B");
}

/* "save": keep loop a's calibration in slot (0 = A, 1 = B). */
static void save_cal(uint32_t slot, const Anc *a)
{
  static Anc_Cal c;
  char name = (slot == 0U) ? 'A' : 'B';
  if (!Anc_GetCal(a, &c))
  {
    app_log('W', "main", "save %c: nothing to save yet (still calibrating)", name);
    return;
  }
  if (CalStore_Put(slot, &c) != HAL_OK)
  {
    app_log('E', "main", "save %c: writing the flash failed", name);
    return;
  }
  app_log('I', "main", "Saved ANC %c (%s): SNR %s%lu.%lu dB, residual %s%lu.%lu dB, delay %lu "
          "samples%s", name, (slot == 0U) ? "right" : "left", TENTHS(c.snr_db),
          TENTHS(c.residual_db), (unsigned long)c.path_delay,
          (c.cal_fail != ANC_CAL_GOOD) ? ". Calibration had kept it off; from the saved copy "
          "it WILL run" : "");
}

/* "saved": what is kept. */
static void log_saved(void)
{
  for (uint32_t i = 0; i < CAL_STORE_SLOTS; i++)
  {
    uint32_t seq = 0;
    const Anc_Cal *c = CalStore_Get(i, &seq);
    const Anc_Cal *b = CalStore_Builtin(i);
    if (b != NULL)
    {
      app_log('I', "main", "Built-in ANC %c (%s): SNR %s%lu.%lu dB, residual %s%lu.%lu dB, delay "
              "%lu samples%s", (i == 0U) ? 'A' : 'B', (i == 0U) ? "right" : "left",
              TENTHS(b->snr_db), TENTHS(b->residual_db), (unsigned long)b->path_delay,
              (c != NULL) ? " (the saved one below is used instead)" : "");
    }
    if (c == NULL)
    {
      app_log('I', "main", "Saved ANC %c (%s): none, %s", (i == 0U) ? 'A' : 'B',
              (i == 0U) ? "right" : "left", (b != NULL) ? "the built-in one is used" : "it calibrates");
    }
    else
    {
      app_log('I', "main", "Saved ANC %c (%s): SNR %s%lu.%lu dB, residual %s%lu.%lu dB, delay "
              "%lu samples (save #%lu)", (i == 0U) ? 'A' : 'B', (i == 0U) ? "right" : "left",
              TENTHS(c->snr_db), TENTHS(c->residual_db),
              (unsigned long)c->path_delay, (unsigned long)seq);
    }
  }
}

/* Share of the path model's energy in its last 32 taps, %: high means the path still
 * rings at the end of the model (longer than it covers). */
static uint32_t s_hat_tail_pct(const Anc *a)
{
  float all = 0.0f, tail = 0.0f;
  for (uint32_t k = 0; k < ANC_S_TAPS; k++)
  {
    float v = a->s_hat[k] * a->s_hat[k];
    all += v;
    if (k >= ANC_S_TAPS - 32U)
    {
      tail += v;
    }
  }
  return (all > 0.0f) ? (uint32_t)(100.0f * tail / all + 0.5f) : 0U;
}

/* "cal export": the saved calibrations as text, for Tests/cal_export.py, which writes
 * them into Core/Src/cal_builtin_<board>.c. Lines (in the log):
 *   CALX,<A|B>,<byte offset>,<base64 of up to CALX_CHUNK bytes of Anc_Cal>
 *   CALX,<A|B>,end,<bytes>,<CRC-32, hex>
 *   CALX,done
 * Sent a line at a time by the main loop, when the log buffer is empty. */
#define CALX_CHUNK 96U
static uint8_t calx_mask;     /* slots still to send */
static uint32_t calx_off;

static size_t base64(char *dst, const uint8_t *src, size_t n)
{
  static const char tab[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t o = 0;
  for (size_t i = 0; i < n; i += 3U)
  {
    uint32_t v = (uint32_t)src[i] << 16;
    if (i + 1U < n) v |= (uint32_t)src[i + 1U] << 8;
    if (i + 2U < n) v |= src[i + 2U];
    dst[o++] = tab[(v >> 18) & 63U];
    dst[o++] = tab[(v >> 12) & 63U];
    dst[o++] = (i + 1U < n) ? tab[(v >> 6) & 63U] : '=';
    dst[o++] = (i + 2U < n) ? tab[v & 63U] : '=';
  }
  dst[o] = '\0';
  return o;
}

static void calx_pump(void)
{
  if (calx_mask == 0U || log_len != 0U)
  {
    return;
  }
  uint32_t slot = (calx_mask & 1U) ? 0U : 1U;
  char name = (slot == 0U) ? 'A' : 'B';
  const Anc_Cal *c = CalStore_Get(slot, NULL);
  if (c == NULL)
  {
    calx_mask &= (uint8_t)~(1U << slot);   /* forgotten meanwhile */
    calx_off = 0;
  }
  else if (calx_off < sizeof(Anc_Cal))
  {
    static char b64[4U * ((CALX_CHUNK + 2U) / 3U) + 1U];
    uint32_t n = sizeof(Anc_Cal) - calx_off;
    if (n > CALX_CHUNK)
    {
      n = CALX_CHUNK;
    }
    base64(b64, (const uint8_t *)c + calx_off, n);
    app_log('I', "cal", "CALX,%c,%lu,%s", name, (unsigned long)calx_off, b64);
    calx_off += n;
    return;
  }
  else
  {
    app_log('I', "cal", "CALX,%c,end,%lu,%08lx", name, (unsigned long)sizeof(Anc_Cal),
            (unsigned long)CalStore_Crc32(c, sizeof(Anc_Cal)));
    calx_mask &= (uint8_t)~(1U << slot);
    calx_off = 0;
  }
  if (calx_mask == 0U)
  {
    app_log('I', "cal", "CALX,done");
  }
}

/* Calibration verdict for the logs. */
static const char *cal_verdict(const Anc *a)
{
  return a->cal_ok ? "ANC on"
         : (a->cal_fail == ANC_CAL_SNR_LOW) ? "ANC KEPT OFF: SNR too low"
         : (a->cal_fail == ANC_CAL_DELAY_LONG) ? "ANC KEPT OFF: path too long"
         : "ANC KEPT OFF: residual too high (moved during calibration? send 7, then 4 or 8)";
}

static void handle_command(const char *line)
{
  while (*line == ' ')
  {
    line++;
  }
  size_t len = strlen(line);
  while (len > 0U && line[len - 1U] == ' ')
  {
    len--;
  }
  if (len == 1U && line[0] >= '0' && line[0] <= '8')
  {
    audio_mode = (uint8_t)(line[0] - '0');
    app_log('I', "main", "audio_mode = %u", audio_mode);
  }
  else if (len == 1U && line[0] == 'a')
  {
    /* Pause / resume ANC, as the mode button (B1). */
    if (audio_mode == 4 && anc_ready && anc.phase != ANC_CALIBRATE)
    {
      anc.enabled = !anc.enabled;
      app_log('I', "main", "ANC %s", anc.enabled ? "on" : "paused");
    }
    else if (audio_mode == 8 && dual_ready && dual_stage == DUAL_RUN)
    {
      __disable_irq();
      dual_enabled = !dual_enabled;
      dual_apply_enabled();
      __enable_irq();
      log_dual_state("a");
    }
    else
    {
      app_log('W', "main", "a: only in mode 4 or 8, after calibration");
    }
  }
  else if (len == 3U && line[0] == 'a' && line[1] == ' ' && (line[2] == 'A' || line[2] == 'B'))
  {
    /* One dual loop on / off (W is kept, as for the button). */
    uint32_t i = (line[2] == 'A') ? 0U : 1U;
    if (audio_mode != 8)
    {
      app_log('W', "main", "a A / a B: only in dual ANC (mode 8)");
    }
    else
    {
      __disable_irq();
      dual_loop_on[i] = !dual_loop_on[i];
      if (dual_ready && dual_stage == DUAL_RUN)
      {
        dual_apply_enabled();
      }
      __enable_irq();
      app_log('I', "main", "ANC %c %s%s (A %s, B %s)", dual_cfg[i].name,
              dual_loop_on[i] ? "on" : "off",
              (dual_stage == DUAL_RUN) ? "" : ", from the end of calibration",
              dual_loop_on[0] ? "on" : "off", dual_loop_on[1] ? "on" : "off");
    }
  }
  else if (len == 2U && line[0] == 's' && line[1] >= '0' && line[1] <= '3')
  {
    stream_mode = (uint8_t)(line[1] - '0');
    if (stream_mode != 0U)
    {
      uart_test_periodic = 0;
    }
    app_log('I', "main", "stream_mode = %u", stream_mode);
  }
  else if (len == 10U && memcmp(line, "cal export", 10) == 0)
  {
    calx_mask = 0;
    calx_off = 0;
    for (uint32_t i = 0; i < CAL_STORE_SLOTS; i++)
    {
      if (CalStore_Get(i, NULL) != NULL)
      {
        calx_mask |= (uint8_t)(1U << i);
      }
    }
    if (calx_mask == 0U)
    {
      app_log('W', "main", "cal export: nothing saved (\"save\" first)");
      app_log('I', "cal", "CALX,done");
    }
  }
  else if (len >= 3U && memcmp(line, "cal", 3) == 0
           && (len == 3U || (len == 5U && line[3] == ' ' && (line[4] == 'A' || line[4] == 'B'))))
  {
    /* "cal": calibrate afresh (mode 4: its loop; mode 8: both); "cal A" / "cal B": one
     * loop of mode 8, the other keeps its model and is silent meanwhile. */
    uint8_t which = (len == 3U) ? 3U : (line[4] == 'A') ? 1U : 2U;
    if (audio_mode == 4 && len == 3U)
    {
      anc_force_cal = 1;
      anc_setup_req = 1;
    }
    else if (audio_mode == 8)
    {
      __disable_irq();
      dual_force_cal |= which;
      dual_setup_req |= which;
      __enable_irq();
    }
    else
    {
      app_log('W', "main", "cal: in mode 4, or mode 8 (cal, cal A, cal B)");
    }
  }
  else if (len >= 4U && memcmp(line, "save", 4) == 0
           && (len == 4U || (len == 6U && line[4] == ' ' && (line[5] == 'A' || line[5] == 'B'))))
  {
    /* "save": keep the current calibration(s) for the next start; "save A" / "save B":
     * one loop of mode 8. Mode 4 saves its ear's loop (side A or B). */
    if (audio_mode == 4 && len == 4U && anc_ready)
    {
      save_cal(anc_side, &anc);
    }
    else if (audio_mode == 8 && dual_ready)
    {
      for (uint32_t i = 0; i < 2U; i++)
      {
        if (len == 4U || line[5] == dual_cfg[i].name)
        {
          save_cal(i, &anc_dual[i]);
        }
      }
    }
    else
    {
      app_log('W', "main", "save: in mode 4, or mode 8 (save, save A, save B)");
    }
  }
  else if (len >= 6U && memcmp(line, "forget", 6) == 0
           && (len == 6U || (len == 8U && line[6] == ' ' && (line[7] == 'A' || line[7] == 'B'))))
  {
    /* "forget": drop the saved calibrations (both, or one); the next start calibrates. */
    for (uint32_t i = 0; i < CAL_STORE_SLOTS; i++)
    {
      if (len == 6U || line[7] == dual_cfg[i].name)
      {
        if (CalStore_Put(i, NULL) != HAL_OK)
        {
          app_log('E', "main", "forget %c: writing the flash failed", dual_cfg[i].name);
        }
        else
        {
          app_log('I', "main", "Forgot the saved ANC %c; it calibrates next time", dual_cfg[i].name);
        }
      }
    }
  }
  else if (len >= 5U && memcmp(line, "probe", 5) == 0)
  {
    /* "probe [A|B] <percent>": calibration hiss level for both ears or one, used from the
     * next calibration ("cal"); "probe" shows it. */
    uint32_t mask = 3U;
    size_t pos = 5U;
    uint8_t ok = 1;
    long pct = -1;
    if (len > 5U)
    {
      ok = (line[5] == ' ');
      pos = 6U;
      if (ok && len >= 8U && (line[6] == 'A' || line[6] == 'B') && line[7] == ' ')
      {
        mask = (line[6] == 'A') ? 1U : 2U;
        pos = 8U;
      }
      char arg[8];
      size_t an = len - pos;
      if (ok && an > 0U && an < sizeof(arg))
      {
        char *end;
        memcpy(arg, &line[pos], an);
        arg[an] = '\0';
        pct = strtol(arg, &end, 10);
        if (end == arg || *end != '\0')
        {
          pct = -1;
        }
      }
      ok = ok && pct >= 1 && pct <= (long)ANC_PROBE_MAX_PCT;
    }
    if (!ok)
    {
      app_log('W', "main", "probe: give a level 1-%u %% of full scale, for both ears or one: "
              "\"probe 20\", \"probe A 20\" (default 10)", (unsigned)ANC_PROBE_MAX_PCT);
    }
    else
    {
      for (uint32_t i = 0; i < 2U && pct > 0; i++)
      {
        if (mask & (1U << i))
        {
          anc_probe_pct[i] = (uint8_t)pct;
        }
      }
      app_log('I', "main", "Calibration hiss: A %u %%, B %u %% of full scale%s",
              (unsigned)anc_probe_pct[0], (unsigned)anc_probe_pct[1],
              (pct > 0) ? " (from the next \"cal\")" : "");
    }
  }
  else if (len >= 4U && memcmp(line, "side", 4) == 0
           && (len == 4U || (len == 6U && line[4] == ' ' && (line[5] == 'A' || line[5] == 'B'))))
  {
    /* "side A" / "side B": which ear mode 4 runs; it restarts on that ear (its saved
     * calibration, or a new one). "side" shows it. */
    if (len == 6U)
    {
      anc_side_req = (line[5] == 'A') ? 0U : 1U;
      if (audio_mode == 4)
      {
        anc_setup_req = 1;
      }
    }
    const Dual_Cfg *sc = &dual_cfg[anc_side_req];
    app_log('I', "main", "Mode 4 ear: %c (%s: ref AIN%u, err AIN%u, codec %s)%s", sc->name,
            sc->side, (unsigned)sc->ref, (unsigned)sc->err, sc->spk ? "R" : "L",
            (len == 6U && audio_mode == 4) ? ", restarting" : "");
  }
  else if (len == 5U && memcmp(line, "saved", 5) == 0)
  {
    log_saved();
  }
  else if (len >= 2U && line[0] == 'l' && line[1] == 'p' && (len == 2U || line[2] == ' '))
  {
    /* "lp <Hz>": ANC frequency limit (reference low-pass), 0 = none; "lp" shows it. As
     * on the ESP. The main loop applies it to the running loop(s). */
    if (len > 2U)
    {
      char arg[8];
      size_t an = len - 3U;
      char *end;
      long hz = -1;
      if (an > 0U && an < sizeof(arg))
      {
        memcpy(arg, &line[3], an);
        arg[an] = '\0';
        hz = strtol(arg, &end, 10);
        if (end == arg || *end != '\0')
        {
          hz = -1;
        }
      }
      if (hz < 0 || hz > 20000)
      {
        app_log('W', "main", "lp: give a cutoff in Hz, e.g. \"lp 800\" (0 = no limit)");
        return;
      }
      anc_lp_hz = (uint32_t)hz;
    }
    if (anc_lp_hz == 0U)
    {
      app_log('I', "main", "ANC frequency limit: off (full band)");
    }
    else
    {
      app_log('I', "main", "ANC frequency limit: below %lu Hz (-3 dB there, -12 dB/octave above)",
              (unsigned long)anc_lp_hz);
    }
  }
  else if (len >= 3U && line[0] == 'd' && line[1] == 'i' && line[2] == 'l' && (len == 3U || line[3] == ' '))
  {
    /* "dil N": widest tap spacing of the ANC filter, 1..ANC_W_STRIDE_MAX, as on the ESP. */
    if (len > 3U)
    {
      if (len != 5U || line[4] < '1' || line[4] > (char)('0' + ANC_W_STRIDE_MAX))
      {
        app_log('W', "main", "dil: give a tap spacing 1-%u, e.g. \"dil 8\" (1 = original filter)",
                (unsigned)ANC_W_STRIDE_MAX);
        return;
      }
      anc_dil = (uint32_t)(line[4] - '0');
    }
    app_log('I', "main", "ANC filter tap spacing: up to %lu (%s); W restarts if the spacing changes",
            (unsigned long)anc_dil, anc_dil == 1U ? "original 64 adjacent taps" : "dilated, 128 taps");
  }
  else if (len != 0U)
  {
    app_log('W', "main", "unknown command \"%.*s\" (so far: 0-8 = mode, s0-s3 = stream, a, a A, a B, lp, dil, cal, cal export, save, forget, saved, side, probe)",
            (int)len, line);
  }
}
/* dbg.cmd: run command number code (see Dbg_Panel) as its serial command. */
static void dbg_run(uint32_t code)
{
  static const struct { uint16_t code; const char *line; } tab[] = {
    { 1, "cal" },      { 11, "cal A" },    { 12, "cal B" },
    { 2, "save" },     { 21, "save A" },   { 22, "save B" },
    { 3, "side A" },   { 4, "side B" },
    { 5, "a" },        { 41, "a A" },      { 42, "a B" },
    { 6, "saved" },
    { 31, "forget A" }, { 32, "forget B" }, { 33, "forget" },
  };
  char line[16];
  const char *s = NULL;
  for (uint32_t i = 0; i < sizeof(tab) / sizeof(tab[0]); i++)
  {
    if (tab[i].code == code)
    {
      s = tab[i].line;
    }
  }
  if (code >= 100U && code <= 108U)
  {
    line[0] = (char)('0' + (code - 100U));
    line[1] = '\0';
    s = line;
  }
  else if (code >= 500U && code < 800U && code % 100U != 0U)
  {
    const char *who = (code < 600U) ? "" : (code < 700U) ? "A " : "B ";
    snprintf(line, sizeof(line), "probe %s%lu", who, (unsigned long)(code % 100U));
    s = line;
  }
  if (s == NULL)
  {
    app_log('W', "main", "dbg.cmd %lu: no such command (see Dbg_Panel in main.c)",
            (unsigned long)code);
    return;
  }
  app_log('I', "main", "dbg.cmd %lu: \"%s\"", (unsigned long)code, s);
  handle_command(s);
}

/* The rest of dbg, refreshed by the main loop every 100 ms. */
static Dbg_Loop dbg_loop_state(const Anc *a, uint8_t ready)
{
  if (!ready || a->phase == ANC_CALIBRATE)
  {
    return DBG_LOOP_CALIBRATING;
  }
  return !a->cal_ok ? DBG_LOOP_KEPT_OFF : a->enabled ? DBG_LOOP_ON : DBG_LOOP_PAUSED;
}

static void dbg_refresh(void)
{
  static uint32_t last_ms, last_saved_ms = UINT32_MAX;
  uint32_t now = HAL_GetTick();
  if (now - last_ms < 100U)
  {
    return;
  }
  last_ms = now;
  for (uint32_t i = 0; i < DBG_LOG_LINES; i++)
  {
    dbg.text[i] = (const char *)dbg.log[i];
  }
  const float to_pct = 100.0f / 8388608.0f;
  dbg.mode = audio_mode;
  dbg.side = dual_cfg[anc_side].name;
  for (uint32_t ch = 0; ch < 4U; ch++)
  {
    dbg.mic_pct[ch] = (float)dbg_mic_raw[ch] * to_pct;
    dbg.spk_L_pct[ch] = (float)dbg_spk_raw[0][ch] * to_pct;
    dbg.spk_R_pct[ch] = (float)dbg_spk_raw[1][ch] * to_pct;
  }
  uint8_t loud[2] = { 0, 0 };
  for (uint32_t ch = 1; ch < 4U; ch++)
  {
    for (uint32_t s = 0; s < 2U; s++)
    {
      if (dbg_spk_raw[s][ch] > dbg_spk_raw[s][loud[s]])
      {
        loud[s] = (uint8_t)ch;
      }
    }
  }
  dbg.spk_L_loudest = loud[0];
  dbg.spk_R_loudest = loud[1];

  /* The loops: mode 8 both, mode 4 its ear. */
  const uint8_t mode = audio_mode;
  for (uint32_t i = 0; i < 2U; i++)
  {
    const Anc *a = NULL;
    Dbg_Loop st = DBG_LOOP_IDLE;
    if (mode == 8U)
    {
      a = &anc_dual[i];
      st = (dual_pending & (1U << i)) ? DBG_LOOP_CALIBRATING : dbg_loop_state(a, dual_ready);
      if (st == DBG_LOOP_ON && !(dual_enabled && dual_loop_on[i]))
      {
        st = DBG_LOOP_PAUSED;
      }
    }
    else if (mode == 4U && i == anc_side)
    {
      a = &anc;
      st = dbg_loop_state(a, anc_ready);
    }
    dbg.loop[i] = st;
    if (a != NULL && st != DBG_LOOP_CALIBRATING)
    {
      dbg.snr_db[i] = a->cal_snr_db;
      dbg.residual_db[i] = a->cal_residual_db;
      dbg.delay[i] = a->path_delay;
      dbg.verdict[i] = (Anc_CalResult)a->cal_fail;
    }
  }
  dbg.cal_err_peak_pct = (uint32_t)(((uint64_t)anc_cal_err_peak * 100U) / 8388608U);

  /* What is kept in flash: twice a second (each check reads and CRCs the slot). */
  if (last_saved_ms == UINT32_MAX || now - last_saved_ms >= 500U)
  {
    last_saved_ms = now;
    for (uint32_t i = 0; i < CAL_STORE_SLOTS; i++)
    {
      uint32_t seq = 0;
      dbg.saved_seq[i] = (CalStore_Get(i, &seq) != NULL) ? seq : 0U;
      dbg.builtin[i] = (CalStore_Builtin(i) != NULL);
    }
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the System Power */
  SystemPower_Config();

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */
#if MIC_SOURCE_ADC
  Audio_ClockForAdc();
#endif
#if defined(BOARD_PCB)
  if (Board_AudioClock() != HAL_OK)
  {
    Error_Handler();   /* no 12.288 MHz clock on PH0 */
  }
#endif
  /* Nucleo: the SAI clock stays on PLL2 from HSI (PeriphCommonClock_Config) and the
   * STM32 makes the codec's MCLK on PE2. */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  // MX_I2C2_Init();   /* Nucleo (PF0/PF1); the PCB uses Board_I2C1_Init() below */
  MX_SAI1_Init();
  MX_ICACHE_Init();
  /* USER CODE BEGIN 2 */
  /* PCB bring-up: STM32 <-> codec test. Never returns, so nothing below runs.
   * UNCOMMENT THE NEXT LINE to run the test instead of the normal firmware. */
  // CodecTest_Run(&hsai_BlockA1, &hsai_BlockB1, &codec_cfg);

#if defined(BOARD_PCB)
  (void)MX_I2C2_Init;                     /* Nucleo only */
  HAL_GPIO_DeInit(GPIOE, GPIO_PIN_2);     /* MCLK output, not used on the PCB */
  if (Board_I2C1_Init() != HAL_OK)
  {
    Error_Handler();
  }
#else
  /* Nucleo: codec on I2C2 (PF1 / PF0). The STM32 generates the codec's MCLK (PE2) only
   * while SAI1 block A runs, so run it before touching the codec; Audio_Start() stops
   * and restarts it with the DMA. */
  MX_I2C2_Init();
  __HAL_SAI_ENABLE(&hsai_BlockA1);
#endif

  /* Bus scan: results in i2c_found_addrs / i2c_found_count / adau1372_addr. */
  i2c_found_count = 0;
  adau1372_addr = 0;
  for (uint8_t addr = 0x08; addr < 0x78; addr++)
  {
    if (HAL_I2C_IsDeviceReady(CODEC_I2C, addr << 1, 2, 10) == HAL_OK)
    {
      i2c_found_addrs[i2c_found_count++] = addr;
      if (addr >= ADAU1372_ADDR_FIRST && addr <= ADAU1372_ADDR_LAST && adau1372_addr == 0)
      {
        adau1372_addr = addr;
      }
    }
  }

  if (ADAU1372_Init(&codec, &codec_cfg) != HAL_OK)
  {
    Error_Handler();
  }


  /* UART to the PC (ST-LINK virtual COM port). Audio still runs if this fails. */
  uart_comm_init();
  uart_set_line_handler(handle_command);
  if (stream_mode != 0)
  {
    uart_test_periodic = 0;
  }
  Audio_SpectrumInit();
  Audio_ToneSet(&tone, TONE_HZ, 48000.0f, TONE_LEVEL);
  Audio_SpectrumStart(&spectrum);

  /* Cycle counter for the audio interrupt timing measurement. */
  DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  /* Instruction cache hit / miss counters, for the LOAD line. */
  ICACHE->CR |= ICACHE_CR_HITMEN | ICACHE_CR_MISSMEN | ICACHE_CR_HITMRST | ICACHE_CR_MISSMRST;

  uint8_t last_vol = 0xFF;

  /* Buttons and LEDs. */
  {
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();   /* Nucleo red LED (PG2; VddIO2 is on) */
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
#if defined(POWER_BTN_PORT)
    gpio.Pin = POWER_BTN_PIN;
    HAL_GPIO_Init(POWER_BTN_PORT, &gpio);
#endif
#if BOARD_HAS_REC_PLAY_BTNS
    gpio.Pull = GPIO_PULLUP;        /* record / play buttons connect to GND */
    gpio.Pin = REC_BTN_PIN;
    HAL_GPIO_Init(REC_BTN_PORT, &gpio);
    gpio.Pin = PLAY_BTN_PIN;
    HAL_GPIO_Init(PLAY_BTN_PORT, &gpio);
#endif
    /* Mode button: works with either polarity, as "different from start-up". If nothing
     * on the board holds the pin (it follows the internal pull-down, then the pull-up),
     * the pull-up stays on and the button must connect to GND. */
    gpio.Pin = MODE_BTN_PIN;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(MODE_BTN_PORT, &gpio);
    HAL_Delay(2);
    uint32_t with_down = MODE_BTN_PORT->IDR & MODE_BTN_PIN;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(MODE_BTN_PORT, &gpio);
    HAL_Delay(2);
    uint32_t with_up = MODE_BTN_PORT->IDR & MODE_BTN_PIN;
    if (with_down == with_up)
    {
      gpio.Pull = GPIO_NOPULL;
      HAL_GPIO_Init(MODE_BTN_PORT, &gpio);
    }
    mode_btn_idle = with_up;

    Board_LedInit();
    log_saved();   /* which loops start without calibrating */
  }

#if MIC_SOURCE_ADC
  /* The mics on the STM32 ADC; started before the SAI so samples are waiting. If it
   * fails, audio still runs (mics read 0) and adc_init_status shows it. */
  adc_init_status = Adc_Start();
#endif

  /* Start the spectrum stream's first collection, then audio. */
  spec_collecting = (stream_mode == 2 || stream_mode == 3);
  if (Audio_Start() != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Audio runs in the SAI DMA interrupt; this loop does the slow work, and nothing
     * here can make the audio late. */
    uart_comm_poll();

    /* Debugger panel (dbg): a command written from Live Watch, then the read-outs. */
    {
      uint32_t code = dbg.cmd;
      if (code != 0U)
      {
        dbg_run(code);
        dbg.cmd = 0;
        dbg.cmd_done++;
      }
      if (dbg.line[0] != '\0')
      {
        char l[sizeof(dbg.line)];
        for (uint32_t i = 0; i < sizeof(l); i++)
        {
          l[i] = dbg.line[i];
        }
        l[sizeof(l) - 1U] = '\0';
        dbg.line[0] = '\0';
        dbg.cmd_done++;
        handle_command(l);
      }
      dbg_refresh();
    }

    /* ANC set-up, out of the audio interrupt (see anc_ready). */
    {
      uint32_t lp_key = anc_lp_hz | (anc_dil << 24);   /* lp <= 20000 < 2^24 */
      if (anc_setup_req || (anc_ready && lp_key != anc_lp_applied))
      {
        anc_ready = 0;
        __DMB();
        if (anc_setup_req)
        {
          anc_setup_req = 0;   /* cleared first: a new request during this set-up is kept */
          Anc_Init(&anc, 48000.0f, 0.01f * (float)anc_probe_pct[anc_side_req]);
          anc_meas_have_on = anc_meas_have_off = 0;
          anc_meas_enabled = 0;
          anc_reduction_db = anc_reduction_vs_ref_db = 0.0f;
          anc.continuous = ANC_CONTINUOUS;
          Audio_ToneSet(&anc_noise, ANC_HZ, 48000.0f, ANC_NOISE_LEVEL);
          /* Start from the saved calibration if there is one (and "cal" did not ask for
           * a new one). */
          /* This ear's mics and speaker (as mode 8's loop A or B). */
          anc_side = anc_side_req;
          const Dual_Cfg *sc = &dual_cfg[anc_side];
          mode4_slot[0] = sc->ref;
          mode4_slot[1] = sc->err;
          anc_speaker = sc->spk;
          uint8_t builtin = 0;
          const Anc_Cal *kept = anc_force_cal ? NULL : kept_cal(anc_side, &builtin);
          anc_force_cal = 0;
          anc_cal_err_peak = 0;
          anc_from_saved = (kept != NULL) && Anc_LoadCal(&anc, kept);
          if (anc_from_saved)
          {
            log_saved_use(sc->name, kept, builtin);
          }
          else
          {
            app_log('I', "anc", "ANC %c (%s: ref AIN%u, err AIN%u, codec %s) alone: calibrating "
                    "(3.5 s, hiss at %u %% of full scale), keep quiet and still. \"save\" keeps "
                    "a calibration you like", sc->name, sc->side, (unsigned)sc->ref,
                    (unsigned)sc->err, sc->spk ? "R" : "L", (unsigned)anc_probe_pct[anc_side]);
          }
        }
        Anc_SetMaxStride(&anc, lp_key >> 24);
        Anc_SetLowpass(&anc, 48000.0f, (float)(lp_key & 0xFFFFFFU));
        anc_lp_applied = lp_key;
        __DMB();
        anc_ready = 1;
      }
    }

    /* Dual ANC set-up, likewise (see dual_ready). */
    {
      uint32_t lp_key = anc_lp_hz | (anc_dil << 24);
      if (dual_setup_req || (dual_ready && lp_key != dual_lp_applied))
      {
        dual_ready = 0;
        __DMB();
        __disable_irq();
        uint8_t req = dual_setup_req, force = dual_force_cal;
        dual_setup_req = 0;
        dual_force_cal = 0;
        __enable_irq();
        if (req != 0U)
        {
          uint8_t pend = (uint8_t)(dual_pending & ~req);
          for (uint32_t i = 0; i < 2U; i++)
          {
            if (!(req & (1U << i)))
            {
              continue;
            }
            Anc_Init(&anc_dual[i], 48000.0f, 0.01f * (float)anc_probe_pct[i]);
            anc_dual[i].continuous = 1;
            uint8_t builtin = 0;
            const Anc_Cal *kept = (force & (1U << i)) ? NULL : kept_cal(i, &builtin);
            if (kept != NULL && Anc_LoadCal(&anc_dual[i], kept))
            {
              dual_from_saved |= (uint8_t)(1U << i);
              log_saved_use(dual_cfg[i].name, kept, builtin);
            }
            else
            {
              dual_from_saved &= (uint8_t)~(1U << i);
              pend |= (uint8_t)(1U << i);
            }
          }
          if (req == 3U)
          {
            dual_enabled = 1;   /* entering mode 8 */
          }
          dual_pending = pend;
          dual_stage = (pend & 1U) ? 0U : (pend & 2U) ? 1U : DUAL_RUN;
          if (dual_stage == DUAL_RUN)
          {
            dual_apply_enabled();
          }
          else
          {
            anc_dual[1U - dual_stage].enabled = 0;   /* silent while the other learns */
            app_log('I', "anc", "Calibrating %s%s, 3.5 s each: keep quiet and still. "
                    "\"save\" keeps calibrations you like",
                    (pend & 1U) ? "A (right)" : "", (pend == 3U) ? ", then B (left)"
                    : (pend & 2U) ? "B (left)" : "");
          }
        }
        for (uint32_t i = 0; i < 2U; i++)
        {
          Anc_SetMaxStride(&anc_dual[i], lp_key >> 24);
          Anc_SetLowpass(&anc_dual[i], 48000.0f, (float)(lp_key & 0xFFFFFFU));
        }
        dual_lp_applied = lp_key;
        __DMB();
        dual_ready = 1;
      }
    }

    calx_pump();
    if (log_len != 0U && !uart_tx_busy() && uart_send(log_buf, log_len))
    {
      log_len = 0;
    }

    /* DAC volume: -12 dB for mic passthrough to keep feedback down, 0 dB otherwise.
     * Each step above 0x00 is 0.375 dB quieter. Changing it takes ~1 ms of I2C,
     * so it only happens when the setting changes. */
    uint8_t vol = (app_state == APP_IDLE && audio_mode == 1) ? 0x20 : 0x00;
    if (vol != last_vol)
    {
      last_vol = vol;
      ADAU1372_SetDacVolume(&codec, 0, vol);
      ADAU1372_SetDacVolume(&codec, 1, vol);
    }

    /* Crosstalk test results: "XTALK,<on|off>,<mic1>,<mic2>" in tenths of a dB. */
    if (xtalk_report && !uart_tx_busy())
    {
      volatile float *src = xtalk_report_on ? xtalk_on_db : xtalk_off_db;
      uint8_t msg[48];
      size_t n = 6;
      memcpy(msg, "XTALK,", 6);
      if (xtalk_report_on)
      {
        memcpy(&msg[n], "on", 2);
        n += 2;
      }
      else
      {
        memcpy(&msg[n], "off", 3);
        n += 3;
      }
      for (uint32_t ch = 0; ch < 2; ch++)
      {
        int32_t v = (int32_t)lroundf(src[ch] * 10.0f);
        msg[n++] = ',';
        if (v < 0)
        {
          msg[n++] = '-';
          v = -v;
        }
        n += uart_format_uint(&msg[n], (uint32_t)v);
      }
      msg[n++] = '\r';
      msg[n++] = '\n';
      if (uart_send(msg, n))
      {
        xtalk_report = 0;
      }
    }

    /* Speaker identification test: say which speaker just started. */
    if (spk_report && !uart_tx_busy())
    {
      const char *msg = (spk_report == 1U) ? "SPK,1,left,low\r\n" : "SPK,2,right,high\r\n";
      if (uart_send((const uint8_t *)msg, strlen(msg)))
      {
        spk_report = 0;
      }
    }

    /* Anc_Process() timing, once a second while the ANC demo runs. */
    static uint32_t time_last_ms;
    static uint8_t time_msg[48];
    static size_t time_msg_len;
    if ((audio_mode == 4 || audio_mode == 8) && HAL_GetTick() - time_last_ms >= 1000U)
    {
      time_last_ms = HAL_GetTick();
      /* Take and reset the window atomically with respect to the audio interrupt. */
      __disable_irq();
      uint32_t sum = anc_win_sum, count = anc_win_count, wmax = anc_win_max;
      anc_win_sum = 0;
      anc_win_count = 0;
      anc_win_max = 0;
      uint32_t lsum = audio_load_sum, ln = audio_load_n, lmax = audio_load_max;
      audio_load_sum = audio_load_n = audio_load_max = 0;
      uint32_t prof[4];
      for (uint32_t i = 0; i < 4U; i++)
      {
        prof[i] = audio_prof[i];
        audio_prof[i] = 0;
      }
      __enable_irq();
      /* Whole-block load (everything the audio interrupt does, not only Anc_Process), and
       * the instruction cache: misses mean code fetched from flash (wait states). The miss
       * counter saturates at 65535. "LOAD,<block avg>,<block max>,<budget>,<icache
       * misses per 1000 fetches>,<in>,<mode>,<anc>,<out>" in cycles; the budget is
       * AUDIO_BLOCK_FRAMES frames; the last four are per-block averages (audio_prof). */
      uint32_t hits = ICACHE->HMONR, misses = ICACHE->MMONR & 0xFFFFU;
      ICACHE->CR |= ICACHE_CR_HITMRST | ICACHE_CR_MISSMRST;
      uint32_t fetches = hits + misses;
      if (ln != 0U)
      {
        const uint32_t budget = AUDIO_BLOCK_FRAMES * AUDIO_FRAME_CYCLES;
        dbg.load_pct = (lsum / ln * 100U + budget / 2U) / budget;
        dbg.load_max_pct = (lmax * 100U + budget / 2U) / budget;
        app_log('I', "main", "LOAD,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu", (unsigned long)(lsum / ln),
                (unsigned long)lmax, (unsigned long)(AUDIO_BLOCK_FRAMES * AUDIO_FRAME_CYCLES),
                (unsigned long)(fetches ? (uint32_t)(((uint64_t)misses * 1000U) / fetches) : 0U),
                (unsigned long)(prof[0] / ln), (unsigned long)(prof[1] / ln),
                (unsigned long)(prof[2] / ln), (unsigned long)(prof[3] / ln));
      }
      if (count != 0U)
      {
        size_t n = 5;
        memcpy(time_msg, "TIME,", 5);
        n += uart_format_uint(&time_msg[n], sum / count);
        time_msg[n++] = ',';
        n += uart_format_uint(&time_msg[n], wmax);
        time_msg[n++] = ',';
        n += uart_format_uint(&time_msg[n], audio_isr_max_cycles);
        time_msg[n++] = '\r';
        time_msg[n++] = '\n';
        time_msg_len = n;
      }
    }
    if (time_msg_len != 0U && !uart_tx_busy() && uart_send(time_msg, time_msg_len))
    {
      time_msg_len = 0;
    }

    /* ANC calibration result: "ANC,cal,<snr>,<1 = ANC on | 0 = kept off>,<leak removed>",
     * dB in tenths. */
    if (anc.report && anc.report_phase == ANC_CALIBRATE && !uart_tx_busy())
    {
      int32_t snr = (int32_t)lroundf(anc.cal_snr_db * 10.0f);
      uint8_t msg[32];
      size_t n = 8;
      memcpy(msg, "ANC,cal,", 8);
      if (snr < 0)
      {
        msg[n++] = '-';
        snr = -snr;
      }
      n += uart_format_uint(&msg[n], (uint32_t)snr);
      msg[n++] = ',';
      msg[n++] = anc.cal_ok ? '1' : '0';
      /* How much of the anti-noise leaking into the reference mic is removed. */
      int32_t leak = (int32_t)lroundf(anc.leak_reduction_db * 10.0f);
      msg[n++] = ',';
      if (leak < 0)
      {
        msg[n++] = '-';
        leak = -leak;
      }
      n += uart_format_uint(&msg[n], (uint32_t)leak);
      msg[n++] = '\r';
      msg[n++] = '\n';
      if (uart_send(msg, n))
      {
        anc.report = 0;
        /* The details, as in esp_anc. The loop stays silent below 15 dB SNR, when the
         * path delay is past 112 of the model's 128 taps, or when the residual is above
         * -10 dB (STM32 addition). */
        uint32_t d = anc.path_delay;
        uint32_t us = (d * 1000000U + 24000U) / 48000U;
        app_log(anc.cal_ok ? 'I' : 'W', "anc",
                "ANC %c (%s) calibrated: SNR %s%lu.%lu dB, residual %s%lu.%lu dB, %s. Speaker (%s) "
                "-> error mic delay %lu samples (%lu.%02lu ms; the model covers %u); hiss %u %%, "
                "error mic peak %lu %% of full scale; model tail (last 32 taps) %lu %% of its energy",
                dual_cfg[anc_side].name, dual_cfg[anc_side].side, TENTHS(anc.cal_snr_db), TENTHS(anc.cal_residual_db),
                cal_verdict(&anc),
                (anc_speaker == 0U) ? "codec L" : (anc_speaker == 1U) ? "codec R" : "both",
                (unsigned long)d, (unsigned long)(us / 1000U), (unsigned long)((us % 1000U) / 10U),
                (unsigned)ANC_S_TAPS, (unsigned)anc_probe_pct[anc_side],
                (unsigned long)(((uint64_t)anc_cal_err_peak * 100U) / 8388608U),
                (unsigned long)s_hat_tail_pct(&anc));
      }
    }

    /* The loop recovered by itself: W ran away and was cleared (resets), or the output
     * was NaN / out of range and the loop's state was cleared (faults). */
    {
      static uint32_t seen_resets, seen_faults;
      if (anc.resets != seen_resets || anc.faults != seen_faults)
      {
        if (audio_mode == 4 && (anc.resets > seen_resets || anc.faults > seen_faults))
        {
          app_log('W', "anc", "ANC loop cleared itself: resets %lu, faults %lu",
                  (unsigned long)anc.resets, (unsigned long)anc.faults);
        }
        seen_resets = anc.resets;   /* also catches Anc_Init setting them back to 0 */
        seen_faults = anc.faults;
      }
    }

    /* Mode button (B1) in modes 4 / 8: say what each press did. */
    if (btn_event != 0U)
    {
      uint8_t ev = btn_event;
      btn_event = 0;
      if (ev == BTN_EV_IGNORED)
      {
        app_log('W', "main", "B1 ignored: ANC is still calibrating");
      }
      else if (audio_mode == 8)
      {
        log_dual_state("B1");
      }
      else
      {
        app_log('I', "main", "B1: ANC %s%s", anc.enabled ? "on" : "paused",
                anc.cal_ok ? "" : " (calibration kept it off: no anti-noise either way)");
      }
    }

    /* Dual ANC: each loop's calibration result and self-recovery, as for mode 4. */
    {
      static uint8_t was_running;
      uint8_t running = (audio_mode == 8 && dual_ready && dual_stage == DUAL_RUN);
      if (running && !was_running)
      {
        log_dual_state("Dual ANC running");
      }
      was_running = running;
      static uint32_t dual_seen_resets[2], dual_seen_faults[2];
      for (uint32_t i = 0; i < 2U; i++)
      {
        Anc *a = &anc_dual[i];
        const Dual_Cfg *c = &dual_cfg[i];
        if (dual_ready && a->report)
        {
          if (a->report_phase == ANC_CALIBRATE)
          {
            uint32_t d = a->path_delay;
            uint32_t us = (d * 1000000U + 24000U) / 48000U;
            app_log(a->cal_ok ? 'I' : 'W', "anc",
                    "ANC %c (%s: ref AIN%u, err AIN%u, codec %s) calibrated: SNR %s%lu.%lu dB, "
                    "residual %s%lu.%lu dB, %s. Delay %lu samples (%lu.%02lu ms; the model "
                    "covers %u)",
                    c->name, c->side, (unsigned)c->ref, (unsigned)c->err, c->spk ? "R" : "L",
                    TENTHS(a->cal_snr_db), TENTHS(a->cal_residual_db), cal_verdict(a),
                    (unsigned long)d, (unsigned long)(us / 1000U),
                    (unsigned long)((us % 1000U) / 10U), (unsigned)ANC_S_TAPS);
          }
          a->report = 0;   /* the periodic level reports are not used in this mode */
        }
        if (a->resets != dual_seen_resets[i] || a->faults != dual_seen_faults[i])
        {
          if (audio_mode == 8 && (a->resets > dual_seen_resets[i] || a->faults > dual_seen_faults[i]))
          {
            app_log('W', "anc", "ANC %c loop cleared itself: resets %lu, faults %lu", c->name,
                    (unsigned long)a->resets, (unsigned long)a->faults);
          }
          dual_seen_resets[i] = a->resets;
          dual_seen_faults[i] = a->faults;
        }
      }
    }

    /* Audio stalls as they happen (at most once a second), as in esp_anc:
     * "AUDIO,stall,<overruns>,<tx underruns>,<rx overruns>,<longest block since the last
     * line, cycles>". A block has AUDIO_BLOCK_FRAMES x 3333 = 26664 cycles. */
    {
      static uint32_t stall_check_ms, last_o, last_u, last_r;
      if (HAL_GetTick() - stall_check_ms >= 1000U)
      {
        stall_check_ms = HAL_GetTick();
        uint32_t o = audio_overruns, u = audio_tx_underruns, r = audio_rx_overruns;
        if (o != last_o || u != last_u || r != last_r)
        {
          app_log('W', "main", "AUDIO,stall,%lu,%lu,%lu,%lu", (unsigned long)o, (unsigned long)u,
                  (unsigned long)r, (unsigned long)audio_win_max_cycles);
          last_o = o;
          last_u = u;
          last_r = r;
        }
        audio_win_max_cycles = 0;
      }
    }

    /* ANC demo results: one line per measured period, retried until the UART is free. */
    if (anc.report && anc.report_phase != ANC_CALIBRATE && !uart_tx_busy())
    {
      uint8_t was_off = (anc.report_phase == ANC_OFF);
      int32_t lvl = (int32_t)lroundf((was_off ? anc.level_off_db : anc.level_on_db) * 10.0f);
      int32_t red = (int32_t)lroundf(anc.reduction_db * 10.0f);
      /* Paused with the mode button: the level was measured with the anti-noise silent. */
      uint8_t label_off = was_off || !anc.enabled;
      uint8_t msg[48];
      size_t n = 0;
      if (label_off)
      {
        memcpy(msg, "ANC,off,", 8);
        n = 8;
      }
      else
      {
        memcpy(msg, "ANC,on,", 7);
        n = 7;
      }
      if (lvl < 0)
      {
        msg[n++] = '-';
        lvl = -lvl;
      }
      n += uart_format_uint(&msg[n], (uint32_t)lvl);
      if (!label_off && !anc.continuous)
      {
        /* Alternating mode: the reduction against the OFF period before it. */
        msg[n++] = ',';
        if (red < 0)
        {
          msg[n++] = '-';
          red = -red;
        }
        n += uart_format_uint(&msg[n], (uint32_t)red);
      }
      msg[n++] = '\r';
      msg[n++] = '\n';
      if (uart_send(msg, n))
      {
        anc.report = 0;
      }
    }

    if (mic_report_ready && stream_mode == 3)
    {
      /* Kept until the UART is free (it is busy with a spectrum line most of the time),
       * so levels and spectra take turns. */
      if (!uart_tx_busy() && !(spec_quiet_uart && spec_collecting))
      {
        uint8_t msg[64];
        size_t n = 3;
        memcpy(msg, "LVL", 3);
        for (uint32_t i = 0; i < 4U; i++)
        {
          msg[n++] = ',';
          n += uart_format_uint(&msg[n], mic_report[i]);
        }
        msg[n++] = '\r';
        msg[n++] = '\n';
        if (uart_send(msg, n))
        {
          mic_report_ready = 0;
        }
      }
    }
    else if (mic_report_ready)
    {
      mic_report_ready = 0;
      if (stream_mode == 1 && (audio_mode == 5 || audio_mode == 7 || audio_mode == 8)
          && app_state == APP_IDLE)
      {
        /* Four-mic monitor / speaker ID test: all four inputs (Tests/mic4_plot.py). Skipped,
         * never waited for, if the UART is still busy. */
        uint8_t msg[64];
        size_t n = 4;
        memcpy(msg, "MIC4", 4);
        for (uint32_t ch = 0; ch < 4U; ch++)
        {
          msg[n++] = ',';
          n += uart_format_uint(&msg[n], mic4_report[ch]);
        }
        if (audio_mode == 8)
        {
          /* Each loop's state, as on the ESP: 0 = calibrating, 1 = off / paused, 2 = on. */
          for (uint32_t i = 0; i < 2U; i++)
          {
            const Anc *a = &anc_dual[i];
            msg[n++] = ',';
            msg[n++] = (!dual_ready || a->phase == ANC_CALIBRATE) ? '0'
                       : (a->phase == ANC_ON && a->cal_ok && a->enabled) ? '2' : '1';
          }
        }
        msg[n++] = '\r';
        msg[n++] = '\n';
        uart_send(msg, n);
      }
      else if (stream_mode == 1)
      {
        /* If UART is still busy this report is skipped, never waited for. */
        uint8_t msg[32];
        size_t n = 4;
        memcpy(msg, "MIC,", 4);
        n += uart_format_uint(&msg[n], mic_report[0]);
        msg[n++] = ',';
        n += uart_format_uint(&msg[n], mic_report[1]);
        if (mic_report_anc != 0xFFU)
        {
          /* ANC demo running: add its phase so the plot can mark the ON periods. */
          msg[n++] = ',';
          n += uart_format_uint(&msg[n], mic_report_anc);
        }
        msg[n++] = '\r';
        msg[n++] = '\n';
        uart_send(msg, n);
      }
    }

    uint8_t spec_stream = (stream_mode == 2 || stream_mode == 3);
    if (spec_stream && !spec_collecting && spectrum.phase == 0U)
    {
      /* Stream just switched on, or the last spectrum was sent: start collecting, once
       * the UART is idle if spec_quiet_uart is set. */
      if (!spec_quiet_uart || !uart_tx_busy())
      {
        Audio_SpectrumStart(&spectrum);
        __DMB();
        spec_collecting = 1;
      }
    }
    else if (spec_stream && !spec_collecting)
    {
      /* The interrupt has collected a full set of samples: run the FFT, format the
       * line, and send it once the UART is free. */
      if (spec_len == 0U)
      {
        while (!Audio_SpectrumStep(&spectrum))
        {
        }
        memcpy(spec_line, "FFT,", 4);
        spec_len = 4;
        spec_line[spec_len++] = (uint8_t)('0' + spec_ch);
        for (uint32_t k = 0; k < SPEC_BINS; k++)
        {
          spec_line[spec_len++] = ',';
          spec_len += uart_format_uint(&spec_line[spec_len], spectrum.db[k]);
        }
        spec_line[spec_len++] = '\r';
        spec_line[spec_len++] = '\n';
      }
      if (!uart_tx_busy() && uart_send(spec_line, spec_len))
      {
        spec_len = 0;
        spec_ch = (uint8_t)((spec_ch + 1U) % ((stream_mode == 3) ? 4U : 2U));
        Audio_SpectrumStart(&spectrum);   /* phase 0: collection restarts above */
      }
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMBOOST = RCC_PLLMBOOST_DIV1;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 20;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLLVCIRANGE_1;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the common periph clock
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_SAI1;
  PeriphClkInit.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLL2;
  PeriphClkInit.PLL2.PLL2Source = RCC_PLLSOURCE_HSI;
  PeriphClkInit.PLL2.PLL2M = 1;
  PeriphClkInit.PLL2.PLL2N = 30;
  PeriphClkInit.PLL2.PLL2P = 5;
  PeriphClkInit.PLL2.PLL2Q = 2;
  PeriphClkInit.PLL2.PLL2R = 2;
  PeriphClkInit.PLL2.PLL2RGE = RCC_PLLVCIRANGE_1;
  PeriphClkInit.PLL2.PLL2FRACN = 5898;
  PeriphClkInit.PLL2.PLL2ClockOut = RCC_PLL2_DIVP;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Power Configuration
  * @retval None
  */
static void SystemPower_Config(void)
{
  HAL_PWREx_EnableVddIO2();

  /*
   * Switch to SMPS regulator instead of LDO
   */
  /* PCB bring-up: the SMPS switch times out on the new PCB, so stay on the LDO there.
   * The Nucleo (-Q part) has the SMPS fitted. */
#if defined(BOARD_PCB)
  if (HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY) != HAL_OK)
#else
  if (HAL_PWREx_ConfigSupply(PWR_SMPS_SUPPLY) != HAL_OK)
#endif
  {
    Error_Handler();
  }
/* USER CODE BEGIN PWR */
/* USER CODE END PWR */
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x5060689D;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief ICACHE Initialization Function
  * @param None
  * @retval None
  */
static void MX_ICACHE_Init(void)
{

  /* USER CODE BEGIN ICACHE_Init 0 */

  /* USER CODE END ICACHE_Init 0 */

  /* USER CODE BEGIN ICACHE_Init 1 */

  /* USER CODE END ICACHE_Init 1 */

  /** Enable instruction cache (default 2-ways set associative cache)
  */
  if (HAL_ICACHE_Enable() != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ICACHE_Init 2 */

  /* USER CODE END ICACHE_Init 2 */

}

/**
  * @brief SAI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SAI1_Init(void)
{

  /* USER CODE BEGIN SAI1_Init 0 */

  /* USER CODE END SAI1_Init 0 */

  /* USER CODE BEGIN SAI1_Init 1 */

  /* USER CODE END SAI1_Init 1 */
  hsai_BlockA1.Instance = SAI1_Block_A;
  hsai_BlockA1.Init.Protocol = SAI_FREE_PROTOCOL;
  hsai_BlockA1.Init.AudioMode = SAI_MODEMASTER_RX;
  hsai_BlockA1.Init.DataSize = SAI_DATASIZE_24;
  hsai_BlockA1.Init.FirstBit = SAI_FIRSTBIT_MSB;
  hsai_BlockA1.Init.ClockStrobing = SAI_CLOCKSTROBING_RISINGEDGE;
  hsai_BlockA1.Init.Synchro = SAI_ASYNCHRONOUS;
  hsai_BlockA1.Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
  hsai_BlockA1.Init.NoDivider = SAI_MASTERDIVIDER_ENABLE;
  hsai_BlockA1.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_EMPTY;
  hsai_BlockA1.Init.AudioFrequency = SAI_AUDIO_FREQUENCY_48K;
  hsai_BlockA1.Init.SynchroExt = SAI_SYNCEXT_DISABLE;
  hsai_BlockA1.Init.MckOutput = SAI_MCK_OUTPUT_ENABLE;
  hsai_BlockA1.Init.MonoStereoMode = SAI_STEREOMODE;
  hsai_BlockA1.Init.CompandingMode = SAI_NOCOMPANDING;
  hsai_BlockA1.Init.PdmInit.Activation = DISABLE;
  hsai_BlockA1.Init.PdmInit.MicPairsNbr = 1;
  hsai_BlockA1.Init.PdmInit.ClockEnable = SAI_PDM_CLOCK1_ENABLE;
  hsai_BlockA1.FrameInit.FrameLength = 128;
  hsai_BlockA1.FrameInit.ActiveFrameLength = 1;
  hsai_BlockA1.FrameInit.FSDefinition = SAI_FS_STARTFRAME;
  hsai_BlockA1.FrameInit.FSPolarity = SAI_FS_ACTIVE_HIGH;
  hsai_BlockA1.FrameInit.FSOffset = SAI_FS_BEFOREFIRSTBIT;
  hsai_BlockA1.SlotInit.FirstBitOffset = 0;
  hsai_BlockA1.SlotInit.SlotSize = SAI_SLOTSIZE_32B;
  hsai_BlockA1.SlotInit.SlotNumber = 4;
  hsai_BlockA1.SlotInit.SlotActive = 0x00000003;
  if (HAL_SAI_Init(&hsai_BlockA1) != HAL_OK)
  {
    Error_Handler();
  }
  hsai_BlockB1.Instance = SAI1_Block_B;
  hsai_BlockB1.Init.Protocol = SAI_FREE_PROTOCOL;
  hsai_BlockB1.Init.AudioMode = SAI_MODESLAVE_TX;
  hsai_BlockB1.Init.DataSize = SAI_DATASIZE_24;
  hsai_BlockB1.Init.FirstBit = SAI_FIRSTBIT_MSB;
  hsai_BlockB1.Init.ClockStrobing = SAI_CLOCKSTROBING_FALLINGEDGE;
  hsai_BlockB1.Init.Synchro = SAI_SYNCHRONOUS;
  hsai_BlockB1.Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
  hsai_BlockB1.Init.NoDivider = SAI_MASTERDIVIDER_ENABLE;
  hsai_BlockB1.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_EMPTY;
  hsai_BlockB1.Init.SynchroExt = SAI_SYNCEXT_DISABLE;
  hsai_BlockB1.Init.MckOutput = SAI_MCK_OUTPUT_ENABLE;
  hsai_BlockB1.Init.MonoStereoMode = SAI_STEREOMODE;
  hsai_BlockB1.Init.CompandingMode = SAI_NOCOMPANDING;
  hsai_BlockB1.Init.TriState = SAI_OUTPUT_NOTRELEASED;
  hsai_BlockB1.Init.PdmInit.Activation = DISABLE;
  hsai_BlockB1.Init.PdmInit.MicPairsNbr = 1;
  hsai_BlockB1.Init.PdmInit.ClockEnable = SAI_PDM_CLOCK1_ENABLE;
  hsai_BlockB1.FrameInit.FrameLength = 128;
  hsai_BlockB1.FrameInit.ActiveFrameLength = 1;
  hsai_BlockB1.FrameInit.FSDefinition = SAI_FS_STARTFRAME;
  hsai_BlockB1.FrameInit.FSPolarity = SAI_FS_ACTIVE_HIGH;
  hsai_BlockB1.FrameInit.FSOffset = SAI_FS_BEFOREFIRSTBIT;
  hsai_BlockB1.SlotInit.FirstBitOffset = 0;
  hsai_BlockB1.SlotInit.SlotSize = SAI_SLOTSIZE_32B;
  hsai_BlockB1.SlotInit.SlotNumber = 4;
  hsai_BlockB1.SlotInit.SlotActive = 0x00000003;
  if (HAL_SAI_Init(&hsai_BlockB1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SAI1_Init 2 */

  /* USER CODE END SAI1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @param None
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  /* Start-up failed (no codec, no clock, ...): the red LED blinks (a few times a second
   * at 160 MHz, slower if it failed before the clock setup) so it is
   * not mistaken for a silent UART. In the debugger, the caller is in the call stack. */
  __disable_irq();
  Board_LedInit();
  while (1)
  {
    LED_TOGGLE(RED);
    for (volatile uint32_t i = 0; i < 1600000U; i++)
    {
    }
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
