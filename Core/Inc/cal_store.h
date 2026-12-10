/*
 * Kept ANC calibrations in flash, so the ANC can start without calibrating.
 *
 * One 8 KB flash page (the last page of bank 2, kept out of the program by the linker
 * script) holds one slot per loop:
 *   slot 0 = loop A (right: ref AIN1, err AIN0, codec L output)
 *   slot 1 = loop B (left:  ref AIN3, err AIN2, codec R output); mode 4's loop is B
 * Each slot has a magic number, a layout version and a CRC, so an empty, old or damaged
 * slot reads as "none" and that loop calibrates as before. The data stays on the chip
 * across power cycles and reflashing (the programmer erases only the pages the program
 * uses), and belongs to that board: a new board starts with nothing saved.
 */
#ifndef CAL_STORE_H
#define CAL_STORE_H

#include <stddef.h>
#include <stdint.h>
#include "anc.h"
#include "stm32u5xx_hal.h"

#define CAL_STORE_SLOTS 2U

/* Built-in calibrations, compiled into the firmware for one board
 * (Core/Src/cal_builtin_<board>.c, written by Tests/cal_export.py from that board's saved
 * calibrations). Used when the flash has none saved, so they survive reflashing even
 * when the programmer erases the whole chip. */
typedef union
{
  uint32_t w[sizeof(Anc_Cal) / 4U];
  Anc_Cal  cal;
} Cal_BuiltinSlot;
typedef struct
{
  uint8_t         have[CAL_STORE_SLOTS];
  Cal_BuiltinSlot slot[CAL_STORE_SLOTS];
} Cal_Builtin;

/* The built-in calibration for a slot, or NULL. */
const Anc_Cal *CalStore_Builtin(uint32_t slot);

/* CRC-32 (zlib's), as used in the slots and by "cal export". */
uint32_t CalStore_Crc32(const void *data, size_t n);

/* The kept calibration in a slot, or NULL if there is none (or it is not valid). seq,
 * if not NULL, gets the save counter (which save this was, counting all slots). */
const Anc_Cal *CalStore_Get(uint32_t slot, uint32_t *seq);

/* Keep c in a slot (c = NULL: empty the slot), leaving the other slot as it is. Takes a
 * few ms (page erase + programming). Reads from bank 2 wait while it erases: the audio
 * interrupt's code and data are in bank 1 (the program spills into bank 2 only with
 * start-up tables and printf's character table), so the audio keeps running; if the
 * program grows that may change, and a save would then show as one AUDIO,stall. */
HAL_StatusTypeDef CalStore_Put(uint32_t slot, const Anc_Cal *c);

#endif /* CAL_STORE_H */
