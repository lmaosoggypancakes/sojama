/*
 * Kept ANC calibrations in flash (see cal_store.h).
 */
#include "cal_store.h"

#include <stddef.h>
#include <string.h>

/* Last 8 KB page of the STM32U575xI's 2 MB: bank 2, page 127. STM32U575xx_FLASH.ld ends
 * the program's ROM region 8 KB early so nothing else is ever placed here. */
#define CAL_STORE_ADDR   0x081FE000U
#define CAL_STORE_BANK   FLASH_BANK_2
#define CAL_STORE_PAGE   127U
#define CAL_SLOT_STRIDE  1024U

#define CAL_MAGIC        0x43434E41U   /* "ANCC" */
#define CAL_VERSION      1U            /* bump when Anc_Cal or this layout changes */

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t size;       /* sizeof(Cal_Slot) */
  uint32_t taps;       /* ANC_S_TAPS << 16 | ANC_F_TAPS */
  uint32_t seq;        /* save counter */
  Anc_Cal  cal;
  uint32_t crc;        /* CRC-32 of everything above */
} Cal_Slot;

/* Programmed in 16-byte quad-words. */
#define CAL_SLOT_BYTES   ((sizeof(Cal_Slot) + 15U) & ~15U)

_Static_assert(CAL_SLOT_BYTES <= CAL_SLOT_STRIDE, "slot too big for its stride");
_Static_assert(CAL_STORE_SLOTS * CAL_SLOT_STRIDE <= FLASH_PAGE_SIZE, "slots do not fit the page");

/* This board's built-in calibrations, if a Core/Src/cal_builtin_<board>.c defines them. */
extern const Cal_Builtin cal_builtin_board __attribute__((weak));

_Static_assert(sizeof(Anc_Cal) % 4U == 0U, "Anc_Cal must be whole words");

static uint32_t crc32(const void *data, size_t n)
{
  const uint8_t *p = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFU;
  while (n--)
  {
    crc ^= *p++;
    for (uint32_t k = 0; k < 8U; k++)
    {
      crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
    }
  }
  return ~crc;
}

uint32_t CalStore_Crc32(const void *data, size_t n)
{
  return crc32(data, n);
}

const Anc_Cal *CalStore_Builtin(uint32_t slot)
{
  const Cal_Builtin *b = &cal_builtin_board;
  if (b == NULL || slot >= CAL_STORE_SLOTS || !b->have[slot])
  {
    return NULL;
  }
  return &b->slot[slot].cal;
}

static const Cal_Slot *slot_addr(uint32_t slot)
{
  return (const Cal_Slot *)(CAL_STORE_ADDR + slot * CAL_SLOT_STRIDE);
}

static uint8_t slot_valid(const Cal_Slot *s)
{
  return s->magic == CAL_MAGIC && s->version == CAL_VERSION && s->size == sizeof(Cal_Slot)
         && s->taps == ((ANC_S_TAPS << 16) | ANC_F_TAPS)
         && s->crc == crc32(s, offsetof(Cal_Slot, crc));
}

const Anc_Cal *CalStore_Get(uint32_t slot, uint32_t *seq)
{
  if (slot >= CAL_STORE_SLOTS)
  {
    return NULL;
  }
  const Cal_Slot *s = slot_addr(slot);
  if (!slot_valid(s))
  {
    return NULL;
  }
  if (seq != NULL)
  {
    *seq = s->seq;
  }
  return &s->cal;
}

HAL_StatusTypeDef CalStore_Put(uint32_t slot, const Anc_Cal *c)
{
  /* The new page image: the slots as they are, with this one replaced. Quad-word
   * aligned for programming. */
  static uint8_t img_buf[CAL_STORE_SLOTS][CAL_SLOT_BYTES] __attribute__((aligned(16)));
  Cal_Slot *img[CAL_STORE_SLOTS];
  static uint8_t keep[CAL_STORE_SLOTS];
  if (slot >= CAL_STORE_SLOTS)
  {
    return HAL_ERROR;
  }
  uint32_t seq = 0;
  memset(img_buf, 0xFF, sizeof(img_buf));
  for (uint32_t i = 0; i < CAL_STORE_SLOTS; i++)
  {
    img[i] = (Cal_Slot *)img_buf[i];
    const Cal_Slot *s = slot_addr(i);
    keep[i] = slot_valid(s);
    if (keep[i])
    {
      memcpy(img[i], s, sizeof(Cal_Slot));
      if (s->seq > seq)
      {
        seq = s->seq;
      }
    }
  }
  keep[slot] = (c != NULL);
  if (c != NULL)
  {
    Cal_Slot *s = img[slot];
    memset(s, 0, sizeof(*s));
    s->magic = CAL_MAGIC;
    s->version = CAL_VERSION;
    s->size = (uint16_t)sizeof(Cal_Slot);
    s->taps = (ANC_S_TAPS << 16) | ANC_F_TAPS;
    s->seq = seq + 1U;
    s->cal = *c;
    s->crc = crc32(s, offsetof(Cal_Slot, crc));
  }

  HAL_StatusTypeDef st = HAL_FLASH_Unlock();
  if (st == HAL_OK)
  {
    FLASH_EraseInitTypeDef er = { 0 };
    uint32_t bad_page = 0;
    er.TypeErase = FLASH_TYPEERASE_PAGES;
    er.Banks = CAL_STORE_BANK;
    er.Page = CAL_STORE_PAGE;
    er.NbPages = 1;
    st = HAL_FLASHEx_Erase(&er, &bad_page);
    for (uint32_t i = 0; st == HAL_OK && i < CAL_STORE_SLOTS; i++)
    {
      if (!keep[i])
      {
        continue;   /* stays erased: no calibration */
      }
      const uint8_t *src = img_buf[i];
      uint32_t dst = (uint32_t)slot_addr(i);
      for (uint32_t off = 0; st == HAL_OK && off < CAL_SLOT_BYTES; off += 16U)
      {
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, dst + off, (uint32_t)(src + off));
      }
    }
    HAL_FLASH_Lock();
  }
  /* The instruction cache also caches data reads from flash: drop the old page. */
  HAL_ICACHE_Invalidate();
  if (st == HAL_OK)
  {
    for (uint32_t i = 0; i < CAL_STORE_SLOTS; i++)
    {
      if (keep[i] != slot_valid(slot_addr(i)))
      {
        st = HAL_ERROR;   /* read back wrong */
      }
    }
  }
  return st;
}
