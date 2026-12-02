/**
  ******************************************************************************
  * @file    ds18b20.c
  * @brief   Driver DS18B20 non-blocant (1-Wire bit-bang + masina de stari).
  *
  *  Ciclu de masurare (repetat la DS18B20_PERIOD_MS):
  *    RESET -> SKIP ROM (0xCC) -> CONVERT T (0x44) -> asteptare 750 ms
  *    RESET -> SKIP ROM (0xCC) -> READ SCRATCHPAD (0xBE) -> 9 octeti -> CRC
  *  Fiecare apel DS18B20_Process() executa un singur pas din lista de mai sus.
  *
  *  Temporizari 1-Wire (datasheet DS18B20, modul standard):
  *    reset    : LOW 480 us, eliberare, esantionare prezenta la 70 us, +410 us
  *    scrie 1  : LOW 6 us, eliberare, +64 us
  *    scrie 0  : LOW 60 us, eliberare, +10 us
  *    citeste  : LOW 3 us, eliberare, esantionare la +10 us, +53 us
  *  Intreruperile sunt dezactivate doar in ferestrele critice (<= 70 us),
  *  restul timpului UART/SysTick functioneaza normal.
  ******************************************************************************
  */
#include "ds18b20.h"
#include <string.h>

#define OW_CMD_SKIP_ROM        0xCCU
#define OW_CMD_CONVERT_T       0x44U
#define OW_CMD_READ_SCRATCHPAD 0xBEU
#define DS18B20_POWERON_RAW    0x0550   /* 85.0 C: valoare implicita dupa alimentare */

/* ============================ Nivel fizic 1-Wire =========================== */
static GPIO_TypeDef *s_port;
static uint16_t      s_pin;

#ifndef DS18B20_HOST_TEST

static uint32_t s_cycles_per_us = 1U;

static void dwt_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
  s_cycles_per_us   = SystemCoreClock / 1000000U;
  if (s_cycles_per_us == 0U)
  {
    s_cycles_per_us = 1U;
  }
}

static inline void delay_us(uint32_t us)
{
  const uint32_t start = DWT->CYCCNT;
  const uint32_t ticks = us * s_cycles_per_us;
  while ((DWT->CYCCNT - start) < ticks)
  {
  }
}

static inline void    line_low(void)     { s_port->BSRR = (uint32_t)s_pin << 16U; }
static inline void    line_release(void) { s_port->BSRR = (uint32_t)s_pin; }
static inline uint8_t line_read(void)    { return ((s_port->IDR & s_pin) != 0U) ? 1U : 0U; }

static void ow_hal_init(void)
{
  GPIO_InitTypeDef g = {0};

  line_release();                       /* linie eliberata (HIGH prin pull-up) */
  g.Pin   = s_pin;
  g.Mode  = GPIO_MODE_OUTPUT_OD;        /* open-drain obligatoriu pe 1-Wire    */
  g.Pull  = GPIO_PULLUP;                /* ajutor; pull-up-ul real e 4.7k extern */
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(s_port, &g);
  dwt_init();
}

/* Returneaza 1 daca senzorul a raspuns cu puls de prezenta */
static uint8_t ow_reset(void)
{
  uint32_t primask;
  uint8_t  presence;

  if (line_read() == 0U)
  {
    return 0U;                          /* linie blocata LOW (scurt / lipsa pull-up) */
  }

  line_low();
  delay_us(480U);

  primask = __get_PRIMASK();
  __disable_irq();
  line_release();
  delay_us(70U);
  presence = (line_read() == 0U) ? 1U : 0U;
  __set_PRIMASK(primask);

  delay_us(410U);
  return presence;
}

static void ow_write_bit(uint8_t bit)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  line_low();
  if (bit != 0U)
  {
    delay_us(6U);
    line_release();
    __set_PRIMASK(primask);
    delay_us(64U);
  }
  else
  {
    __set_PRIMASK(primask);             /* un LOW mai lung (pana la 120 us) e permis */
    delay_us(60U);
    line_release();
    delay_us(10U);
  }
}

static uint8_t ow_read_bit(void)
{
  uint8_t  bit;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  line_low();
  delay_us(3U);
  line_release();
  delay_us(10U);
  bit = line_read();
  __set_PRIMASK(primask);
  delay_us(53U);
  return bit;
}

static void ow_write_byte(uint8_t value)
{
  uint8_t i;
  for (i = 0U; i < 8U; i++)
  {
    ow_write_bit(value & 0x01U);        /* LSB primul */
    value >>= 1;
  }
}

static uint8_t ow_read_byte(void)
{
  uint8_t i;
  uint8_t value = 0U;
  for (i = 0U; i < 8U; i++)
  {
    value >>= 1;
    if (ow_read_bit() != 0U)
    {
      value |= 0x80U;
    }
  }
  return value;
}

#else  /* DS18B20_HOST_TEST: nivelul fizic e simulat de testul de pe PC */
void    ow_hal_init(void);
uint8_t ow_reset(void);
void    ow_write_byte(uint8_t value);
uint8_t ow_read_byte(void);
#endif

/* ============================ Masina de stari ============================== */
typedef enum
{
  ST_IDLE = 0,
  ST_CONV_RESET,
  ST_CONV_SKIP,
  ST_CONV_CMD,
  ST_CONV_WAIT,
  ST_READ_RESET,
  ST_READ_SKIP,
  ST_READ_CMD,
  ST_READ_BYTES,
  ST_EVALUATE
} DsState_t;

static DsState_t       s_state;
static uint8_t         s_started;
static uint32_t        s_cycle_tick;
static uint32_t        s_conv_tick;
static uint8_t         s_buf[9];
static uint8_t         s_idx;
static float           s_temp_c;
static uint8_t         s_valid;
static uint8_t         s_first_reading;
static uint8_t         s_fail_count;
static uint32_t        s_last_ok_tick;
static DS18B20_Stats_t s_stats;

uint8_t DS18B20_Crc8(const uint8_t *data, uint8_t len)
{
  uint8_t crc = 0U;
  uint8_t i;
  uint8_t b;

  for (i = 0U; i < len; i++)
  {
    uint8_t byte = data[i];
    for (b = 0U; b < 8U; b++)
    {
      uint8_t mix = (uint8_t)((crc ^ byte) & 0x01U);
      crc >>= 1;
      if (mix != 0U)
      {
        crc ^= 0x8CU;
      }
      byte >>= 1;
    }
  }
  return crc;
}

static void cycle_failed(uint32_t *counter)
{
  (*counter)++;
  if (s_fail_count < 0xFFU)
  {
    s_fail_count++;
  }
  if (s_fail_count >= DS18B20_MAX_FAILS)
  {
    s_valid = 0U;
  }
  s_state = ST_IDLE;
}

static void evaluate_scratchpad(uint32_t now_ms)
{
  uint8_t all_zero = 1U;
  uint8_t all_ff   = 1U;
  uint8_t i;
  int16_t raw;
  uint8_t res;
  float   t;

  for (i = 0U; i < 9U; i++)
  {
    if (s_buf[i] != 0x00U) { all_zero = 0U; }
    if (s_buf[i] != 0xFFU) { all_ff = 0U; }
  }
  if ((all_zero != 0U) || (all_ff != 0U))
  {
    cycle_failed(&s_stats.bus_errors);  /* nimeni nu a raspuns corect pe linie */
    return;
  }

  if (DS18B20_Crc8(s_buf, 8U) != s_buf[8])
  {
    cycle_failed(&s_stats.crc_errors);
    return;
  }

  raw = (int16_t)(((uint16_t)s_buf[1] << 8) | s_buf[0]);

  /* La rezolutie < 12 biti, bitii de jos sunt nedefiniti -> mascati */
  res = (uint8_t)((s_buf[4] >> 5) & 0x03U);
  if (res == 0U)      { raw = (int16_t)(raw & ~0x0007); }
  else if (res == 1U) { raw = (int16_t)(raw & ~0x0003); }
  else if (res == 2U) { raw = (int16_t)(raw & ~0x0001); }

  if ((s_first_reading != 0U) && (raw == DS18B20_POWERON_RAW))
  {
    s_first_reading = 0U;               /* 85.0 C de la alimentare: ignorat o data */
    s_state = ST_IDLE;
    return;
  }
  s_first_reading = 0U;

  t = (float)raw / 16.0f;
  if ((t < -55.0f) || (t > 125.0f))
  {
    cycle_failed(&s_stats.range_errors);
    return;
  }

  s_temp_c       = t;
  s_valid        = 1U;
  s_fail_count   = 0U;
  s_last_ok_tick = now_ms;
  s_stats.ok++;
  s_state        = ST_IDLE;
}

/* ============================ API public =================================== */
void DS18B20_Init(GPIO_TypeDef *port, uint16_t pin)
{
  s_port = port;
  s_pin  = pin;
  ow_hal_init();

  s_state         = ST_IDLE;
  s_started       = 0U;
  s_valid         = 0U;
  s_temp_c        = 0.0f;
  s_first_reading = 1U;
  s_fail_count    = 0U;
  s_idx           = 0U;
  memset(&s_stats, 0, sizeof(s_stats));
}

void DS18B20_Process(uint32_t now_ms)
{
  switch (s_state)
  {
    case ST_IDLE:
      if ((s_started == 0U) || ((now_ms - s_cycle_tick) >= DS18B20_PERIOD_MS))
      {
        s_started    = 1U;
        s_cycle_tick = now_ms;
        s_state      = ST_CONV_RESET;
      }
      break;

    case ST_CONV_RESET:
      if (ow_reset() != 0U) { s_state = ST_CONV_SKIP; }
      else                  { cycle_failed(&s_stats.no_presence); }
      break;

    case ST_CONV_SKIP:
      ow_write_byte(OW_CMD_SKIP_ROM);
      s_state = ST_CONV_CMD;
      break;

    case ST_CONV_CMD:
      ow_write_byte(OW_CMD_CONVERT_T);
      s_conv_tick = now_ms;
      s_state     = ST_CONV_WAIT;
      break;

    case ST_CONV_WAIT:                    /* asteptare non-blocanta */
      if ((now_ms - s_conv_tick) >= DS18B20_CONV_MS)
      {
        s_state = ST_READ_RESET;
      }
      break;

    case ST_READ_RESET:
      if (ow_reset() != 0U) { s_state = ST_READ_SKIP; }
      else                  { cycle_failed(&s_stats.no_presence); }
      break;

    case ST_READ_SKIP:
      ow_write_byte(OW_CMD_SKIP_ROM);
      s_state = ST_READ_CMD;
      break;

    case ST_READ_CMD:
      ow_write_byte(OW_CMD_READ_SCRATCHPAD);
      s_idx   = 0U;
      s_state = ST_READ_BYTES;
      break;

    case ST_READ_BYTES:                   /* un octet pe apel */
      s_buf[s_idx] = ow_read_byte();
      s_idx++;
      if (s_idx >= sizeof(s_buf))
      {
        s_state = ST_EVALUATE;
      }
      break;

    case ST_EVALUATE:
      evaluate_scratchpad(now_ms);
      break;

    default:
      s_state = ST_IDLE;
      break;
  }

  /* Valoare veche (senzor deconectat intre timp) -> invalida */
  if ((s_valid != 0U) && ((now_ms - s_last_ok_tick) > DS18B20_STALE_MS))
  {
    s_valid = 0U;
  }
}

uint8_t DS18B20_IsValid(void)
{
  return s_valid;
}

float DS18B20_GetTempC(void)
{
  return s_temp_c;
}

const DS18B20_Stats_t *DS18B20_GetStats(void)
{
  return &s_stats;
}
