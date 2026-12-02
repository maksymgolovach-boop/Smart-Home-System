/**
  ******************************************************************************
  * @file    ds18b20.h
  * @brief   Driver DS18B20 (1-Wire bit-bang) complet NON-BLOCANT.
  *
  *  - Un singur senzor pe magistrala (comanda Skip ROM), alimentat normal
  *    (VDD conectat, nu parazit), rezistenta pull-up 4.7k pe DATA
  *    (modulele DS18B20 cu 3 pini o au deja pe placa).
  *  - Pinul se configureaza automat ca Output Open-Drain in DS18B20_Init().
  *  - Intarzierile de microsecunde folosesc contorul de cicluri DWT
  *    (nu necesita timer hardware).
  *  - DS18B20_Process() executa cel mult UN pas pe apel (reset ~1 ms sau
  *    un octet ~0.6 ms), deci nu blocheaza protectiile din bucla principala.
  *    Asteptarea conversiei (750 ms) se face prin HAL_GetTick(), fara blocare.
  ******************************************************************************
  */
#ifndef DS18B20_H
#define DS18B20_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* ============================ Configurare ================================== */
#ifndef DS18B20_PERIOD_MS
#define DS18B20_PERIOD_MS       1000U   /* o masurare pe secunda                  */
#endif
#ifndef DS18B20_CONV_MS
#define DS18B20_CONV_MS         750U    /* timp conversie la 12 biti (datasheet)  */
#endif
#ifndef DS18B20_MAX_FAILS
#define DS18B20_MAX_FAILS       3U      /* esecuri consecutive -> valoare invalida */
#endif
#ifndef DS18B20_STALE_MS
#define DS18B20_STALE_MS        3000U   /* fara citire buna -> valoare invalida   */
#endif

typedef struct
{
  uint32_t ok;            /* citiri reusite                         */
  uint32_t no_presence;   /* senzorul nu a raspuns la reset         */
  uint32_t crc_errors;    /* CRC scratchpad gresit                  */
  uint32_t bus_errors;    /* linie blocata LOW / date 0x00 sau 0xFF */
  uint32_t range_errors;  /* valoare in afara -55..+125 C           */
} DS18B20_Stats_t;

/* ============================ API =========================================== */
void                   DS18B20_Init(GPIO_TypeDef *port, uint16_t pin);
void                   DS18B20_Process(uint32_t now_ms);   /* apel continuu, non-blocant */
uint8_t                DS18B20_IsValid(void);              /* 1 = temperatura recenta si corecta */
float                  DS18B20_GetTempC(void);             /* ultima valoare buna (grade C) */
const DS18B20_Stats_t *DS18B20_GetStats(void);

/* Utilitar public (testabil): CRC8 Dallas/Maxim, polinom x^8+x^5+x^4+1 */
uint8_t                DS18B20_Crc8(const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* DS18B20_H */
