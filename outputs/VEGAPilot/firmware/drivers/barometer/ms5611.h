#ifndef VEGAPILOT_DRIVER_MS5611_H
#define VEGAPILOT_DRIVER_MS5611_H

#include "../../common/types.h"

#define VP_MS5611_PROM_WORD_COUNT 8U
#define VP_MS5611_RAW_MAX 0x00FFFFFFUL
#define VP_MS5611_RESET_COMMAND 0x1EU
#define VP_MS5611_RESET_TIME_US 2800U

typedef enum {
    VP_MS5611_OSR_256 = 0,
    VP_MS5611_OSR_512,
    VP_MS5611_OSR_1024,
    VP_MS5611_OSR_2048,
    VP_MS5611_OSR_4096
} vp_ms5611_osr_t;

typedef enum {
    VP_MS5611_CONVERT_PRESSURE = 0,
    VP_MS5611_CONVERT_TEMPERATURE
} vp_ms5611_conversion_t;

typedef struct {
    uint32_t pressure_pa;
    int32_t temperature_centi_c;
} vp_ms5611_compensated_t;

/* PROM CRC-4 over the eight 16-bit words; CRC is stored in PROM[7] low nibble. */
uint8_t vp_ms5611_crc4(const uint16_t prom[VP_MS5611_PROM_WORD_COUNT]);
bool vp_ms5611_prom_crc_valid(const uint16_t prom[VP_MS5611_PROM_WORD_COUNT]);

/* Build the chip command byte for a chosen conversion and oversampling ratio. */
vp_result_t vp_ms5611_conversion_command(vp_ms5611_conversion_t conversion,
                                         vp_ms5611_osr_t osr,
                                         uint8_t *out_command);

/* Datasheet maximum ADC conversion time, in microseconds. */
vp_result_t vp_ms5611_conversion_max_time_us(vp_ms5611_osr_t osr,
                                             uint32_t *out_time_us);

/*
 * Apply the MS5611 first- and second-order compensation equations. Inputs are
 * raw 24-bit ADC values and the complete PROM. Output pressure is Pa; output
 * temperature is 0.01 degrees Celsius. Invalid PROM/ADC/range returns an error.
 */
vp_result_t vp_ms5611_compensate(
    const uint16_t prom[VP_MS5611_PROM_WORD_COUNT],
    uint32_t raw_pressure,
    uint32_t raw_temperature,
    vp_ms5611_compensated_t *out_values);

#endif /* VEGAPILOT_DRIVER_MS5611_H */
