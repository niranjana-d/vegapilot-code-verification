#include "ms5611.h"

#include <stddef.h>

uint8_t vp_ms5611_crc4(const uint16_t prom[VP_MS5611_PROM_WORD_COUNT])
{
    uint16_t remainder = 0U;
    uint8_t byte_index;

    if (prom == NULL) {
        return 0U;
    }

    for (byte_index = 0U; byte_index < 16U; ++byte_index) {
        uint16_t byte_value;
        uint8_t bit_index;

        if ((byte_index & 1U) != 0U) {
            byte_value = (uint16_t)(prom[byte_index >> 1U] & 0x00FFU);
        } else {
            byte_value = (uint16_t)(prom[byte_index >> 1U] >> 8U);
        }

        /* The CRC nibble (PROM[7] low byte) is zeroed for calculation. */
        if (byte_index == 15U) {
            byte_value = 0U;
        }
        remainder ^= byte_value;

        for (bit_index = 0U; bit_index < 8U; ++bit_index) {
            if ((remainder & 0x8000U) != 0U) {
                remainder = (uint16_t)((remainder << 1U) ^ 0x3000U);
            } else {
                remainder = (uint16_t)(remainder << 1U);
            }
        }
    }

    return (uint8_t)((remainder >> 12U) & 0x0FU);
}

bool vp_ms5611_prom_crc_valid(const uint16_t prom[VP_MS5611_PROM_WORD_COUNT])
{
    if (prom == NULL) {
        return false;
    }
    return vp_ms5611_crc4(prom) == (uint8_t)(prom[7] & 0x000FU);
}

vp_result_t vp_ms5611_conversion_command(vp_ms5611_conversion_t conversion,
                                         vp_ms5611_osr_t osr,
                                         uint8_t *out_command)
{
    static const uint8_t osr_bits[] = {0U, 2U, 4U, 6U, 8U};
    uint8_t conversion_bits;

    if (out_command == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if ((osr < VP_MS5611_OSR_256) || (osr > VP_MS5611_OSR_4096)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    switch (conversion) {
    case VP_MS5611_CONVERT_PRESSURE:
        conversion_bits = 0x40U;
        break;
    case VP_MS5611_CONVERT_TEMPERATURE:
        conversion_bits = 0x50U;
        break;
    default:
        return VP_RESULT_INVALID_ARGUMENT;
    }

    *out_command = (uint8_t)(conversion_bits | osr_bits[osr]);
    return VP_RESULT_OK;
}

vp_result_t vp_ms5611_conversion_max_time_us(vp_ms5611_osr_t osr,
                                             uint32_t *out_time_us)
{
    static const uint32_t max_time_us[] = {600U, 1170U, 2280U, 4540U, 9040U};

    if (out_time_us == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if ((osr < VP_MS5611_OSR_256) || (osr > VP_MS5611_OSR_4096)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    *out_time_us = max_time_us[osr];
    return VP_RESULT_OK;
}

vp_result_t vp_ms5611_compensate(
    const uint16_t prom[VP_MS5611_PROM_WORD_COUNT],
    uint32_t raw_pressure,
    uint32_t raw_temperature,
    vp_ms5611_compensated_t *out_values)
{
    int64_t d_t;
    int64_t temperature;
    int64_t offset;
    int64_t sensitivity;
    int64_t temperature_2;
    int64_t offset_2;
    int64_t sensitivity_2;
    int64_t pressure;
    uint8_t coefficient;

    if ((prom == NULL) || (out_values == NULL)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if ((raw_pressure == 0U) || (raw_pressure > VP_MS5611_RAW_MAX) ||
        (raw_temperature == 0U) || (raw_temperature > VP_MS5611_RAW_MAX)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!vp_ms5611_prom_crc_valid(prom)) {
        return VP_RESULT_DATA_INVALID;
    }
    for (coefficient = 1U; coefficient <= 6U; ++coefficient) {
        if (prom[coefficient] == 0U) {
            return VP_RESULT_DATA_INVALID;
        }
    }

    d_t = (int64_t)raw_temperature - ((int64_t)prom[5] * 256LL);
    temperature = 2000LL + ((d_t * (int64_t)prom[6]) / 8388608LL);
    offset = ((int64_t)prom[2] * 65536LL) +
             (((int64_t)prom[4] * d_t) / 128LL);
    sensitivity = ((int64_t)prom[1] * 32768LL) +
                  (((int64_t)prom[3] * d_t) / 256LL);

    if (temperature < 2000LL) {
        const int64_t delta = temperature - 2000LL;
        const int64_t delta_squared = delta * delta;

        temperature_2 = (d_t * d_t) / 2147483648LL;
        offset_2 = (5LL * delta_squared) / 2LL;
        sensitivity_2 = (5LL * delta_squared) / 4LL;

        if (temperature < -1500LL) {
            const int64_t very_cold_delta = temperature + 1500LL;
            const int64_t very_cold_squared = very_cold_delta * very_cold_delta;
            offset_2 += 7LL * very_cold_squared;
            sensitivity_2 += (11LL * very_cold_squared) / 2LL;
        }
    } else {
        temperature_2 = 0LL;
        offset_2 = 0LL;
        sensitivity_2 = 0LL;
    }

    temperature -= temperature_2;
    offset -= offset_2;
    sensitivity -= sensitivity_2;

    pressure = ((((int64_t)raw_pressure * sensitivity) / 2097152LL) - offset) /
               32768LL;

    /* Datasheet operating/linear calculation bounds: -40..85 C, 10..1200 mbar. */
    if ((temperature < -4000LL) || (temperature > 8500LL) ||
        (pressure < 1000LL) || (pressure > 120000LL)) {
        return VP_RESULT_DATA_INVALID;
    }

    out_values->temperature_centi_c = (int32_t)temperature;
    out_values->pressure_pa = (uint32_t)pressure;
    return VP_RESULT_OK;
}
