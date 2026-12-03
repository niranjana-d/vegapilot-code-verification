#include <assert.h>
#include <stdint.h>

#include "ms5611.h"

static void test_crc4_reference_vector(void)
{
    const uint16_t prom[VP_MS5611_PROM_WORD_COUNT] = {
        0x3132U, 0x3334U, 0x3536U, 0x3738U,
        0x3940U, 0x4142U, 0x4344U, 0x4500U,
    };

    assert(vp_ms5611_crc4(prom) == 0x0BU);
}

static void test_datasheet_compensation_vector(void)
{
    uint16_t prom[VP_MS5611_PROM_WORD_COUNT] = {
        0U, 40127U, 36924U, 23317U, 23282U, 33464U, 28312U, 0U,
    };
    vp_ms5611_compensated_t values;

    prom[7] = (uint16_t)((prom[7] & 0xFFF0U) | vp_ms5611_crc4(prom));
    assert(vp_ms5611_compensate(prom, 9085466U, 8569150U, &values) ==
           VP_RESULT_OK);
    assert(values.temperature_centi_c == 2007);
    assert(values.pressure_pa == 100009U);
}

static void test_commands_and_conversion_bounds(void)
{
    uint8_t command = 0U;
    uint32_t maximum_time_us = 0U;

    assert(vp_ms5611_conversion_command(VP_MS5611_CONVERT_PRESSURE,
                                        VP_MS5611_OSR_4096,
                                        &command) == VP_RESULT_OK);
    assert(command == 0x48U);
    assert(vp_ms5611_conversion_command(VP_MS5611_CONVERT_TEMPERATURE,
                                        VP_MS5611_OSR_1024,
                                        &command) == VP_RESULT_OK);
    assert(command == 0x54U);
    assert(vp_ms5611_conversion_max_time_us(VP_MS5611_OSR_4096,
                                            &maximum_time_us) == VP_RESULT_OK);
    assert(maximum_time_us == 9040U);
}

static void test_bad_prom_and_adc_rejected(void)
{
    uint16_t prom[VP_MS5611_PROM_WORD_COUNT] = {
        0U, 40127U, 36924U, 23317U, 23282U, 33464U, 28312U, 0U,
    };
    vp_ms5611_compensated_t values;

    prom[7] = (uint16_t)((prom[7] & 0xFFF0U) | vp_ms5611_crc4(prom));
    prom[1] ^= 1U;
    assert(vp_ms5611_compensate(prom, 9085466U, 8569150U, &values) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_ms5611_compensate(prom, VP_MS5611_RAW_MAX + 1U, 8569150U,
                                &values) == VP_RESULT_DATA_INVALID);
}

int main(void)
{
    test_crc4_reference_vector();
    test_datasheet_compensation_vector();
    test_commands_and_conversion_bounds();
    test_bad_prom_and_adc_rejected();
    return 0;
}
