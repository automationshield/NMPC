#include "arm_reference.h"
#include "main.h"
#include "user_defines.h"
#include <math.h>
#if DEF_ARM_REFERENCE_SEQUENCE
#include "arm_reference_sequence.h"
static ArmReferenceSequence sequence;
#endif

static float reference = DEF_ARM_REFERENCE_RAD;
static float target = DEF_ARM_REFERENCE_RAD;
static uint32_t raw_adc;
static uint8_t valid;

#if DEF_ARM_REFERENCE_FROM_POT && !DEF_ARM_REFERENCE_SEQUENCE
static ADC_HandleTypeDef pot_adc;
static uint32_t last_adc_tick;
static float filtered_adc;
static uint8_t have_sample;
#endif

uint8_t ArmReference_Init(void) {
    ArmReference_Reset();
#if DEF_ARM_REFERENCE_FROM_POT && !DEF_ARM_REFERENCE_SEQUENCE
    // HSI / 8 = 8 MHz ADC kernel clock, independent of the control timer.
    __HAL_RCC_CLKP_CONFIG(RCC_CLKPSOURCE_HSI);
    __HAL_RCC_ADC_CONFIG(RCC_ADCCLKSOURCE_CLKP);
    __HAL_RCC_ADC12_CLK_ENABLE();
    pot_adc.Instance = ADC1;
    pot_adc.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;
    pot_adc.Init.Resolution = ADC_RESOLUTION_16B;
    pot_adc.Init.ScanConvMode = ADC_SCAN_DISABLE;
    pot_adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    pot_adc.Init.LowPowerAutoWait = DISABLE;
    pot_adc.Init.ContinuousConvMode = ENABLE;
    pot_adc.Init.NbrOfConversion = 1;
    pot_adc.Init.DiscontinuousConvMode = DISABLE;
    pot_adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    pot_adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    pot_adc.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
    pot_adc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    pot_adc.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
    pot_adc.Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(&pot_adc) != HAL_OK)
        return 0;
    if (HAL_ADCEx_Calibration_Start(&pot_adc, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) !=
        HAL_OK)
        return 0;
    ADC_ChannelConfTypeDef channel = {0};
    channel.Channel = ADC_CHANNEL_5; // PB1 = Arduino A3 on NUCLEO-H753ZI
    channel.Rank = ADC_REGULAR_RANK_1;
    channel.SamplingTime = ADC_SAMPLETIME_387CYCLES_5;
    channel.SingleDiff = ADC_SINGLE_ENDED;
    channel.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(&pot_adc, &channel) != HAL_OK)
        return 0;
    if (HAL_ADC_Start(&pot_adc) != HAL_OK)
        return 0;
#endif
    return 1;
}

void ArmReference_Update(uint8_t tracking_enabled) {
#if DEF_ARM_REFERENCE_SEQUENCE
    reference =
        ArmSequence_Next(&sequence, tracking_enabled, (uint32_t)(DEF_TREG * 1000000.0f + 0.5f));
    target = reference;
    valid = 1;
#elif DEF_ARM_REFERENCE_FROM_POT
    // No polling wait in the control loop: consume the latest completed sample.
    if (__HAL_ADC_GET_FLAG(&pot_adc, ADC_FLAG_EOC)) {
        raw_adc = HAL_ADC_GetValue(&pot_adc);
        __HAL_ADC_CLEAR_FLAG(&pot_adc, ADC_FLAG_OVR);
        last_adc_tick = HAL_GetTick();
        filtered_adc =
            have_sample ? filtered_adc + 0.1f * ((float)raw_adc - filtered_adc) : (float)raw_adc;
        have_sample = 1;
    }
    valid = have_sample && (HAL_GetTick() - last_adc_tick <= 100U);
    if (!valid)
        return; // retain the last reference on missing ADC data
    float normalized = 2.0f * filtered_adc / 65535.0f - 1.0f;
    if (fabsf(normalized) <= 0.02f)
        normalized = 0.0f;
    else
        normalized = copysignf((fabsf(normalized) - 0.02f) / 0.98f, normalized);
    target = DEF_ARM_REFERENCE_RAD + DEF_ARM_POT_RANGE_RAD * normalized;
    if (tracking_enabled) {
        const float max_delta = DEF_ARM_REFERENCE_SLEW * DEF_TREG;
        const float delta = target - reference;
        reference += fmaxf(-max_delta, fminf(max_delta, delta));
    }
#else
    (void)tracking_enabled;
#endif
}

void ArmReference_Reset(void) {
    reference = DEF_ARM_REFERENCE_RAD;
    target = reference;
    raw_adc = 0;
#if DEF_ARM_REFERENCE_SEQUENCE
    ArmSequence_Reset(&sequence);
    valid = 1;
#else
    valid = 0;
#if DEF_ARM_REFERENCE_FROM_POT
    last_adc_tick = 0;
    filtered_adc = 0;
    have_sample = 0;
#endif
#endif
}

float ArmReference_Get(void) {
    return reference;
}
float ArmReference_Target(void) {
    return target;
}
uint32_t ArmReference_Raw(void) {
    return raw_adc;
}
uint8_t ArmReference_Valid(void) {
    return valid;
}
