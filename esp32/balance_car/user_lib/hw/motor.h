
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

namespace motor
{
    enum class fault_code : uint32_t
    {
        NONE = 0,
        SENSOR_INIT,
        SENSOR_TIMEOUT,
        BUS_VOLTAGE,
        BUS_STALE,
        ADC_READ,
        OVERCURRENT,
        SAMPLE_TIMEOUT,
        PWM_UPDATE,
        ALIGNMENT,
        TASK_TIMEOUT,
        COMMAND_TIMEOUT,
        EMERGENCY_STOP
    };

    enum class fault_source : uint32_t
    {
        NONE = 0,
        ADC_INTERVAL,
        PWM_COMMAND,
        FOC_SAMPLE,
        FOC_INTERVAL,
        FOC_REJECT,
        ENCODER_AGE
    };

    struct target_current
    {
        float id_A = 0.0f;
        float iq_A = 0.0f;
    };

    struct current_info
    {
        uint64_t timestamp_us = 0;

        float electrical_angle_rad = 0.0f;
        float mechanical_angle_rad = 0.0f;
        float mechanical_speed_rad_s = 0.0f;
        float encoder_direction = 0.0f;

        float phase_A[3] = {};
        float id_A = 0.0f;
        float iq_A = 0.0f;

        bool valid = false;
    };

    struct fault_info
    {
        bool active = false;
        fault_code code = fault_code::NONE;

        uint8_t motor_index = 0xFF;
        uint64_t timestamp_us = 0;

        uint16_t raw_a = 0;
        uint16_t raw_b = 0;

        fault_source source = fault_source::NONE;
        uint32_t detail_us = 0;
        uint32_t adc_age_us = 0;
        uint32_t heartbeat_age_us = 0;
    };

    struct foc_info
    {
        bool initialized = false;
        bool ready = false;

        uint64_t command_us = 0;
        uint32_t command_sequence = 0;
        target_current target[2] = {};
        current_info current[2] = {};

        float bus_voltage_V = 0.0f;
        uint64_t bus_timestamp_us = 0;
        float alignment_error_rad[2] = {};
        float alignment_peak_rad[2] = {};

        fault_info fault = {};
    };

    bool init();
    bool set_iq(float left_A, float right_A);
    void release_iq();
    void emergency_stop();
    bool outputs_forced_low();
    int phase_error_ticks();
    bool get_info(foc_info &snapshot);
} // namespace motor

#endif
