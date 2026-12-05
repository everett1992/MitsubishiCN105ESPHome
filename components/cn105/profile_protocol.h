#pragma once
#include "cn105_protocol.h"
#include "cn105_types.h"
#include <cstdio>

namespace esphome::cn105 {

// Payload fields shared by the heat-pump and Lossnay dialects.
struct CommonProtocol {
    /// A field is only decoded when the payload actually carries it. Every real 0x62
    /// payload is 16 bytes, so these checks are a no-op on a healthy link. They matter
    /// when a short frame passes the checksum: FrameParser does not clear its buffer
    /// between frames, so a byte past the payload is the previous frame's byte, and
    /// decoding it silently publishes a plausible wrong temperature.
    static heatpumpStatus decode_room_status(const uint8_t* data, size_t length,
                                             const heatpumpStatus& previous) {
        heatpumpStatus status = previous;
        if (length > 6) {
            status.outsideAirTemperature = data[5] > 1 ? (data[5] - 128) / 2.0f : NAN;
            if (data[6] != 0) {
                status.roomTemperature = (static_cast<int>(data[6]) - 128) / 2.0f;
            } else {
                const auto room = cn105_protocol::lookup_value_opt(ROOM_TEMP_MAP, ROOM_TEMP, 32, data[3]);
                if (room) status.roomTemperature = static_cast<float>(*room);
            }
        }
        if (length > 13) {
            status.runtimeHours = static_cast<float>((data[11] << 16) | (data[12] << 8) | data[13]) / 60;
        }
        return status;
    }

    /// Lowest payload length decode_room_status() can take anything from.
    static constexpr size_t ROOM_STATUS_MIN_LENGTH = 7;
    /// Lowest payload length decode_error() needs (it reads data[4] and data[5]).
    static constexpr size_t ERROR_MIN_LENGTH = 6;

    template<typename Sensor>
    static void publish_if_present(Sensor* sensor, float value) {
        if (sensor != nullptr) sensor->publish_state(value);
    }

    template<typename Target>
    static bool apply_status(Target& target, const heatpumpStatus& status) {
        if (status == target.currentStatus) return false;

        target.currentStatus.operating = status.operating;
        target.currentStatus.compressorFrequency = status.compressorFrequency;
        target.currentStatus.inputPower = status.inputPower;
        target.currentStatus.kWh = status.kWh;
        target.currentStatus.runtimeHours = status.runtimeHours;
        target.currentStatus.roomTemperature = status.roomTemperature;
        target.currentStatus.outsideAirTemperature = status.outsideAirTemperature;
        target.setCurrentTemperature(target.currentStatus.roomTemperature);

        target.updateAction();
        target.publish_state();

        publish_if_present(target.compressor_frequency_sensor_, target.currentStatus.compressorFrequency);
        publish_if_present(target.input_power_sensor_, target.currentStatus.inputPower);
        publish_if_present(target.kwh_sensor_, target.currentStatus.kWh);
        publish_if_present(target.runtime_hours_sensor_, target.currentStatus.runtimeHours);
        // Outside air temperature is a raw sensor reading and must not be
        // mapped through the indoor thermostat Fahrenheit lookup table (#724).
        publish_if_present(target.outside_air_temperature_sensor_, target.currentStatus.outsideAirTemperature);
        return true;
    }

    static std::string decode_error(const uint8_t* data) {
        // Bit 7 announces error-reporting availability, rather than an error.
        const uint8_t code = data[4] & 0x7F;
        const uint8_t sub = data[5];
        if (code == 0 && sub == 0) return "No Error";
        char buffer[32];
        std::snprintf(buffer, sizeof(buffer), "Error 0x%02X sub 0x%02X", code, sub);
        return buffer;
    }
};

}  // namespace esphome::cn105
