#pragma once

#include "autopilot_result.hpp"
#include "loader/autopilot_loader.hpp"
#include "runtime/autopilot_runtime.hpp"

class Autopilot
{
public:
    Autopilot(InputManager &input_manager, OutputManager &output_manager);

    /**
     * @brief Loads and parses the configuration from a CBOR-encoded data buffer.
     *
     * Initializes a CBOR parser with the provided data buffer and attempts to parse
     * the profile and populate the internal AutopilotConfig object.
     *
     * @param buffer Pointer to the buffer containing CBOR-encoded profile data.
     * @param size Size of the CBOR data buffer in bytes.
     */
    AutopilotResult load_config_from_cbor_buffer(const uint8_t *buffer, size_t size);
    AutopilotResult load_config_from_cbor_value(const CborValue &value);

    AutopilotResult tick();

private:
    AutopilotLoader loader;
    AutopilotConfig config;
    AutopilotRuntime runtime;
};
