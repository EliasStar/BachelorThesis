#include "autopilot.hpp"

Autopilot::Autopilot(InputManager &input_manager, OutputManager &output_manager)
    : runtime({input_manager, output_manager}) {}

AutopilotResult Autopilot::load_config_from_cbor_buffer(const uint8_t *buffer, size_t size)
{
    CborParser parser;
    CborValue root;
    if (cbor_parser_init(buffer, size, 0, &parser, &root) != CborNoError || !cbor_value_is_map(&root))
        return AutopilotResult::AUTOPILOT_LOADER_ERROR;

    CborValue autopilot_value;
    if (cbor_value_map_find_value(&root, "autopilot", &autopilot_value) != CborNoError)
        return AutopilotResult::AUTOPILOT_LOADER_ERROR;

    return load_config_from_cbor_value(autopilot_value);
}

AutopilotResult Autopilot::load_config_from_cbor_value(const CborValue &value)
{
    if (loader.load_autopilot_config(value, config) != AutopilotResult::AUTOPILOT_OK)
        return AutopilotResult::AUTOPILOT_LOADER_ERROR;

    runtime.set_autopilot_config(config);
    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult Autopilot::tick()
{
    if (runtime.tick() != AutopilotResult::AUTOPILOT_OK)
        return AutopilotResult::AUTOPILOT_RUNTIME_ERROR;

    return AutopilotResult::AUTOPILOT_OK;
}
