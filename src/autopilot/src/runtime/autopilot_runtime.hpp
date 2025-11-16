#pragma once

#include "autopilot_result.hpp"
#include "config/autopilot_config.hpp"
#include "config/units/point_of_sail.hpp"
#include "external/input_manager.hpp"
#include "external/output_manager.hpp"
#include "state_machine_runtime.hpp"

class AutopilotRuntime
{
public:
    AutopilotRuntime(InputManager &input_manager, OutputManager &output_manager);

    void set_autopilot_config(const AutopilotConfig &autopilot_config);

    AutopilotResult tick();

private:
    InputManager &input_manager;

    StateMachineRuntime state_machine;

    const AutopilotConfig *config;

    bool auto_mode;
    PointOfSail current_point_of_sail;
};
