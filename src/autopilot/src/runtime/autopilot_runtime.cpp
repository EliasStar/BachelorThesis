#include "autopilot_runtime.hpp"

AutopilotRuntime::AutopilotRuntime(InputManager &input_manager, OutputManager &output_manager)
    : input_manager(input_manager),
      state_machine({input_manager, output_manager}),
      config(nullptr) {}

void AutopilotRuntime::set_autopilot_config(const AutopilotConfig &autopilot_config)
{
    config = &autopilot_config;

    state_machine.init_averages(config->averages);
    state_machine.set_state_machine(config->standby);

    auto_mode = true;
    current_point_of_sail = PointOfSail::UNKNOWN;
}

AutopilotResult AutopilotRuntime::tick()
{
    if (config == nullptr)
        return AutopilotResult::RUNTIME_NO_CONFIG;

    if (auto_mode)
    {
        auto pos_val = input_manager.get_categorical_value(AutopilotCategoricalInput::POINT_OF_SAIL);
        auto new_point_of_sail = static_cast<PointOfSail>(pos_val);

        if (current_point_of_sail != PointOfSail::UPWIND && new_point_of_sail == PointOfSail::UPWIND)
            state_machine.set_state_machine(config->upwind);

        if (current_point_of_sail != PointOfSail::DOWNWIND && new_point_of_sail == PointOfSail::DOWNWIND)
            state_machine.set_state_machine(config->downwind);

        current_point_of_sail = new_point_of_sail;
    }

    auto err = state_machine.tick();

    if (err == AutopilotResult::RUNTIME_EXTERNAL_TRANSITION)
    {
        auto next_state_machine = state_machine.get_external_target().value_or(0);

        current_point_of_sail = PointOfSail::UNKNOWN;
        auto_mode = next_state_machine == 0;

        if (!auto_mode)
        {
            if (next_state_machine > config->maneuvers.size())
                return AutopilotResult::RUNTIME_MANEUVER_ID_OUT_OF_BOUNDS;

            auto &&maneuver = config->maneuvers[next_state_machine - 1];
            state_machine.set_state_machine(maneuver);
        }

        err = AutopilotResult::AUTOPILOT_OK;
    }

    return err;
}
