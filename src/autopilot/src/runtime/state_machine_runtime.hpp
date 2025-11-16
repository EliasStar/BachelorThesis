#pragma once

#include <memory>
#include <optional>

#include "autopilot_result.hpp"
#include "config/state_machine_definition.hpp"
#include "external/input_manager.hpp"
#include "external/output_manager.hpp"

using namespace std;

class StateMachineRuntime
{
public:
    StateMachineRuntime(InputManager &input_manager, OutputManager &output_manager);

    void init_averages(const vector<AverageDefinition> &averages);
    void set_state_machine(const StateMachineDefinition &state_machine);

    optional<StateMachineId> get_external_target();

    AutopilotResult tick();

private:
    InputManager &input_manager;
    OutputManager &output_manager;

    vector<unique_ptr<AverageSource>> averages;

    const vector<StateDefinition> *states;
    const vector<TransitionDefinition> *transitions;

    const StateDefinition *current_state;

    optional<StateMachineId> external_target;

    AutopilotResult eval_condition(const ConditionDefinition &condition, bool &result);
    AutopilotResult do_transition(const TransitionDefinition &transition);
};
