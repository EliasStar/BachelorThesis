#include "state_machine_runtime.hpp"

StateMachineRuntime::StateMachineRuntime(InputManager &input_manager, OutputManager &output_manager)
    : input_manager(input_manager),
      output_manager(output_manager),
      states(nullptr),
      transitions(nullptr),
      current_state(nullptr) {}

void StateMachineRuntime::init_averages(const vector<AverageDefinition> &average_defs)
{
    averages.clear();
    for (auto &&avg_def : average_defs)
        averages.push_back(input_manager.get_average_source(avg_def));
}

void StateMachineRuntime::set_state_machine(const StateMachineDefinition &state_machine)
{
    states = &state_machine.states;
    transitions = &state_machine.transitions;

    current_state = states->empty() ? nullptr : &states->front();
    external_target = nullopt;
}

optional<StateMachineId> StateMachineRuntime::get_external_target()
{
    return external_target;
}

AutopilotResult StateMachineRuntime::tick()
{
    if (external_target)
        return AutopilotResult::RUNTIME_EXTERNAL_TRANSITION;

    if (states == nullptr || transitions == nullptr || current_state == nullptr)
        return AutopilotResult::RUNTIME_NO_CONFIG;

    for (auto &&transition_id : current_state->transitions)
    {
        if (transition_id >= transitions->size())
            return AutopilotResult::RUNTIME_TRANSITION_ID_OUT_OF_BOUNDS;

        auto &&transition = transitions->at(transition_id);

        bool take_transition = false;
        auto err = eval_condition(transition.condition, take_transition);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;

        if (take_transition)
            return do_transition(transition);
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineRuntime::eval_condition(const ConditionDefinition &condition, bool &result)
{
    switch (condition.type)
    {
    case ConditionType::TRUE:
    {
        result = true;
        break;
    }

    case ConditionType::IS:
    case ConditionType::IS_NOT:
    {
        auto data = get_if<CategoricalConditionData>(&condition.data);
        if (data == nullptr)
            return AutopilotResult::RUNTIME_INVALID_CATEGORICAL_CONDITION_DATA;

        auto value = input_manager.get_categorical_value(data->input);
        result = condition.type == ConditionType::IS
                     ? value == data->value
                     : value != data->value;
        break;
    }

    case ConditionType::LESS_THAN:
    case ConditionType::GREATER_EQUALS:
    {
        float input_value;
        float value;

        if (holds_alternative<NumericalConditionData>(condition.data))
        {
            auto &&data = get<NumericalConditionData>(condition.data);
            input_value = input_manager.get_numerical_value(data.input);
            value = data.value;
        }
        else if (holds_alternative<AverageConditionData>(condition.data))
        {
            auto &&data = get<AverageConditionData>(condition.data);
            if (data.average >= averages.size())
                return AutopilotResult::RUNTIME_AVERAGE_ID_OUT_OF_BOUNDS;

            input_value = averages[data.average]->get_current_average();
            value = data.value;
        }
        else
        {
            return AutopilotResult::RUNTIME_INVALID_NUMERICAL_CONDITION_DATA;
        }

        result = condition.type == ConditionType::LESS_THAN
                     ? input_value < value
                     : input_value >= value;
        break;
    }

    case ConditionType::OR:
    case ConditionType::AND:
    {
        auto data = get_if<CompoundConditionData>(&condition.data);
        if (data == nullptr)
            return AutopilotResult::RUNTIME_INVALID_COMPOUND_CONDITION_DATA;

        result = condition.type == ConditionType::AND; // empty AND == true; empty OR == false;
        for (auto &&operand : data->operands)
        {
            auto err = eval_condition(operand, result);
            if (err != AutopilotResult::AUTOPILOT_OK)
                return err;

            if ((condition.type == ConditionType::OR && result) ||
                (condition.type == ConditionType::AND && !result))
                break;
        }
        break;
    }

    case ConditionType::INVERSE:
    {
        auto data = get_if<CompoundConditionData>(&condition.data);
        if (data == nullptr)
            return AutopilotResult::RUNTIME_INVALID_INVERSE_CONDITION_DATA;

        if (data->operands.size() != 1)
            return AutopilotResult::RUNTIME_INVALID_INVERSE_CONDITION_DATA;

        auto err = eval_condition(data->operands[0], result);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;

        result = !result;
        break;
    }
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineRuntime::do_transition(const TransitionDefinition &transition)
{
    if (transition.external)
    {
        external_target = transition.target_external;
        current_state = nullptr;
        return AutopilotResult::RUNTIME_EXTERNAL_TRANSITION;
    }

    if (transition.target >= states->size())
        return AutopilotResult::RUNTIME_STATE_ID_OUT_OF_BOUNDS;

    auto &&target_state = states->at(transition.target);

    for (auto &&output : target_state.outputs)
        output_manager.set_numerical_output(output.first, output.second);

    current_state = &target_state;
    return AutopilotResult::AUTOPILOT_OK;
}
