#include "state_machine_loader.hpp"

#include "parsers/input_output_parser.hpp"
#include "parsers/value_parser.hpp"
#include "utils/cbor_extensions.hpp"

static const unordered_map<AutopilotNumericalOutput, NumericalUnit> NUMERICAL_OUTPUT_TO_UNIT = {
    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, Unit::DEGREE},
    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, Unit::DEGREE},

    {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, Unit::DEGREE},
    {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, Unit::DEGREE},
};

StateMachineLoader::StateMachineLoader(ConditionLoader &condition_loader)
    : condition_loader(condition_loader) {}

AutopilotResult StateMachineLoader::load_state_machine(const CborValue &value)
{
    reset();

    // 1. PARSE
    states.emplace_back();
    initial_layer.state_ids.push_back(0);

    auto &&sub_layer = initial_layer.sub_layers.emplace_back();
    sub_layer.parent_state = 0;

    auto err = load_states(value, sub_layer);
    if (err != AutopilotResult::AUTOPILOT_OK)
        return err;

    // 2. FLATTEN
    return flatten_layer(initial_layer);
}

AutopilotResult StateMachineLoader::insert_external_transitions(const unordered_map<string, StateMachineId> &external_name_to_id)
{
    // resolve the target names in the fixup list
    for (auto &&fixup : external_transition_fixups)
    {
        auto id_result = external_name_to_id.find(fixup.first);
        if (id_result == external_name_to_id.end()) // if the target state isn't in the externals either, the transition is invalid
            return AutopilotResult::LOADER_UNDEFINED_TRANSITION_TARGET;

        // set the target of the actual transitionDefinition in the transitions vec
        transitions[fixup.second].external = true;
        transitions[fixup.second].target_external = id_result->second;
    }

    external_transition_fixups.clear();
    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineLoader::get_state_machine(StateMachineDefinition &state_machine)
{
    if (states.empty())
        return AutopilotResult::LOADER_INVALID_STATE_MACHINE;

    if (!external_transition_fixups.empty())
        return AutopilotResult::LOADER_UNDEFINED_TRANSITION_TARGET;

    state_machine.states = move(states);
    state_machine.transitions = move(transitions);

    reset();
    return AutopilotResult::AUTOPILOT_OK;
}

void StateMachineLoader::reset()
{
    initial_layer = {};
    external_transition_fixups.clear();

    states.clear();
    transitions.clear();
}

AutopilotResult StateMachineLoader::load_states(const CborValue &states_value, LayerNode &layer)
{
    if (cbor_value_is_map(&states_value))
        return load_named_states(states_value, layer);

    if (cbor_value_is_array(&states_value))
        return load_unnamed_states(states_value, layer);

    return AutopilotResult::LOADER_INVALID_STATE_MACHINE;
}

AutopilotResult StateMachineLoader::load_named_states(const CborValue &states_value, LayerNode &layer)
{
    CborValue states_iterator;
    if (cbor_value_enter_container(&states_value, &states_iterator) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_NAMED_STATE;

    layer.type = LayerNode::NAMED;

    CborValue value;
    unordered_map<string, StateId> state_name_to_id;
    TransitionFixupList transition_fixups; // to be populated by load_transitions
    while (!cbor_value_at_end(&states_iterator))
    {
        auto current_state_id = states.size();
        layer.state_ids.push_back(current_state_id);

        // parse name
        string name;
        if (!cbor_value_is_text_string(&states_iterator) ||
            cbor_value_get_string(&states_iterator, &name) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_NAMED_STATE;

        if (cbor_value_advance(&states_iterator) != CborNoError ||
            !cbor_value_is_map(&states_iterator))
            return AutopilotResult::LOADER_MALFORMED_NAMED_STATE;

        // put state name -> id so we can resolve the target names in the fixup list later
        state_name_to_id.insert({move(name), current_state_id});

        // parse state
        auto &&state = states.emplace_back();
        state.outputs = states[layer.parent_state].outputs;

        if (cbor_value_map_find_value(&states_iterator, "outputs", &value) == CborNoError && value.type != CborInvalidType)
        {
            if (!cbor_value_is_array(&value))
                return AutopilotResult::LOADER_MALFORMED_NAMED_STATE;

            auto err = load_outputs(value, state);
            if (err != AutopilotResult::AUTOPILOT_OK)
                return err;
        }

        if (cbor_value_map_find_value(&states_iterator, "transitions", &value) == CborNoError && value.type != CborInvalidType)
        {
            if (!cbor_value_is_array(&value))
                return AutopilotResult::LOADER_MALFORMED_NAMED_STATE;

            auto err = load_transitions(value, state, transition_fixups);
            if (err != AutopilotResult::AUTOPILOT_OK)
                return err;
        }

        if (cbor_value_map_find_value(&states_iterator, "states", &value) == CborNoError && value.type != CborInvalidType)
        {
            auto &&sub_layer = layer.sub_layers.emplace_back();
            sub_layer.parent_state = current_state_id;

            auto err = load_states(value, sub_layer);
            if (err != AutopilotResult::AUTOPILOT_OK)
                return err;
        }

        if (cbor_value_advance(&states_iterator) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_NAMED_STATE;
    }

    // set initial state for flattening
    auto id_result = state_name_to_id.find("@init");
    if (id_result == state_name_to_id.end())
        return AutopilotResult::LOADER_MALFORMED_NAMED_STATE;

    layer.initial_state = id_result->second;

    // resolve the target names in the fixup list
    for (auto &&fixup : transition_fixups)
    {
        auto id_result = state_name_to_id.find(fixup.first);
        if (id_result == state_name_to_id.end())
            // if the target state isn't in the current layer, assume it is external and handle later
            external_transition_fixups.push_back(move(fixup));
        else
            // set the target of the actual transitionDefinition in the transitions vec
            transitions[fixup.second].target = id_result->second;
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineLoader::load_unnamed_states(const CborValue &states_value, LayerNode &layer)
{
    CborValue states_iterator;
    if (cbor_value_enter_container(&states_value, &states_iterator) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_UNNAMED_STATE;

    layer.type = LayerNode::UNNAMED;

    CborValue value;
    while (!cbor_value_at_end(&states_iterator))
    {
        if (!cbor_value_is_map(&states_iterator))
            return AutopilotResult::LOADER_MALFORMED_UNNAMED_STATE;

        auto current_state_id = states.size();
        layer.state_ids.push_back(current_state_id);

        // parse the implicit incoming transition
        layer.when_transitions.push_back(transitions.size()); // save id of our "when" transition
        auto &&transition = transitions.emplace_back();
        transition.target = current_state_id; // make the target of the transition the current unnamed state

        if (cbor_value_map_find_value(&states_iterator, "when", &value) != CborNoError || value.type == CborInvalidType)
            return AutopilotResult::LOADER_MALFORMED_UNNAMED_STATE;

        auto err = condition_loader.load_condition(value, transition.condition);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;

        // parse the state itself
        auto &&state = states.emplace_back(); // populate with transitions to all other unnamed states later
        state.outputs = states[layer.parent_state].outputs;

        if (cbor_value_map_find_value(&states_iterator, "outputs", &value) == CborNoError && value.type != CborInvalidType)
        {
            if (!cbor_value_is_array(&value))
                return AutopilotResult::LOADER_MALFORMED_UNNAMED_STATE;

            auto err = load_outputs(value, state);
            if (err != AutopilotResult::AUTOPILOT_OK)
                return err;
        }

        if (cbor_value_map_find_value(&states_iterator, "transitions", &value) == CborNoError && value.type != CborInvalidType)
        {
            if (!cbor_value_is_array(&value))
                return AutopilotResult::LOADER_MALFORMED_UNNAMED_STATE;

            auto err = load_transitions(value, state, external_transition_fixups);
            if (err != AutopilotResult::AUTOPILOT_OK)
                return err;
        }

        if (cbor_value_map_find_value(&states_iterator, "states", &value) == CborNoError && value.type != CborInvalidType)
        {
            auto &&sub_layer = layer.sub_layers.emplace_back();
            sub_layer.parent_state = current_state_id;

            auto err = load_states(value, sub_layer);
            if (err != AutopilotResult::AUTOPILOT_OK)
                return err;
        }

        if (cbor_value_advance(&states_iterator) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_UNNAMED_STATE;
    }

    for (auto &&state_id : layer.state_ids)
    {
        auto &&external_transitions = states[state_id].transitions; // explicit transitions from unnamed states

        vector<TransitionId> merged_transitions;
        merged_transitions.reserve(external_transitions.size() + layer.when_transitions.size());

        // give each unnamed state a transtion to every other unnamed state
        copy_if(layer.when_transitions.begin(), layer.when_transitions.end(), back_inserter(merged_transitions),
                [this, state_id](TransitionId id)
                { return transitions[id].target != state_id; });

        // insert external transitions after the implicit ones, since "when" conditions have priority
        merged_transitions.insert(merged_transitions.end(), external_transitions.begin(), external_transitions.end());

        states[state_id].transitions = move(merged_transitions);
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineLoader::load_outputs(const CborValue &outputs_value, StateDefinition &state)
{
    CborValue outputs_iterator;
    if (cbor_value_enter_container(&outputs_value, &outputs_iterator) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_OUTPUT;

    InputOutputParser output_parser;
    ValueParser value_parser;

    AutopilotNumericalOutput output;
    float value;
    bool relative;

    while (!cbor_value_at_end(&outputs_iterator))
    {
        if (!cbor_value_is_map(&outputs_iterator))
            return AutopilotResult::LOADER_MALFORMED_OUTPUT;

        if (cbor_value_map_find_value(&outputs_iterator, "output", &output_parser.cbor_value) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_OUTPUT;

        if (!output_parser.try_get_numerical_output(output))
            return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_OUTPUT;

        auto unit_result = NUMERICAL_OUTPUT_TO_UNIT.find(output);
        if (unit_result == NUMERICAL_OUTPUT_TO_UNIT.end())
            return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_OUTPUT;

        if (cbor_value_map_find_value(&outputs_iterator, "value", &value_parser.cbor_value) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_OUTPUT;

        if (!value_parser.try_get_numerical_value(unit_result->second, value))
            return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_VALUE;

        relative = false;
        if (cbor_value_map_find_value(&outputs_iterator, "relative", &value_parser.cbor_value) == CborNoError &&
            value_parser.cbor_value.type != CborInvalidType)
        {
            if (!cbor_value_is_boolean(&value_parser.cbor_value) ||
                cbor_value_get_boolean(&value_parser.cbor_value, &relative) != CborNoError)
                return AutopilotResult::LOADER_MALFORMED_OUTPUT;
        }

        if (relative)
            state.outputs[output] += value;
        else
            state.outputs[output] = value;

        if (cbor_value_advance(&outputs_iterator) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_OUTPUT;
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineLoader::load_transitions(const CborValue &transitions_value, StateDefinition &state, TransitionFixupList &transition_fixups)
{
    CborValue transitions_iterator;
    if (cbor_value_enter_container(&transitions_value, &transitions_iterator) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_TRANSITION;

    CborValue value;
    while (!cbor_value_at_end(&transitions_iterator))
    {
        if (!cbor_value_is_map(&transitions_iterator))
            return AutopilotResult::LOADER_MALFORMED_TRANSITION;

        string target;
        if (cbor_value_map_find_value(&transitions_iterator, "to", &value) != CborNoError ||
            !cbor_value_is_text_string(&value) ||
            cbor_value_get_string(&value, &target) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_TRANSITION;

        transition_fixups.push_back({move(target), transitions.size()}); // add target state name to fixup list
        state.transitions.push_back(transitions.size());
        auto &&transition = transitions.emplace_back(); // create empty transition to be populated with a stateId later

        // get condition
        if (cbor_value_map_find_value(&transitions_iterator, "when", &value) == CborNoError &&
            value.type != CborInvalidType)
        {
            auto err = condition_loader.load_condition(value, transition.condition);
            if (err != AutopilotResult::AUTOPILOT_OK)
                return err;
        }

        if (cbor_value_advance(&transitions_iterator) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_TRANSITION;
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineLoader::flatten_layer(const LayerNode &layer)
{
    if (layer.type == LayerNode::NAMED)
    {
        auto err = flatten_named_layer(layer);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;
    }

    if (layer.type == LayerNode::UNNAMED)
    {
        auto err = flatten_unnamed_layer(layer);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;
    }

    for (auto &&sub_layer : layer.sub_layers)
    {
        auto err = flatten_layer(sub_layer);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineLoader::flatten_named_layer(const LayerNode &layer)
{
    auto &&parent_transitions = states[layer.parent_state].transitions;

    for (auto &&state_id : layer.state_ids)
    {
        // prepend parent state outgoing transitions on all child states
        auto &&child_transitions = states[state_id].transitions;
        child_transitions.insert(child_transitions.begin(), parent_transitions.begin(), parent_transitions.end());
    }

    // add transition from parent state to initial state
    parent_transitions.push_back(transitions.size());
    transitions.push_back({
        .condition = {},
        .external = false,
        .target = layer.initial_state,
    });

    // // make transitions to parent state point to our initial state
    // for (auto &&transition : transitions)
    // {
    //     if (transition.target == layer.parent_state)
    //         transition.target = layer.initial_state;
    // }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult StateMachineLoader::flatten_unnamed_layer(const LayerNode &layer)
{
    auto &&parent_transitions = states[layer.parent_state].transitions;

    for (auto &&state_id : layer.state_ids)
    {
        // prepend parent state outgoing transitions on all child states
        auto &&child_transitions = states[state_id].transitions;
        child_transitions.insert(child_transitions.begin(), parent_transitions.begin(), parent_transitions.end());

        // add transition from each child to parent with inverse of its when
        auto transition_result = find_if(layer.when_transitions.begin(), layer.when_transitions.end(),
                                         [this, state_id](TransitionId id)
                                         { return transitions[id].target == state_id; });

        if (transition_result == layer.when_transitions.end())
            return AutopilotResult::LOADER_INVALID_STATE_MACHINE;

        child_transitions.push_back(transitions.size());
        transitions.push_back({
            .condition = {
                .type = ConditionType::INVERSE,
                .data = CompoundConditionData{{transitions[*transition_result].condition}},
            },
            .external = false,
            .target = layer.parent_state,
        });
    }

    // add transitions from parent state to all child states based on their when conditions
    parent_transitions.insert(parent_transitions.end(), layer.when_transitions.begin(), layer.when_transitions.end());

    return AutopilotResult::AUTOPILOT_OK;
}
