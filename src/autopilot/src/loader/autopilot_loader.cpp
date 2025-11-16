#include "autopilot_loader.hpp"

#include "parsers/input_output_parser.hpp"
#include "parsers/value_parser.hpp"
#include "utils/cbor_extensions.hpp"

using namespace std;

AutopilotResult AutopilotLoader::load_autopilot_config(const CborValue &value, AutopilotConfig &config)
{
    AutopilotResult err;
    CborValue sub_value;
    reset();

    if (!cbor_value_is_map(&value))
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    // parse averages (optional prop)
    if (cbor_value_map_find_value(&value, "averages", &sub_value) == CborNoError && sub_value.type != CborInvalidType)
    {
        err = load_averages(sub_value);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;
    }

    // parse crew triggers (optional prop)
    crew_trigger_names.push_back("none");
    if (cbor_value_map_find_value(&value, "crew_triggers", &sub_value) == CborNoError && sub_value.type != CborInvalidType)
    {
        err = load_crew_triggers(sub_value);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;
    }

    condition_loader = make_unique<ConditionLoader>(average_name_to_id_and_input, crew_trigger_names);

    // parse modes (mandatory prop)
    if (cbor_value_map_find_value(&value, "modes", &sub_value) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    err = load_predefined_modes(sub_value);
    if (err != AutopilotResult::AUTOPILOT_OK)
        return err;

    err = load_maneuvers(sub_value);
    if (err != AutopilotResult::AUTOPILOT_OK)
        return err;

    for (auto &&loader : state_machine_loaders)
    {
        err = loader.insert_external_transitions(state_machine_name_to_id);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;
    }

    config.averages = move(averages);

    err = state_machine_loaders[0].get_state_machine(config.standby);
    if (err != AutopilotResult::AUTOPILOT_OK)
        return err;

    err = state_machine_loaders[1].get_state_machine(config.upwind);
    if (err != AutopilotResult::AUTOPILOT_OK)
        return err;

    err = state_machine_loaders[2].get_state_machine(config.downwind);
    if (err != AutopilotResult::AUTOPILOT_OK)
        return err;

    for (int i = 3; i < state_machine_loaders.size(); i++)
    {
        StateMachineDefinition state_machine;
        err = state_machine_loaders[i].get_state_machine(state_machine);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;

        config.maneuvers.push_back(move(state_machine));
    }

    reset();
    return AutopilotResult::AUTOPILOT_OK;
}

void AutopilotLoader::reset()
{
    state_machine_name_to_id.clear();
    state_machine_loaders.clear();

    condition_loader = nullptr;

    crew_trigger_names.clear();

    average_name_to_id_and_input.clear();
    averages.clear();
}

AutopilotResult AutopilotLoader::load_averages(const CborValue &averages_value)
{

    if (!cbor_value_is_map(&averages_value))
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    CborValue averages_iterator;
    if (cbor_value_enter_container(&averages_value, &averages_iterator) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    InputOutputParser input_parser;
    ValueParser value_parser;

    while (!cbor_value_at_end(&averages_iterator))
    {
        string name;
        if (!cbor_value_is_text_string(&averages_iterator) || cbor_value_get_string(&averages_iterator, &name) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_AVERAGE;

        if (cbor_value_advance(&averages_iterator) != CborNoError || !cbor_value_is_map(&averages_iterator))
            return AutopilotResult::LOADER_MALFORMED_AVERAGE;

        AutopilotNumericalInput input;
        if (cbor_value_map_find_value(&averages_iterator, "input", &input_parser.cbor_value) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_AVERAGE;

        if (!input_parser.try_get_numerical_input(input))
            return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_INPUT;

        float length;
        if (cbor_value_map_find_value(&averages_iterator, "length", &value_parser.cbor_value) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_AVERAGE;

        if (!value_parser.try_get_numerical_value(Unit::SECOND, length))
            return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_VALUE;

        average_name_to_id_and_input.insert({move(name), {averages.size(), input}});
        averages.push_back({input, length});

        if (cbor_value_advance(&averages_iterator) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_AVERAGE;
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult AutopilotLoader::load_crew_triggers(const CborValue &crew_triggers_value)
{
    if (!cbor_value_is_array(&crew_triggers_value))
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    CborValue crew_triggers_iterator;
    if (cbor_value_enter_container(&crew_triggers_value, &crew_triggers_iterator) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    while (!cbor_value_at_end(&crew_triggers_iterator))
    {
        string name;
        if (!cbor_value_is_text_string(&crew_triggers_iterator) || cbor_value_get_string(&crew_triggers_iterator, &name) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_CREW_TRIGGER;

        crew_trigger_names.push_back(move(name));

        if (cbor_value_advance(&crew_triggers_iterator) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_CREW_TRIGGER;
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult AutopilotLoader::load_predefined_modes(const CborValue &modes_value)
{
    if (!cbor_value_is_map(&modes_value))
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    state_machine_name_to_id.insert({"@auto", 0});

    CborValue states_value;
    for (auto &&name : {"standby", "upwind", "downwind"})
    {
        if (cbor_value_map_find_value(&modes_value, name, &states_value) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_CONFIG;

        StateMachineLoader state_machine_loader(*condition_loader);

        auto err = state_machine_loader.load_state_machine(states_value);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;

        state_machine_loaders.push_back(move(state_machine_loader));
    }

    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult AutopilotLoader::load_maneuvers(const CborValue &modes_value)
{

    if (!cbor_value_is_map(&modes_value))
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    CborValue maneuvers_value;
    if (cbor_value_map_find_value(&modes_value, "maneuvers", &maneuvers_value) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    if (maneuvers_value.type == CborInvalidType)
        return AutopilotResult::AUTOPILOT_OK; // no maneuvers

    CborValue maneuver_iterator;
    if (!cbor_value_is_map(&maneuvers_value) || cbor_value_enter_container(&maneuvers_value, &maneuver_iterator) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_CONFIG;

    CborValue states_value;
    while (!cbor_value_at_end(&maneuver_iterator))
    {
        string name;
        if (!cbor_value_is_text_string(&maneuver_iterator) || cbor_value_get_string(&maneuver_iterator, &name) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_MANEUVER;

        if (cbor_value_advance(&maneuver_iterator) != CborNoError || cbor_value_map_find_value(&maneuver_iterator, "states", &states_value) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_MANEUVER;

        StateMachineLoader state_machine_loader(*condition_loader);

        auto err = state_machine_loader.load_state_machine(states_value);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;

        state_machine_name_to_id.insert({"@maneuvers/" + move(name), state_machine_loaders.size() - 2});
        state_machine_loaders.push_back(move(state_machine_loader));

        if (cbor_value_advance(&maneuver_iterator) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_MANEUVER;
    }

    return AutopilotResult::AUTOPILOT_OK;
}
