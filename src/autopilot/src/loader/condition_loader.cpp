#include "condition_loader.hpp"

#include "parsers/input_output_parser.hpp"
#include "utils/cbor_extensions.hpp"

static const unordered_map<AutopilotCategoricalInput, CategoricalUnit> CATEGORICAL_INPUT_TO_UNIT = {
    {AutopilotCategoricalInput::POINT_OF_SAIL, Unit::POINT_OF_SAIL},

    {AutopilotCategoricalInput::WINDWARD_SIDE, Unit::BOAT_SIDE},
    {AutopilotCategoricalInput::LEEWARD_SIDE, Unit::BOAT_SIDE},

    {AutopilotCategoricalInput::HULLS_ABOVE_WATER, Unit::HULLS_ABOVE_WATER},
};

static const unordered_map<AutopilotNumericalInput, NumericalUnit> NUMERICAL_INPUT_TO_UNIT = {
    {AutopilotNumericalInput::HEADING, Unit::DEGREE},
    {AutopilotNumericalInput::BOAT_SPEED, Unit::METER_PER_SECOND},

    {AutopilotNumericalInput::COURSE_OVER_GROUND, Unit::DEGREE},
    {AutopilotNumericalInput::SPEED_OVER_GROUND, Unit::METER_PER_SECOND},

    {AutopilotNumericalInput::APPARENT_WIND_ANGLE, Unit::DEGREE},
    {AutopilotNumericalInput::APPARENT_WIND_SPEED, Unit::METER_PER_SECOND},

    {AutopilotNumericalInput::TRUE_WIND_ANGLE, Unit::DEGREE},
    {AutopilotNumericalInput::TRUE_WIND_SPEED, Unit::METER_PER_SECOND},

    {AutopilotNumericalInput::PITCH, Unit::DEGREE},
    {AutopilotNumericalInput::ROLL, Unit::DEGREE},

    {AutopilotNumericalInput::MAST_ANGLE, Unit::DEGREE},
};

ConditionLoader::ConditionLoader(const unordered_map<string, pair<AverageId, AutopilotNumericalInput>> &averages, const vector<string> &crew_triggers)
    : averages(averages),
      crew_triggers(crew_triggers) {}

AutopilotResult ConditionLoader::load_condition(const CborValue &value, ConditionDefinition &condition)
{
    if (cbor_value_is_array(&value))
    {
        condition.type = ConditionType::AND;
        return load_compound_condition_array(value, condition);
    }

    ValueParser value_parser;
    if (cbor_value_is_map(&value))
    {
        if (cbor_value_map_find_value(&value, "is", &value_parser.cbor_value) == CborNoError && value_parser.cbor_value.type != CborInvalidType)
        {
            condition.type = ConditionType::IS;
            return load_categorical_condition(value, value_parser, condition);
        }

        if (cbor_value_map_find_value(&value, "is_not", &value_parser.cbor_value) == CborNoError && value_parser.cbor_value.type != CborInvalidType)
        {
            condition.type = ConditionType::IS_NOT;
            return load_categorical_condition(value, value_parser, condition);
        }

        if (cbor_value_map_find_value(&value, "less_than", &value_parser.cbor_value) == CborNoError && value_parser.cbor_value.type != CborInvalidType)
        {
            condition.type = ConditionType::LESS_THAN;
            return load_numerical_condition(value, value_parser, condition);
        }

        if (cbor_value_map_find_value(&value, "greater_equals", &value_parser.cbor_value) == CborNoError && value_parser.cbor_value.type != CborInvalidType)
        {
            condition.type = ConditionType::GREATER_EQUALS;
            return load_numerical_condition(value, value_parser, condition);
        }

        if (cbor_value_map_find_value(&value, "or", &value_parser.cbor_value) == CborNoError && value_parser.cbor_value.type != CborInvalidType)
        {
            condition.type = ConditionType::OR;
            return load_compound_condition_array(value_parser.cbor_value, condition);
        }

        if (cbor_value_map_find_value(&value, "and", &value_parser.cbor_value) == CborNoError && value_parser.cbor_value.type != CborInvalidType)
        {
            condition.type = ConditionType::AND;
            return load_compound_condition_array(value_parser.cbor_value, condition);
        }

        if (cbor_value_map_find_value(&value, "between", &value_parser.cbor_value) == CborNoError && value_parser.cbor_value.type != CborInvalidType)
            return load_between_condition(value, value_parser, condition);
    }

    return AutopilotResult::LOADER_UNKNOWN_CONDITION_TYPE;
}

AutopilotResult ConditionLoader::load_compound_condition_array(const CborValue &condition_array, ConditionDefinition &condition)
{
    if (!cbor_value_is_array(&condition_array))
        return AutopilotResult::LOADER_MALFORMED_COMPOUND_CONDITION;

    CborValue array_iterator;
    if (cbor_value_enter_container(&condition_array, &array_iterator) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_COMPOUND_CONDITION;

    CompoundConditionData data;
    ConditionDefinition operand;
    while (!cbor_value_at_end(&array_iterator))
    {
        auto err = load_condition(array_iterator, operand);
        if (err != AutopilotResult::AUTOPILOT_OK)
            return err;

        data.operands.push_back(operand);

        if (cbor_value_advance(&array_iterator) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_COMPOUND_CONDITION;
    }

    condition.data = move(data);
    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult ConditionLoader::load_categorical_condition(const CborValue &condition_value, ValueParser &value_parser, ConditionDefinition &condition)
{
    InputOutputParser input_parser;
    if (cbor_value_map_find_value(&condition_value, "input", &input_parser.cbor_value) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_CATEGORICAL_CONDITION;

    if (!cbor_value_is_text_string(&input_parser.cbor_value))
        return AutopilotResult::LOADER_MALFORMED_CATEGORICAL_CONDITION;

    bool is_crew_trigger;
    if (cbor_value_text_string_equals(&input_parser.cbor_value, "crew_trigger", &is_crew_trigger) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_CATEGORICAL_CONDITION;

    CategoricalConditionData data;
    if (is_crew_trigger)
    {
        if (!cbor_value_is_text_string(&value_parser.cbor_value))
            return AutopilotResult::LOADER_MALFORMED_CATEGORICAL_CONDITION;

        string crew_trigger_name;
        if (cbor_value_get_string(&value_parser.cbor_value, &crew_trigger_name) != CborNoError)
            return AutopilotResult::LOADER_MALFORMED_CATEGORICAL_CONDITION;

        auto crew_trigger_result = find(crew_triggers.begin(), crew_triggers.end(), crew_trigger_name);
        if (crew_trigger_result == crew_triggers.end())
            return AutopilotResult::LOADER_UNDEFINED_CREW_TRIGGER;

        data.input = AutopilotCategoricalInput::CREW_TRIGGER;
        data.value = crew_trigger_result - crew_triggers.begin();
    }
    else
    {
        if (!input_parser.try_get_categorical_input(data.input))
            return AutopilotResult::LOADER_UNKNOWN_CATEGORICAL_INPUT;

        auto unit_result = CATEGORICAL_INPUT_TO_UNIT.find(data.input);
        if (unit_result == CATEGORICAL_INPUT_TO_UNIT.end())
            return AutopilotResult::LOADER_UNKNOWN_CATEGORICAL_INPUT;

        if (!value_parser.try_get_categorical_value(unit_result->second, data.value))
            return AutopilotResult::LOADER_UNKNOWN_CATEGORICAL_VALUE;
    }

    condition.data = move(data);
    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult ConditionLoader::load_numerical_condition(const CborValue &condition_value, ValueParser &value_parser, ConditionDefinition &condition)
{
    InputOutputParser input_parser;
    if (cbor_value_map_find_value(&condition_value, "input", &input_parser.cbor_value) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_NUMERICAL_CONDITION;

    if (!cbor_value_is_text_string(&input_parser.cbor_value))
        return AutopilotResult::LOADER_MALFORMED_NUMERICAL_CONDITION;

    string avg_name;
    if (cbor_value_get_string(&input_parser.cbor_value, &avg_name) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_NUMERICAL_CONDITION;

    auto avg_result = averages.find(avg_name);
    if (avg_result != averages.end())
    {
        AverageConditionData avg_data;
        avg_data.average = avg_result->second.first;

        auto unit_result = NUMERICAL_INPUT_TO_UNIT.find(avg_result->second.second);
        if (unit_result == NUMERICAL_INPUT_TO_UNIT.end())
            return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_INPUT;

        if (!value_parser.try_get_numerical_value(unit_result->second, avg_data.value))
            return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_VALUE;

        condition.data = move(avg_data);
        return AutopilotResult::AUTOPILOT_OK;
    }

    NumericalConditionData numerical_data;
    if (!input_parser.try_get_numerical_input(numerical_data.input))
        return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_INPUT;

    auto unit_result = NUMERICAL_INPUT_TO_UNIT.find(numerical_data.input);
    if (unit_result == NUMERICAL_INPUT_TO_UNIT.end())
        return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_INPUT;

    if (!value_parser.try_get_numerical_value(unit_result->second, numerical_data.value))
        return AutopilotResult::LOADER_UNKNOWN_NUMERICAL_VALUE;

    condition.data = move(numerical_data);
    return AutopilotResult::AUTOPILOT_OK;
}

AutopilotResult ConditionLoader::load_between_condition(const CborValue &condition_value, ValueParser &value_parser, ConditionDefinition &condition)
{
    if (!cbor_value_is_array(&value_parser.cbor_value))
        return AutopilotResult::LOADER_MALFORMED_BETWEEN_CONDITION;

    ValueParser element_parser;
    if (cbor_value_enter_container(&value_parser.cbor_value, &element_parser.cbor_value) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_BETWEEN_CONDITION;

    ConditionDefinition lower_bound;
    lower_bound.type = ConditionType::GREATER_EQUALS;
    auto err = load_numerical_condition(condition_value, element_parser, lower_bound);
    if (err != AutopilotResult::AUTOPILOT_OK)
        return err;

    if (cbor_value_advance(&element_parser.cbor_value) != CborNoError)
        return AutopilotResult::LOADER_MALFORMED_BETWEEN_CONDITION;

    ConditionDefinition upper_bound;
    upper_bound.type = ConditionType::LESS_THAN;
    err = load_numerical_condition(condition_value, element_parser, upper_bound);
    if (err != AutopilotResult::AUTOPILOT_OK)
        return err;

    condition.type = ConditionType::AND;
    condition.data = CompoundConditionData{{lower_bound, upper_bound}};
    return AutopilotResult::AUTOPILOT_OK;
}
