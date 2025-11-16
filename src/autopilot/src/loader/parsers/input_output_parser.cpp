#include "input_output_parser.hpp"

#include <string>
#include <unordered_map>

#include "loader/utils/cbor_extensions.hpp"

using namespace std;

static const unordered_map<string, AutopilotCategoricalInput> STRING_TO_CATEGORICAL_INPUT = {
    {"point_of_sail", AutopilotCategoricalInput::POINT_OF_SAIL},

    {"windward_side", AutopilotCategoricalInput::WINDWARD_SIDE},
    {"leeward_side", AutopilotCategoricalInput::LEEWARD_SIDE},

    {"hulls_above_water", AutopilotCategoricalInput::HULLS_ABOVE_WATER},

    {"crew_trigger", AutopilotCategoricalInput::CREW_TRIGGER},
};

static const unordered_map<string, AutopilotNumericalInput> STRING_TO_NUMERICAL_INPUT = {
    {"heading", AutopilotNumericalInput::HEADING},
    {"boat_speed", AutopilotNumericalInput::BOAT_SPEED},

    {"course_over_ground", AutopilotNumericalInput::COURSE_OVER_GROUND},
    {"speed_over_ground", AutopilotNumericalInput::SPEED_OVER_GROUND},

    {"apparent_wind_angle", AutopilotNumericalInput::APPARENT_WIND_ANGLE},
    {"apparent_wind_speed", AutopilotNumericalInput::APPARENT_WIND_SPEED},

    {"true_wind_angle", AutopilotNumericalInput::TRUE_WIND_ANGLE},
    {"true_wind_speed", AutopilotNumericalInput::TRUE_WIND_SPEED},

    {"pitch", AutopilotNumericalInput::PITCH},
    {"roll", AutopilotNumericalInput::ROLL},

    {"mast_angle", AutopilotNumericalInput::MAST_ANGLE},
};

static const unordered_map<string, AutopilotNumericalOutput> STRING_TO_NUMERICAL_OUTPUT = {
    {"foil_rake_windward", AutopilotNumericalOutput::FOIL_RAKE_WINDWARD},
    {"foil_rake_leeward", AutopilotNumericalOutput::FOIL_RAKE_LEEWARD},

    {"rudder_rake_windward", AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD},
    {"rudder_rake_leeward", AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD},
};

template <typename R>
static bool try_convert(const CborValue &value, const unordered_map<string, R> &string_to_result, R &result)
{
    if (!cbor_value_is_text_string(&value))
        return false;

    string str;
    if (cbor_value_get_string(&value, &str) != CborNoError)
        return false;

    auto entry = string_to_result.find(str);
    if (entry == string_to_result.end())
        return false;

    result = entry->second;
    return true;
}

bool InputOutputParser::try_get_categorical_input(AutopilotCategoricalInput &input)
{
    return try_convert(this->cbor_value, STRING_TO_CATEGORICAL_INPUT, input);
}

bool InputOutputParser::try_get_numerical_input(AutopilotNumericalInput &input)
{
    return try_convert(this->cbor_value, STRING_TO_NUMERICAL_INPUT, input);
}

bool InputOutputParser::try_get_numerical_output(AutopilotNumericalOutput &output)
{
    return try_convert(this->cbor_value, STRING_TO_NUMERICAL_OUTPUT, output);
}
