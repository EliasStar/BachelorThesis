#include "mock_input_manager.hpp"

#include <unity.h>
#include <esp_log.h>

#include "mock_average_source.hpp"

static const char *TAG = "INPUT";

static const unordered_map<AutopilotCategoricalInput, const char *> CATEGORICAL_INPUT_NAMES = {
    {AutopilotCategoricalInput::POINT_OF_SAIL, "POINT_OF_SAIL"},
    {AutopilotCategoricalInput::WINDWARD_SIDE, "WINDWARD_SIDE"},
    {AutopilotCategoricalInput::LEEWARD_SIDE, "LEEWARD_SIDE"},
    {AutopilotCategoricalInput::HULLS_ABOVE_WATER, "HULLS_ABOVE_WATER"},
    {AutopilotCategoricalInput::CREW_TRIGGER, "CREW_TRIGGER"},
};

static const unordered_map<AutopilotNumericalInput, const char *> NUMERICAL_INPUT_NAMES = {
    {AutopilotNumericalInput::HEADING, "HEADING"},
    {AutopilotNumericalInput::BOAT_SPEED, "BOAT_SPEED"},
    {AutopilotNumericalInput::COURSE_OVER_GROUND, "COURSE_OVER_GROUND"},
    {AutopilotNumericalInput::SPEED_OVER_GROUND, "SPEED_OVER_GROUND"},
    {AutopilotNumericalInput::APPARENT_WIND_ANGLE, "APPARENT_WIND_ANGLE"},
    {AutopilotNumericalInput::APPARENT_WIND_SPEED, "APPARENT_WIND_SPEED"},
    {AutopilotNumericalInput::TRUE_WIND_ANGLE, "TRUE_WIND_ANGLE"},
    {AutopilotNumericalInput::TRUE_WIND_SPEED, "TRUE_WIND_SPEED"},
    {AutopilotNumericalInput::PITCH, "PITCH"},
    {AutopilotNumericalInput::ROLL, "ROLL"},
    {AutopilotNumericalInput::MAST_ANGLE, "MAST_ANGLE"},
};

void MockInputManager::reset()
{
    categorical_inputs.clear();
    numerical_inputs.clear();

    ticks = 0;
}

void MockInputManager::tick_and_print_inputs()
{
    ticks++;
    ESP_LOGI(TAG, "Tick %d {", ticks);

    if (categorical_inputs.empty() && numerical_inputs.empty())
    {
        ESP_LOGI(TAG, "    No Inputs");
        ESP_LOGI(TAG, "}\n");
        return;
    }

    for (const auto &[input, value] : categorical_inputs)
    {
        if (ticks > value.size())
            continue;

        auto name_it = CATEGORICAL_INPUT_NAMES.find(input);
        const char *input_name = (name_it != CATEGORICAL_INPUT_NAMES.end()) ? name_it->second : "UNKNOWN_INPUT";
        ESP_LOGI(TAG, "    %s = %u", input_name, value[ticks - 1]);
    }

    for (const auto &[input, value] : numerical_inputs)
    {
        if (ticks >= value.size())
            continue;

        auto name_it = NUMERICAL_INPUT_NAMES.find(input);
        const char *input_name = (name_it != NUMERICAL_INPUT_NAMES.end()) ? name_it->second : "UNKNOWN_INPUT";
        ESP_LOGI(TAG, "    %s = %.3f", input_name, value[ticks - 1]);
    }

    ESP_LOGI(TAG, "}\n");
}

void MockInputManager::set_numerical_input(AutopilotNumericalInput input, const vector<float> &values)
{
    numerical_inputs[input] = values;
}

void MockInputManager::set_categorical_input(AutopilotCategoricalInput input, const vector<uint32_t> &values)
{
    this->categorical_inputs[input] = values;
}

uint32_t MockInputManager::MockInputManager::get_categorical_value(AutopilotCategoricalInput input)
{
    auto it = categorical_inputs.find(input);
    if (it != categorical_inputs.end() && ticks <= it->second.size())
        return it->second[this->ticks - 1];

    ESP_LOGE(TAG, "insufficient categorical values in mock");
    TEST_FAIL();
    return 0;
}

float MockInputManager::get_numerical_value(AutopilotNumericalInput input)
{
    auto it = numerical_inputs.find(input);
    if (it != numerical_inputs.end() && ticks <= it->second.size())
        return it->second[ticks - 1];

    ESP_LOGE(TAG, "insufficient numerical values in mock");
    TEST_FAIL();
    return 0;
}

unique_ptr<AverageSource> MockInputManager::get_average_source(const AverageDefinition &average)
{
    return make_unique<MockAverageSource>(*this, average.input);
}
