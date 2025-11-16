#include "mock_output_manager.hpp"

#include <esp_log.h>

static const char *TAG = "OUTPUT";

static const unordered_map<AutopilotNumericalOutput, const char *> OUTPUT_NAMES = {
    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, "FOIL_RAKE_WINDWARD"},
    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, "FOIL_RAKE_LEEWARD"},
    {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, "RUDDER_RAKE_WINDWARD"},
    {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, "RUDDER_RAKE_LEEWARD"},
};

void MockOutputManager::reset()
{
    outputs.clear();

    ticks = 0;
}

void MockOutputManager::tick_and_print_outputs()
{
    ticks++;
    ESP_LOGI(TAG, "Tick %d {", ticks);

    if (outputs.empty())
    {
        ESP_LOGI(TAG, "    No Outputs");
        ESP_LOGI(TAG, "}\n");
        return;
    }

    for (const auto &[output, value] : outputs)
    {
        auto name_it = OUTPUT_NAMES.find(output);
        const char *output_name = (name_it != OUTPUT_NAMES.end()) ? name_it->second : "UNKNOWN_OUTPUT";
        ESP_LOGI(TAG, "    %s = %.3f", output_name, value);
    }

    ESP_LOGI(TAG, "}\n");
}

void MockOutputManager::set_numerical_output(AutopilotNumericalOutput output, float value)
{
    outputs[output] = value;
}
