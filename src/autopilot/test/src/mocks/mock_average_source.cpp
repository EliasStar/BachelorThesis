#include "mock_average_source.hpp"

MockAverageSource::MockAverageSource(InputManager &input_manager, AutopilotNumericalInput input)
    : input_manager(input_manager),
      input(input) {}

float MockAverageSource::get_current_average()
{
    return input_manager.get_numerical_value(input);
}
