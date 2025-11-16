#pragma once

#include <memory>

#include "config/autopilot_input.hpp"
#include "config/average_definition.hpp"
#include "average_source.hpp"

class InputManager
{
public:
    virtual ~InputManager() = default;

    virtual uint32_t get_categorical_value(AutopilotCategoricalInput input) = 0;
    virtual float get_numerical_value(AutopilotNumericalInput input) = 0;

    virtual unique_ptr<AverageSource> get_average_source(const AverageDefinition &average) = 0;
};
