#pragma once

#include "config/autopilot_output.hpp"

// implemented in flytecomputer
// converts the wind-side outputs to boat-side outputs
// sends outputs to the stabilizer (or implements it itself)
// sends outputs to the motor controller
class OutputManager
{
public:
    virtual ~OutputManager() = default;

    virtual void set_numerical_output(AutopilotNumericalOutput output, float value) = 0;
};
