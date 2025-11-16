#pragma once

#include <vector>

#include "autopilot_input.hpp"

using namespace std;

struct AverageDefinition
{
    AutopilotNumericalInput input;
    float length;

    bool operator==(const AverageDefinition &other) const = default;
};

using AverageId = vector<AverageDefinition>::size_type;
