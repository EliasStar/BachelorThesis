#pragma once

#include <vector>

#include "average_definition.hpp"
#include "state_machine_definition.hpp"

using namespace std;

struct AutopilotConfig
{
    vector<AverageDefinition> averages;

    StateMachineDefinition standby;
    StateMachineDefinition upwind;
    StateMachineDefinition downwind;
    vector<StateMachineDefinition> maneuvers;

    bool operator==(const AutopilotConfig &other) const = default;
};
