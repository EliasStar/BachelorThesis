#pragma once

#include <unordered_map>
#include <vector>

#include "autopilot_output.hpp"
#include "condition_definition.hpp"

using namespace std;

struct StateDefinition;
struct TransitionDefinition;
struct StateMachineDefinition;

using StateId = vector<StateDefinition>::size_type;
using TransitionId = vector<TransitionDefinition>::size_type;
using StateMachineId = vector<StateMachineDefinition>::size_type;

struct StateDefinition
{
    vector<TransitionId> transitions;
    unordered_map<AutopilotNumericalOutput, float> outputs;

    bool operator==(const StateDefinition &other) const = default;
};

struct TransitionDefinition
{
    ConditionDefinition condition;
    bool external;
    union
    {
        StateId target;
        StateMachineId target_external;
    };

    bool operator==(const TransitionDefinition &other) const
    {
        if (external != other.external)
            return false;

        if (!external && target != other.target)
            return false;

        if (external && target_external != other.target_external)
            return false;

        return condition == other.condition;
    }
};

struct StateMachineDefinition
{
    vector<StateDefinition> states;
    vector<TransitionDefinition> transitions;

    bool operator==(const StateMachineDefinition &other) const = default;
};
