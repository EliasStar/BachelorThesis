#pragma once

#include <variant>

#include "autopilot_input.hpp"
#include "average_definition.hpp"

using namespace std;

struct ConditionDefinition;

enum struct ConditionType : uint8_t
{
    TRUE = 0, // default value

    IS,
    IS_NOT,

    LESS_THAN,
    GREATER_EQUALS,

    OR,
    AND,

    INVERSE,
};

struct CategoricalConditionData
{
    AutopilotCategoricalInput input;
    uint32_t value;

    bool operator==(const CategoricalConditionData &other) const = default;
};

struct NumericalConditionData
{
    AutopilotNumericalInput input;
    float value;

    bool operator==(const NumericalConditionData &other) const = default;
};

struct AverageConditionData
{
    AverageId average;
    float value;

    bool operator==(const AverageConditionData &other) const = default;
};

struct CompoundConditionData
{
    vector<ConditionDefinition> operands;

    bool operator==(const CompoundConditionData &other) const = default;
};

struct ConditionDefinition
{
    ConditionType type;
    variant<CategoricalConditionData,
            NumericalConditionData,
            AverageConditionData,
            CompoundConditionData>
        data;

    bool operator==(const ConditionDefinition &other) const = default;
};
