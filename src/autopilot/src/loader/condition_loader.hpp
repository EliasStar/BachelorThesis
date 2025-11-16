#pragma once

#include <unordered_map>
#include <string>

#include <cbor.h>

#include "autopilot_result.hpp"
#include "config/average_definition.hpp"
#include "config/condition_definition.hpp"
#include "parsers/value_parser.hpp"

class ConditionLoader
{
public:
    ConditionLoader(const unordered_map<string, pair<AverageId, AutopilotNumericalInput>> &averages, const vector<string> &crew_triggers);

    /**
     * Recursively loads a transition condition from a cborValue containing a (possibly nested) condition.
     * The condition is loaded into the condition reference parameter.
     */
    AutopilotResult load_condition(const CborValue &value, ConditionDefinition &condition);

private:
    /**
     * Average names mapped to their AverageId and (numerical) input type.
     * These are used to resolve any inputs in conditions that use averages.
     */
    const unordered_map<string, pair<AverageId, AutopilotNumericalInput>> &averages;

    /**
     * Crew trigger names, used to resolve the value for the crew_trigger input.
     */
    const vector<string> &crew_triggers;

    /**
     * loads compound conditions that use AND or OR connectives.
     * Expects the ConditionType to be set in the condition parameter in advance,
     * as it only changes the condition data (sub-conditions) and not the type.
     */
    AutopilotResult load_compound_condition_array(const CborValue &condition_array, ConditionDefinition &condition);

    // loads a condition that uses categorical input types
    AutopilotResult load_categorical_condition(const CborValue &condition_value, ValueParser &value_parser, ConditionDefinition &condition);

    // loads a condition that uses numerical input types
    AutopilotResult load_numerical_condition(const CborValue &condition_value, ValueParser &value_parser, ConditionDefinition &condition);

    /**
     * Loads a between condition, which must use numerical input types.
     * The condition is converted into an AND condition.
     *
     * example: "between": [a, b]
     * is effectively converted to: "and": [GREATER_EQUALS a, LESS_THAN b]
     */
    AutopilotResult load_between_condition(const CborValue &condition_value, ValueParser &value_parser, ConditionDefinition &condition);
};
