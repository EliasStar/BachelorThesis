#include "test_conditions.hpp"

#include <unity.h>
#include <loader/condition_loader.hpp>
#include <config/units/point_of_sail.hpp>

extern const uint8_t conditions_cbor_start[] asm("_binary_conditions_cbor_start");
extern const uint8_t conditions_cbor_end[] asm("_binary_conditions_cbor_end");
static const size_t conditions_cbor_size = conditions_cbor_end - conditions_cbor_start;

static const unordered_map<string, pair<AverageId, AutopilotNumericalInput>> averages = {
    {"heading_avg", {0, AutopilotNumericalInput::HEADING}},
};
static const vector<string> crew_triggers;

static CborParser parser;
static CborValue root;
static ConditionLoader loader(averages, crew_triggers);

void loader_conditions_setup()
{
    if (cbor_parser_init(conditions_cbor_start, conditions_cbor_size, 0, &parser, &root) != CborNoError)
        TEST_FAIL_MESSAGE("failed to init cbor parser");
}

TEST_CASE("is condition", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::IS,
        .data = CategoricalConditionData{
            .input = AutopilotCategoricalInput::POINT_OF_SAIL,
            .value = static_cast<uint8_t>(PointOfSail::UPWIND),
        },
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "is", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("is_not condition", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::IS_NOT,
        .data = CategoricalConditionData{
            .input = AutopilotCategoricalInput::POINT_OF_SAIL,
            .value = static_cast<uint8_t>(PointOfSail::UPWIND),
        },
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "is_not", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("less_than condition", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::LESS_THAN,
        .data = NumericalConditionData{
            .input = AutopilotNumericalInput::HEADING,
            .value = 180,
        },
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "less_than", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("less_than condition using average", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::LESS_THAN,
        .data = AverageConditionData{
            .average = 0,
            .value = 180,
        },
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "less_than_avg", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("greater_equals condition", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::GREATER_EQUALS,
        .data = NumericalConditionData{
            .input = AutopilotNumericalInput::HEADING,
            .value = 180,
        },
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "greater_equals", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("greater_equals condition using average", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::GREATER_EQUALS,
        .data = AverageConditionData{
            .average = 0,
            .value = 180,
        },
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "greater_equals_avg", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("between condition", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::AND,
        .data = CompoundConditionData{
            .operands = {
                ConditionDefinition{ConditionType::GREATER_EQUALS, NumericalConditionData{AutopilotNumericalInput::HEADING, 90}},
                ConditionDefinition{ConditionType::LESS_THAN, NumericalConditionData{AutopilotNumericalInput::HEADING, 270}},
            }},
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "between", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("between condition using average", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::AND,
        .data = CompoundConditionData{
            .operands = {
                ConditionDefinition{ConditionType::GREATER_EQUALS, AverageConditionData{0, 90}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 270}},
            }},
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "between_avg", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("and condition with two operands", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::AND,
        .data = CompoundConditionData{
            .operands = {
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
            }},
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "and", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("and condition with five operands", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::AND,
        .data = CompoundConditionData{
            .operands = {
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
            }},
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "and_more", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("or condition with two operands", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::OR,
        .data = CompoundConditionData{
            .operands = {
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
            }},
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "or", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("or condition with five operands", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::OR,
        .data = CompoundConditionData{
            .operands = {
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
            }},
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "or_more", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("implicit and condition with two operands", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::AND,
        .data = CompoundConditionData{
            .operands = {
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
            }},
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "implicit_and", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("implicit and condition with five operands", "[condition loader]")
{
    ConditionDefinition expected = {
        .type = ConditionType::AND,
        .data = CompoundConditionData{
            .operands = {
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
                ConditionDefinition{ConditionType::LESS_THAN, AverageConditionData{0, 180}},
            }},
    };

    CborValue condition_value;
    if (cbor_value_map_find_value(&root, "implicit_and_more", &condition_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ConditionDefinition actual;
    AutopilotResult result = loader.load_condition(condition_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}
