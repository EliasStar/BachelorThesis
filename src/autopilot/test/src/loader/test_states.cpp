#include "test_states.hpp"

#include <unity.h>
#include <loader/state_machine_loader.hpp>
#include <config/units/point_of_sail.hpp>

extern const uint8_t states_cbor_start[] asm("_binary_states_cbor_start");
extern const uint8_t states_cbor_end[] asm("_binary_states_cbor_end");
static const size_t states_cbor_size = states_cbor_end - states_cbor_start;

static const unordered_map<string, pair<AverageId, AutopilotNumericalInput>> averages;
static const vector<string> crew_triggers;
static ConditionLoader condition_loader(averages, crew_triggers);

static CborParser parser;
static CborValue root;
static StateMachineLoader loader(condition_loader);

void loader_states_setup()
{
    if (cbor_parser_init(states_cbor_start, states_cbor_size, 0, &parser, &root) != CborNoError)
        TEST_FAIL_MESSAGE("failed to init cbor parser");
}

TEST_CASE("named states", "[state machine loader]")
{
    StateMachineDefinition expected = {
        .states = {
            {
                .transitions = {6},
                .outputs = {},
            },
            {
                .transitions = {0, 1},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
                    {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 0},
                    {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 0},
                },
            },
            {
                .transitions = {2},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                },
            },
            {
                .transitions = {3, 4, 5},
                .outputs = {},
            },
            {
                .transitions = {},
                .outputs = {
                    {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, -1},
                    {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, -1},
                },
            },
        },
        .transitions = {
            {
                .condition = {
                    ConditionType::IS,
                    CategoricalConditionData{
                        AutopilotCategoricalInput::POINT_OF_SAIL,
                        static_cast<uint8_t>(PointOfSail::UPWIND),
                    },
                },
                .external = false,
                .target = 2,
            },
            {
                .condition = {
                    ConditionType::IS,
                    CategoricalConditionData{
                        AutopilotCategoricalInput::POINT_OF_SAIL,
                        static_cast<uint8_t>(PointOfSail::DOWNWIND),
                    },
                },
                .external = false,
                .target = 3,
            },
            {
                .condition = {
                    ConditionType::IS,
                    CategoricalConditionData{
                        AutopilotCategoricalInput::POINT_OF_SAIL,
                        static_cast<uint8_t>(PointOfSail::DOWNWIND),
                    },
                },
                .external = false,
                .target = 3,
            },
            {
                .condition = {
                    ConditionType::IS,
                    CategoricalConditionData{
                        AutopilotCategoricalInput::POINT_OF_SAIL,
                        static_cast<uint8_t>(PointOfSail::UPWIND),
                    },
                },
                .external = false,
                .target = 2,
            },
            {
                .condition = {
                    ConditionType::GREATER_EQUALS,
                    NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                },
                .external = false,
                .target = 4,
            },
            {
                .condition = {},
                .external = false,
                .target = 1,
            },
            {
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    CborValue states_value;
    if (cbor_value_map_find_value(&root, "named_states", &states_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    StateMachineDefinition actual;
    TEST_ASSERT(loader.load_state_machine(states_value) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(loader.get_state_machine(actual) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("unnamed states", "[state machine loader]")
{
    StateMachineDefinition expected = {
        .states = {
            {
                .transitions = {0, 1, 2},
                .outputs = {},
            },
            {
                .transitions = {1, 2, 3},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, -1},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, -1},
                    {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, -1},
                    {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, -1},
                },
            },
            {
                .transitions = {0, 2, 4},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                },
            },
            {
                .transitions = {0, 1, 5},
                .outputs = {
                    {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1},
                    {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1},
                },
            },
        },
        .transitions = {
            {
                .condition = {
                    ConditionType::GREATER_EQUALS,
                    NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                },
                .external = false,
                .target = 1,
            },
            {
                .condition = {
                    ConditionType::IS,
                    CategoricalConditionData{
                        AutopilotCategoricalInput::POINT_OF_SAIL,
                        static_cast<uint8_t>(PointOfSail::UPWIND),
                    },
                },
                .external = false,
                .target = 2,
            },
            {
                .condition = {
                    ConditionType::IS,
                    CategoricalConditionData{
                        AutopilotCategoricalInput::POINT_OF_SAIL,
                        static_cast<uint8_t>(PointOfSail::DOWNWIND),
                    },
                },
                .external = false,
                .target = 3,
            },
            {
                .condition = {
                    ConditionType::INVERSE,
                    CompoundConditionData{{
                        {
                            ConditionType::GREATER_EQUALS,
                            NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                        },
                    }},
                },
                .external = false,
                .target = 0,
            },
            {
                .condition = {
                    ConditionType::INVERSE,
                    CompoundConditionData{{
                        {
                            ConditionType::IS,
                            CategoricalConditionData{
                                AutopilotCategoricalInput::POINT_OF_SAIL,
                                static_cast<uint8_t>(PointOfSail::UPWIND),
                            },
                        },
                    }},
                },
                .external = false,
                .target = 0,
            },
            {
                .condition = {
                    ConditionType::INVERSE,
                    CompoundConditionData{{
                        {
                            ConditionType::IS,
                            CategoricalConditionData{
                                AutopilotCategoricalInput::POINT_OF_SAIL,
                                static_cast<uint8_t>(PointOfSail::DOWNWIND),
                            },
                        },
                    }},
                },
                .external = false,
                .target = 0,
            },
        },
    };

    CborValue states_value;
    if (cbor_value_map_find_value(&root, "unnamed_states", &states_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    StateMachineDefinition actual;
    TEST_ASSERT(loader.load_state_machine(states_value) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(loader.get_state_machine(actual) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("named substates", "[state machine loader]")
{
    StateMachineDefinition expected = {
        .states = {
            {
                // 0
                .transitions = {6},
                .outputs = {},
            },
            {
                // 1 @init
                .transitions = {0},
                .outputs = {},
            },
            {
                // 2 s1
                .transitions = {1, 7},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                },
            },
            {
                // 3 s1.@init
                .transitions = {1, 2},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                },
            },
            {
                // 4 s1.s1
                .transitions = {1, 3},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 3},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2},
                },
            },
            {
                // 5 s1.s2
                .transitions = {1, 4},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                    {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 2},
                    {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 2},
                },
            },
            {
                // 6 s2
                .transitions = {5},
                .outputs = {},
            },
        },
        .transitions = {
            {
                // 0 @init -> s1
                .condition = {},
                .external = false,
                .target = 2,
            },
            {
                // 1 s1 -> s2
                .condition = {},
                .external = false,
                .target = 6,
            },
            {
                // 2 s1.@init -> s1.s1
                .condition = {},
                .external = false,
                .target = 4,
            },
            {
                // 3 s1.s1 -> s1.s2
                .condition = {},
                .external = false,
                .target = 5,
            },
            {
                // 4 s1.s2 -> s1.@init
                .condition = {},
                .external = false,
                .target = 3,
            },
            {
                // 5 s2 -> @init
                .condition = {},
                .external = false,
                .target = 1,
            },
            {
                // 6 0 -> @init
                .condition = {},
                .external = false,
                .target = 1,
            },
            {
                // 7 s1 -> s1.@init
                .condition = {},
                .external = false,
                .target = 3,
            },
        },
    };

    CborValue states_value;
    if (cbor_value_map_find_value(&root, "named_substates", &states_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    StateMachineDefinition actual;
    TEST_ASSERT(loader.load_state_machine(states_value) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(loader.get_state_machine(actual) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("unnamed substates", "[state machine loader]")
{
    StateMachineDefinition expected = {
        .states = {
            {
                // 0
                .transitions = {5},
                .outputs = {},
            },
            {
                // 1 @init
                .transitions = {0},
                .outputs = {},
            },
            {
                // 2 s1
                .transitions = {1, 2, 3},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                },
            },
            {
                // 3 s1.0
                .transitions = {1, 3, 6},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 3},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2},
                },
            },
            {
                // 4 s1.1
                .transitions = {1, 2, 7},
                .outputs = {
                    {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                    {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                    {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 2},
                    {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 2},
                },
            },
            {
                // 5 s2
                .transitions = {4},
                .outputs = {},
            },
        },
        .transitions = {
            {
                // 0 @init -> s1
                .condition = {},
                .external = false,
                .target = 2,
            },
            {
                // 1 s1 -> s2
                .condition = {},
                .external = false,
                .target = 5,
            },
            {
                // 2 -> s1.0
                .condition = {
                    ConditionType::LESS_THAN,
                    NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                },
                .external = false,
                .target = 3,
            },
            {
                // 3 -> s1.1
                .condition = {
                    ConditionType::GREATER_EQUALS,
                    NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                },
                .external = false,
                .target = 4,
            },
            {
                // 4 s2 -> @init
                .condition = {},
                .external = false,
                .target = 1,
            },
            {
                // 5 0 -> @init
                .condition = {},
                .external = false,
                .target = 1,
            },
            {
                // 6 s1.0 -> s1
                .condition = {
                    ConditionType::INVERSE,
                    CompoundConditionData{{
                        {
                            ConditionType::LESS_THAN,
                            NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                        },
                    }},
                },
                .external = false,
                .target = 2,
            },
            {
                // 7 s1.1 -> s1
                .condition = {
                    ConditionType::INVERSE,
                    CompoundConditionData{{
                        {
                            ConditionType::GREATER_EQUALS,
                            NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                        },
                    }},
                },
                .external = false,
                .target = 2,
            },
        },
    };

    CborValue states_value;
    if (cbor_value_map_find_value(&root, "unnamed_substates", &states_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    StateMachineDefinition actual;
    TEST_ASSERT(loader.load_state_machine(states_value) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(loader.get_state_machine(actual) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("external transition", "[state machine loader]")
{
    StateMachineDefinition expected = {
        .states = {
            {
                // 0
                .transitions = {3},
                .outputs = {},
            },
            {
                // 1 @init
                .transitions = {0},
                .outputs = {},
            },
            {
                // 2 s1
                .transitions = {1, 2},
                .outputs = {},
            },
        },
        .transitions = {
            {
                // 0 @init -> s1
                .condition = {
                    ConditionType::IS,
                    CategoricalConditionData{
                        AutopilotCategoricalInput::POINT_OF_SAIL,
                        static_cast<uint8_t>(PointOfSail::UPWIND),
                    },
                },
                .external = false,
                .target = 2,
            },
            {
                // 1 s1 -> @maneuvers/test
                .condition = {
                    ConditionType::IS,
                    CategoricalConditionData{
                        AutopilotCategoricalInput::POINT_OF_SAIL,
                        static_cast<uint8_t>(PointOfSail::UPWIND),
                    },
                },
                .external = true,
                .target_external = 0,
            },
            {
                // 2 s1 -> @init
                .condition = {},
                .external = false,
                .target = 1,
            },
            {
                // 3 0 -> @init
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    unordered_map<string, StateMachineId> external_targets = {
        {"@maneuvers/test", 0},
    };

    CborValue states_value;
    if (cbor_value_map_find_value(&root, "external_transition", &states_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    StateMachineDefinition actual;
    TEST_ASSERT(loader.load_state_machine(states_value) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(loader.insert_external_transitions(external_targets) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(loader.get_state_machine(actual) == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}
