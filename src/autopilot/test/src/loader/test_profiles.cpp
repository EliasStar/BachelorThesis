#include "test_profiles.hpp"

#include <unity.h>
#include <loader/autopilot_loader.hpp>
#include <config/units/point_of_sail.hpp>

extern const uint8_t profiles_cbor_start[] asm("_binary_profiles_cbor_start");
extern const uint8_t profiles_cbor_end[] asm("_binary_profiles_cbor_end");
static const size_t profiles_cbor_size = profiles_cbor_end - profiles_cbor_start;

static CborParser parser;
static CborValue root;
static AutopilotLoader loader;

void loader_profiles_setup()
{
    if (cbor_parser_init(profiles_cbor_start, profiles_cbor_size, 0, &parser, &root) != CborNoError)
        TEST_FAIL_MESSAGE("failed to init cbor parser");
}

TEST_CASE("mininal profile", "[autopilot loader]")
{
    AutopilotConfig expected = {
        .averages = {},
        .standby = {
            .states = {
                {{0}, {}},
                {{},
                 {
                     {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
                     {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
                 }},
            },
            .transitions = {
                {{}, false, 1},
            },
        },
        .upwind = {
            .states = {
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                     }},
            },
            .transitions = {
                {{}, false, 1},
            },
        },
        .downwind = {
            .states = {
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, -1},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, -1},
                     }},
            },
            .transitions = {
                {{}, false, 1},
            },
        },
        .maneuvers = {},
    };

    CborValue config_value;
    if (cbor_value_map_find_value(&root, "minimal", &config_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    AutopilotConfig actual;
    AutopilotResult result = loader.load_autopilot_config(config_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("profile with maneuvers", "[autopilot loader]")
{
    AutopilotConfig expected = {
        .averages = {},
        .standby = {
            .states = {
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
                     }},
            },
            .transitions = {
                {{}, false, 1},
            },
        },
        .upwind = {
            .states = {
                {{1}, {}},
                {{0}, {
                          {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                          {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                      }},
            },
            .transitions = {
                {
                    .condition = {
                        ConditionType::GREATER_EQUALS,
                        NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                    },
                    .external = true,
                    .target_external = 1,
                },
                {{}, false, 1},
            },
        },
        .downwind = {
            .states = {
                {{1}, {}},
                {{0}, {
                          {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, -1},
                          {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, -1},
                      }},
            },
            .transitions = {
                {
                    .condition = {
                        ConditionType::GREATER_EQUALS,
                        NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                    },
                    .external = true,
                    .target_external = 2,
                },
                {{}, false, 1},
            },
        },
        .maneuvers = {
            {
                .states = {
                    {{1}, {}},
                    {{0}, {
                              {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 5},
                              {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 5},
                          }},
                },
                .transitions = {
                    {
                        .condition = {
                            ConditionType::LESS_THAN,
                            NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                        },
                        .external = true,
                        .target_external = 0,
                    },
                    {{}, false, 1},
                },
            },
            {
                .states = {
                    {{1}, {}},
                    {{0}, {
                              {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, -5},
                              {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, -5},
                          }},
                },
                .transitions = {
                    {
                        .condition = {
                            ConditionType::LESS_THAN,
                            NumericalConditionData{AutopilotNumericalInput::BOAT_SPEED, 5},
                        },
                        .external = true,
                        .target_external = 0,
                    },
                    {{}, false, 1},
                },
            },
        },
    };

    CborValue config_value;
    if (cbor_value_map_find_value(&root, "maneuvers", &config_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    AutopilotConfig actual;
    AutopilotResult result = loader.load_autopilot_config(config_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("profile with averages", "[autopilot loader]")
{
    AutopilotConfig expected = {
        .averages = {
            {AutopilotNumericalInput::BOAT_SPEED, 10},
            {AutopilotNumericalInput::BOAT_SPEED, 10},
        },
        .standby = {
            .states = {
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
                     }},
            },
            .transitions = {
                {{}, false, 1},
            },
        },
        .upwind = {
            .states = {
                {{1}, {}},
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                     }},
            },
            .transitions = {
                {
                    .condition = {
                        ConditionType::GREATER_EQUALS,
                        AverageConditionData{0, 5},
                    },
                    .external = false,
                    .target = 2,
                },
                {{}, false, 1},
            },
        },
        .downwind = {
            .states = {
                {{1}, {}},
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, -1},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, -1},
                     }},
            },
            .transitions = {
                {
                    .condition = {
                        ConditionType::GREATER_EQUALS,
                        AverageConditionData{1, 5},
                    },
                    .external = false,
                    .target = 2,
                },
                {{}, false, 1},
            },
        },
        .maneuvers = {},
    };

    CborValue config_value;
    if (cbor_value_map_find_value(&root, "averages", &config_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    AutopilotConfig actual;
    AutopilotResult result = loader.load_autopilot_config(config_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}

TEST_CASE("profile with crew triggers", "[autopilot loader]")
{
    AutopilotConfig expected = {
        .averages = {},
        .standby = {
            .states = {
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
                     }},
            },
            .transitions = {
                {{}, false, 1},
            },
        },
        .upwind = {
            .states = {
                {{1}, {}},
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                     }},
            },
            .transitions = {
                {
                    .condition = {
                        ConditionType::IS,
                        CategoricalConditionData{AutopilotCategoricalInput::CREW_TRIGGER, 1},
                    },
                    .external = false,
                    .target = 2,
                },
                {{}, false, 1},
            },
        },
        .downwind = {
            .states = {
                {{1}, {}},
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, -1},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, -1},
                     }},
            },
            .transitions = {
                {
                    .condition = {
                        ConditionType::IS,
                        CategoricalConditionData{AutopilotCategoricalInput::CREW_TRIGGER, 2},
                    },
                    .external = false,
                    .target = 2,
                },
                {{}, false, 1},
            },
        },
        .maneuvers = {},
    };

    CborValue config_value;
    if (cbor_value_map_find_value(&root, "crew_triggers", &config_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    AutopilotConfig actual;
    AutopilotResult result = loader.load_autopilot_config(config_value, actual);

    TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
    TEST_ASSERT(actual == expected);
}
