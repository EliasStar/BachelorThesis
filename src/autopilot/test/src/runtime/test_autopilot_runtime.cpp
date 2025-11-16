#include "test_autopilot_runtime.hpp"

#include <unity.h>
#include <autopilot.hpp>
#include <config/units/hulls_above_water.hpp>

#include "mocks/mock_input_manager.hpp"
#include "mocks/mock_output_manager.hpp"

static MockInputManager mock_input_manager;
static MockOutputManager mock_output_manager;
static AutopilotRuntime runtime(mock_input_manager, mock_output_manager);

void autopilot_runtime_setup()
{
    mock_input_manager.reset();
    mock_output_manager.reset();

    runtime.set_autopilot_config({});
}

TEST_CASE("no config set", "[autopilot runtime]")
{
    AutopilotRuntime new_runtime(mock_input_manager, mock_output_manager);
    TEST_ASSERT(new_runtime.tick() == AutopilotResult::RUNTIME_NO_CONFIG);
}

TEST_CASE("ticks through all modes, a maneuver, and @auto", "[autopilot runtime]")
{
    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::POINT_OF_SAIL,
        {
            static_cast<uint8_t>(PointOfSail::UNKNOWN),  // standby-0 => standby-1
            static_cast<uint8_t>(PointOfSail::UPWIND),   // standby-1 ===> upwind-0 => upwind-1
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // upwind-1 ===> downwind-0 => downwind-1
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // downwind-1 => maneuver-0
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // maneuver-0 => maneuver-1
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // maneuver-1 =auto=> downwind-0 => downwind-1
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // maneuver-1 =auto=> downwind-0 => downwind-1
        });

    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::HULLS_ABOVE_WATER,
        {
            static_cast<uint8_t>(HullsAboveWater::H0), // standby-0 => standby-1
            static_cast<uint8_t>(HullsAboveWater::H0), // standby-1 ===> upwind-0 => upwind-1
            static_cast<uint8_t>(HullsAboveWater::H0), // upwind-1 ===> downwind-0 => downwind-1
            static_cast<uint8_t>(HullsAboveWater::H1), // downwind-1 => maneuver-0
            static_cast<uint8_t>(HullsAboveWater::H0), // maneuver-0 => maneuver-1
            static_cast<uint8_t>(HullsAboveWater::H0), // maneuver-1 =auto=> downwind-0 => downwind-1
            static_cast<uint8_t>(HullsAboveWater::H0), // maneuver-1 =auto=> downwind-0 => downwind-1
        });

    vector<unordered_map<AutopilotNumericalOutput, float>> expected = {
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}}, // standby-0 => standby-1
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1}}, // standby-1 ===> upwind-0 => upwind-1
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2}}, // upwind-1 ===> downwind-0 => downwind-1
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2}}, // downwind-1 => maneuver-0
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 3}}, // maneuver-0 => maneuver-1
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 3}}, // maneuver-1 =auto=> downwind-0 => downwind-1
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2}}, // maneuver-1 =auto=> downwind-0 => downwind-1
    };

    AutopilotConfig config = {
        .averages = {},

        .standby = StateMachineDefinition{
            .states = {
                StateDefinition{
                    .transitions = {0},
                    .outputs = {},
                },
                StateDefinition{
                    .transitions = {},
                    .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}},
                },
            },
            .transitions = {
                TransitionDefinition{
                    .condition = ConditionDefinition{},
                    .external = false,
                    .target = 1,
                },
            },
        },
        .upwind = StateMachineDefinition{
            .states = {
                StateDefinition{
                    .transitions = {0},
                    .outputs = {},
                },
                StateDefinition{
                    .transitions = {},
                    .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1}},
                },
            },
            .transitions = {
                TransitionDefinition{
                    .condition = ConditionDefinition{},
                    .external = false,
                    .target = 1,
                },
            },
        },
        .downwind = StateMachineDefinition{
            .states = {
                StateDefinition{
                    .transitions = {1},
                    .outputs = {},
                },
                StateDefinition{
                    .transitions = {0},
                    .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2}},
                },
            },
            .transitions = {
                TransitionDefinition{
                    .condition = ConditionDefinition{
                        .type = ConditionType::IS,
                        .data = CategoricalConditionData{
                            .input = AutopilotCategoricalInput::HULLS_ABOVE_WATER,
                            .value = static_cast<uint8_t>(HullsAboveWater::H1),
                        },
                    },
                    .external = true,
                    .target_external = 1,
                },
                TransitionDefinition{
                    .condition = ConditionDefinition{},
                    .external = false,
                    .target = 1,
                },
            },
        },
        .maneuvers = {
            StateMachineDefinition{
                .states = {
                    StateDefinition{
                        .transitions = {1},
                        .outputs = {},
                    },
                    StateDefinition{
                        .transitions = {0},
                        .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 3}},
                    },
                },
                .transitions = {
                    TransitionDefinition{
                        .condition = ConditionDefinition{
                            .type = ConditionType::IS,
                            .data = CategoricalConditionData{
                                .input = AutopilotCategoricalInput::HULLS_ABOVE_WATER,
                                .value = static_cast<uint8_t>(HullsAboveWater::H0),
                            },
                        },
                        .external = true,
                        .target_external = 0,
                    },
                    TransitionDefinition{
                        .condition = ConditionDefinition{},
                        .external = false,
                        .target = 1,
                    },
                },
            },
        },
    };

    runtime.set_autopilot_config(config);

    // go from standby to upwind to downwind to maneuver
    for (auto &&outputs : expected)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = runtime.tick();
        mock_output_manager.tick_and_print_outputs();

        TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
        TEST_ASSERT(mock_output_manager.current_outputs == outputs);
    }
}

TEST_CASE("partial outputs and overwriting between modes", "[autopilot runtime]")
{
    AutopilotConfig config = {
        .averages = {},

        .standby = {
            .states = {
                {{0}, {}},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
                         {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 0},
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
                         {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1},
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
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2},
                         {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 2},
                         {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 2},
                     }},
            },
            .transitions = {
                {{}, false, 1},
            },
        },

        .maneuvers = {},
    };

    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::POINT_OF_SAIL,
        {
            static_cast<uint8_t>(PointOfSail::UNKNOWN),
            static_cast<uint8_t>(PointOfSail::UPWIND),
            static_cast<uint8_t>(PointOfSail::DOWNWIND),
        });

    vector<unordered_map<AutopilotNumericalOutput, float>> expected_outputs = {
        {
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 0},
        },
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1},
        },
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 2},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 2},
        },
    };

    runtime.set_autopilot_config(config);

    for (auto &&outputs : expected_outputs)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = runtime.tick();
        mock_output_manager.tick_and_print_outputs();

        TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
        TEST_ASSERT(mock_output_manager.current_outputs == outputs);
    }
}

TEST_CASE("transition between maneuvers", "[autopilot runtime]")
{
    AutopilotConfig config = {
        .averages = {},
        .standby = {
            .states = {
                {{0}, {}},
            },
            .transitions = {
                {{}, true, 1},
            },
        },

        .upwind = {
            .states = {
                {{}, {}},
            },
            .transitions = {},
        },

        .downwind = {
            .states = {
                {{}, {}},
            },
            .transitions = {},
        },

        .maneuvers = {
            {
                .states = {
                    {{1}, {}},
                    {{0}, {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1}}},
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
                        .external = true,
                        .target_external = 2,
                    },
                    {{}, false, 1},
                },
            },
            {
                .states = {
                    {{1}, {}},
                    {{0}, {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2}}},
                },
                .transitions = {
                    {
                        .condition = {
                            ConditionType::IS,
                            CategoricalConditionData{
                                AutopilotCategoricalInput::POINT_OF_SAIL,
                                static_cast<uint8_t>(PointOfSail::DOWNWIND),
                            },
                        },
                        .external = true,
                        .target_external = 3,
                    },
                    {{}, false, 1},
                },
            },
            {
                .states = {
                    {{0}, {}},
                    {{}, {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 3}}},
                },
                .transitions = {
                    {{}, false, 1},
                },
            },
        },
    };

    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::POINT_OF_SAIL,
        {
            static_cast<uint8_t>(PointOfSail::UNKNOWN),  // transition to first maneuver
            static_cast<uint8_t>(PointOfSail::UNKNOWN),  // transition in first maneuver
            static_cast<uint8_t>(PointOfSail::UPWIND),   // transition to second maneuver
            static_cast<uint8_t>(PointOfSail::UNKNOWN),  // transition in second maneuver
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // transition to third maneuver
            static_cast<uint8_t>(PointOfSail::UNKNOWN),  // transition in third maneuver
            static_cast<uint8_t>(PointOfSail::UNKNOWN),  // stay in third maneuver
        });

    vector<unordered_map<AutopilotNumericalOutput, float>> expected_outputs = {
        {},                                                  // transition to first maneuver
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1}}, // transition in first maneuver
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1}}, // transition to second maneuver
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2}}, // transition in second maneuver
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2}}, // transition to third maneuver
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 3}}, // transition in third maneuver
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 3}}, // stay in third maneuver
    };

    runtime.set_autopilot_config(config);

    for (auto &&outputs : expected_outputs)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = runtime.tick();
        mock_output_manager.tick_and_print_outputs();

        TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
        TEST_ASSERT(mock_output_manager.current_outputs == outputs);
    }
}

TEST_CASE("multiple transitions with averages", "[autopilot runtime]")
{
    AutopilotConfig config = {
        .averages = {
            {AutopilotNumericalInput::BOAT_SPEED, 5.0},
        },

        .standby = {
            .states = {
                {{2}, {}},
                {{0}, {
                          {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
                          {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
                          {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 3},
                          {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 0},
                      }},
                {{1}, {
                          {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                          {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2},
                          {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 3},
                          {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1},
                      }},
                {{}, {
                         {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
                         {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2},
                         {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 3},
                         {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 4},
                     }},
            },
            .transitions = {
                {
                    .condition = {
                        ConditionType::GREATER_EQUALS,
                        AverageConditionData{0, 0},
                    },
                    .external = false,
                    .target = 2,
                },
                {
                    .condition = {
                        ConditionType::GREATER_EQUALS,
                        AverageConditionData{0, 1},
                    },
                    .external = false,
                    .target = 3,
                },
                {{}, false, 1},
            },
        },

        .upwind = {
            .states = {
                {{}, {}},
            },
            .transitions = {},
        },

        .downwind = {
            .states = {
                {{}, {}},
            },
            .transitions = {},
        },

        .maneuvers = {},
    };

    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::POINT_OF_SAIL,
        {
            static_cast<uint8_t>(PointOfSail::UNKNOWN),
            static_cast<uint8_t>(PointOfSail::UNKNOWN),
            static_cast<uint8_t>(PointOfSail::UNKNOWN),
        });

    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::BOAT_SPEED,
        {
            0.5,
            1.0,
            2.0,
            2.0,
        });

    vector<unordered_map<AutopilotNumericalOutput, float>> expected_outputs = {
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 3},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 0},
        },
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 3},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1},
        },
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 3},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 4},
        },
    };

    runtime.set_autopilot_config(config);

    for (auto &&outputs : expected_outputs)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = runtime.tick();
        mock_output_manager.tick_and_print_outputs();

        TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
        TEST_ASSERT(mock_output_manager.current_outputs == outputs);
    }
}

TEST_CASE("@auto from maneuver into upwind and downwind", "[autopilot runtime]")
{
    AutopilotConfig config = {
        .averages = {},
        .standby = {},
        .upwind = {
            .states = {
                {{0}, {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 1}}},
            },
            .transitions = {
                {{}, true, 1},
            },
        },
        .downwind = {
            .states = {
                {{0}, {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2}}},
            },
            .transitions = {
                {{}, false, 0},
            },
        },
        .maneuvers = {
            {
                .states = {
                    {{1}, {}},
                    {{0}, {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0}}},
                },
                .transitions = {
                    {
                        .condition = {
                            ConditionType::IS,
                            CategoricalConditionData{
                                AutopilotCategoricalInput::POINT_OF_SAIL,
                                static_cast<uint8_t>(PointOfSail::DOWNWIND),
                            },
                        },
                        .external = true,
                        .target_external = 0,
                    },
                    {{}, false, 1},
                },
            },
        },
    };

    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::POINT_OF_SAIL,
        {
            static_cast<uint8_t>(PointOfSail::UPWIND),   // upwind mode -> maneuver
            static_cast<uint8_t>(PointOfSail::UPWIND),   // maneuver -> maneuver
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // maneuver -> downwind (auto)
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // downwind -> downwind
        });

    vector<unordered_map<AutopilotNumericalOutput, float>> expected_outputs = {
        {},
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0}},
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0}},
        {{AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2}},
    };

    runtime.set_autopilot_config(config);

    for (auto &&outputs : expected_outputs)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = runtime.tick();
        mock_output_manager.tick_and_print_outputs();

        TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
        TEST_ASSERT(mock_output_manager.current_outputs == outputs);
    }
}
