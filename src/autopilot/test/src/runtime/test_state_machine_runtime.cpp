#include "test_state_machine_runtime.hpp"

#include <unity.h>
#include <autopilot.hpp>
#include <memory>

#include "mocks/mock_input_manager.hpp"
#include "mocks/mock_output_manager.hpp"
#include <config/units/hulls_above_water.hpp>

using namespace std;

static MockInputManager mock_input_manager;
static MockOutputManager mock_output_manager;
static StateMachineRuntime runtime(mock_input_manager, mock_output_manager);

void state_machine_runtime_setup()
{
    mock_input_manager.reset();
    mock_output_manager.reset();

    runtime.init_averages({});
    runtime.set_state_machine({});
}

TEST_CASE("incomplete StateMachineDefinitions", "[state machine runtime]")
{
    // test with completely emty sm definitions
    StateMachineDefinition incomplete_sm = {
        .states = {},
        .transitions = {},
    };

    runtime.set_state_machine(incomplete_sm);
    auto err = runtime.tick();

    TEST_ASSERT(AutopilotResult::RUNTIME_NO_CONFIG == err);

    // test with missing states in sm definition
    incomplete_sm = {
        .states = {},
        .transitions = {
            {
                .condition = {},
                .external = false,
                .target = 0,
            },
        },
    };

    runtime.set_state_machine(incomplete_sm);
    err = runtime.tick();

    TEST_ASSERT(AutopilotResult::RUNTIME_NO_CONFIG == err);

    // test with missing transitions in sm definition
    incomplete_sm = {
        .states = {
            StateDefinition{
                .transitions = {
                    0,
                },
                .outputs = {},
            },
        },
        .transitions = {},

    };

    runtime.set_state_machine(incomplete_sm);
    err = runtime.tick();

    TEST_ASSERT(AutopilotResult::RUNTIME_TRANSITION_ID_OUT_OF_BOUNDS == err);
};

TEST_CASE("out-of-bounds transition ID in current state", "[state machine runtime]")
{
    // we define a total of 1 transition for our state machine. Only a transition of id 0 should exist.
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {
                    1,
                },
                .outputs = {},
            },
        },
        .transitions = {
            {
                .condition = {ConditionType::TRUE, {}},
                .external = false,
                .target = 0,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    auto err = runtime.tick();

    TEST_ASSERT(AutopilotResult::RUNTIME_TRANSITION_ID_OUT_OF_BOUNDS == err);
};

TEST_CASE("recognise external transition", "[state machine runtime]")
{
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {
                    0,
                },
                .outputs = {},
            },
        },
        .transitions = {
            {
                .condition = {ConditionType::TRUE, {}},
                .external = true,
                .target = 0,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    auto err = runtime.tick();

    TEST_ASSERT(AutopilotResult::RUNTIME_EXTERNAL_TRANSITION == err);
};

TEST_CASE("tick without transitioning", "[state machine runtime]")
{
    // input for one tick
    mock_input_manager.set_categorical_input(AutopilotCategoricalInput::HULLS_ABOVE_WATER, {static_cast<uint8_t>(HullsAboveWater::H0)});

    // create two states with different outputs
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {
                    1,
                },
                .outputs = {},
            },
            StateDefinition{
                .transitions = {
                    0,
                },
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}},
            },
            StateDefinition{
                .transitions = {
                    0,
                },
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1}},
            },
        },
        .transitions = {
            TransitionDefinition{
                .condition = {
                    .type = ConditionType::IS,
                    .data = CategoricalConditionData{
                        .input = AutopilotCategoricalInput::HULLS_ABOVE_WATER,
                        .value = {static_cast<uint8_t>(HullsAboveWater::H1)},
                    },
                },
                .external = false,
                .target = 2,
            },
            TransitionDefinition{
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    auto err = runtime.tick(); // transition to produce the first outputs
    err = runtime.tick();
    mock_output_manager.tick_and_print_outputs();

    TEST_ASSERT(AutopilotResult::AUTOPILOT_OK == err);

    auto frl_output = mock_output_manager.current_outputs.find(AutopilotNumericalOutput::FOIL_RAKE_LEEWARD);

    if (frl_output == mock_output_manager.current_outputs.end())
        TEST_FAIL_MESSAGE("FOIL_RAKE_LEEWARD output not found");

    if (frl_output->second != 0)
        TEST_FAIL_MESSAGE("Transitioned even though the condition shouldn't have applied.");
};

TEST_CASE("tick with transitioning", "[state machine runtime]")
{
    // input for one tick
    mock_input_manager.set_categorical_input(AutopilotCategoricalInput::HULLS_ABOVE_WATER, {static_cast<uint8_t>(HullsAboveWater::H0)});

    // create two states with different outputs
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {1},
                .outputs = {},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1}},
            },
        },
        .transitions = {
            {
                .condition = {
                    .type = ConditionType::IS,
                    .data = CategoricalConditionData{
                        .input = AutopilotCategoricalInput::HULLS_ABOVE_WATER,
                        .value = {static_cast<uint8_t>(HullsAboveWater::H0)},
                    },
                },
                .external = false,
                .target = 2,
            },
            TransitionDefinition{
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    runtime.set_state_machine(state_machine);

    mock_input_manager.tick_and_print_inputs();

    auto err = runtime.tick();
    TEST_ASSERT(AutopilotResult::AUTOPILOT_OK == err);

    err = runtime.tick();
    TEST_ASSERT(AutopilotResult::AUTOPILOT_OK == err);

    mock_output_manager.tick_and_print_outputs();

    auto frl_output = mock_output_manager.current_outputs.find(AutopilotNumericalOutput::FOIL_RAKE_LEEWARD);
    if (frl_output == mock_output_manager.current_outputs.end())
        TEST_FAIL_MESSAGE("FOIL_RAKE_LEEWARD output not found");

    if (frl_output->second != 1)
        TEST_FAIL_MESSAGE("Didn't transition despite condition being true.");
};

TEST_CASE("tick without transitioning using averages", "[state machine runtime]")
{
    AverageDefinition averages = {
        .input = AutopilotNumericalInput::TRUE_WIND_SPEED,
        .length = 5, // length is arbitrary, mock input mgr uses the TWS numerical input
    };

    mock_input_manager.set_numerical_input(AutopilotNumericalInput::TRUE_WIND_SPEED, {5, 5});
    runtime.init_averages({averages});

    vector<unordered_map<AutopilotNumericalOutput, float>> expected = {
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}},
        {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}}};

    // create two states with different outputs
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {1},
                .outputs = {},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}},
            },
            StateDefinition{
                .transitions = {},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1}},
            },
        },
        .transitions = {
            {
                .condition = {
                    .type = ConditionType::GREATER_EQUALS,
                    .data = NumericalConditionData{
                        .input = AutopilotNumericalInput::TRUE_WIND_SPEED,
                        .value = {6},
                    },
                },
                .external = false,
                .target = 2,
            },
            TransitionDefinition{
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    TEST_ASSERT(runtime.tick() == AutopilotResult::AUTOPILOT_OK);

    for (auto &&outputs : expected)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = runtime.tick();
        mock_output_manager.tick_and_print_outputs();

        TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);
        TEST_ASSERT(mock_output_manager.current_outputs == outputs);
    }
};

TEST_CASE("tick with transitioning using averages", "[state machine runtime]")
{
    AverageDefinition averages = {
        .input = AutopilotNumericalInput::TRUE_WIND_SPEED,
        .length = 5, // length is arbitrary, mock input mgr uses the TWS numerical input
    };

    // input for one tick
    mock_input_manager.set_numerical_input(AutopilotNumericalInput::TRUE_WIND_SPEED, {5});
    runtime.init_averages({averages});

    // create two states with different outputs
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {1},
                .outputs = {},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1}},
            },
        },
        .transitions = {
            {
                .condition = {
                    .type = ConditionType::GREATER_EQUALS,
                    .data = NumericalConditionData{
                        .input = AutopilotNumericalInput::TRUE_WIND_SPEED,
                        .value = {5},
                    },
                },
                .external = false,
                .target = 2,
            },
            TransitionDefinition{
                .condition = {},
                .external = false,
                .target = 1,
            },

        },
    };

    runtime.set_state_machine(state_machine);

    mock_input_manager.tick_and_print_inputs();

    auto err = runtime.tick();
    TEST_ASSERT(AutopilotResult::AUTOPILOT_OK == err);

    err = runtime.tick();
    TEST_ASSERT(AutopilotResult::AUTOPILOT_OK == err);

    mock_output_manager.tick_and_print_outputs();

    auto frl_output = mock_output_manager.current_outputs.find(AutopilotNumericalOutput::FOIL_RAKE_LEEWARD);
    if (frl_output == mock_output_manager.current_outputs.end())
        TEST_FAIL_MESSAGE("FOIL_RAKE_LEEWARD output not found");

    if (frl_output->second != 1)
        TEST_FAIL_MESSAGE("Didn't transition despite condition being true.");
};

TEST_CASE("invalid numerical condition data", "[state machine runtime]")
{
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {1},
                .outputs = {},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {},
            },
        },
        .transitions = {
            {
                .condition = {
                    .type = ConditionType::GREATER_EQUALS,
                    .data = CategoricalConditionData{},
                },
                .external = false,
                .target = 1,
            },
            TransitionDefinition{
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    auto err = runtime.tick();
    err = runtime.tick();

    TEST_ASSERT(AutopilotResult::RUNTIME_INVALID_NUMERICAL_CONDITION_DATA == err);
};

TEST_CASE("invalid categorical condition", "[state machine runtime]")

{
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {0},
                .outputs = {},
            },
        },
        .transitions = {
            TransitionDefinition{
                .condition = {.type = ConditionType::IS, .data = NumericalConditionData{}},
                .external = false,
                .target = 0,
            },

        },
    };

    runtime.set_state_machine(state_machine);
    auto err = runtime.tick();

    TEST_ASSERT(AutopilotResult::RUNTIME_INVALID_CATEGORICAL_CONDITION_DATA == err);
};

TEST_CASE("numerical condition (LESS_THAN) with categorical input", "[state machine runtime]")
{
    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::HULLS_ABOVE_WATER,
        {static_cast<uint8_t>(HullsAboveWater::H0)});

    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {1},
                .outputs = {},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {},
            },
        },
        .transitions = {
            {
                .condition = {
                    .type = ConditionType::LESS_THAN,
                    .data = CategoricalConditionData{
                        .input = AutopilotCategoricalInput::HULLS_ABOVE_WATER,
                        .value = static_cast<uint8_t>(HullsAboveWater::H0),
                    },
                },
                .external = false,
                .target = 1,
            },
            TransitionDefinition{
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    auto err = runtime.tick();
    err = runtime.tick();

    TEST_ASSERT(AutopilotResult::RUNTIME_INVALID_NUMERICAL_CONDITION_DATA == err);
};

TEST_CASE("and condition", "[state machine runtime]")
{
    // input for multiple ticks
    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::TRUE_WIND_SPEED, {3, 5, 7, 2});
    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::APPARENT_WIND_SPEED, {4, 7, 8, 3});
    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::TRUE_WIND_ANGLE, {30, 35, 40, 25});

    // expected: stay in state 1, transition to state 2, stay, transition to state 1
    // expected FOIL_RAKE_LEEWARDS outputs for all ticks
    vector<float> expected = {0, 1, 1, 0};

    // create two states with different outputs
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {2},
                .outputs = {},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}},
            },
            StateDefinition{
                .transitions = {1},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1}},
            },
        },
        .transitions = {
            {
                .condition = {
                    .type = ConditionType::AND,
                    .data = CompoundConditionData{
                        .operands = {
                            ConditionDefinition{
                                .type = ConditionType::GREATER_EQUALS,
                                .data = NumericalConditionData{
                                    .input = AutopilotNumericalInput::TRUE_WIND_SPEED,
                                    .value = {5},
                                },
                            },
                            ConditionDefinition{
                                .type = ConditionType::GREATER_EQUALS,
                                .data = NumericalConditionData{
                                    .input = AutopilotNumericalInput::APPARENT_WIND_SPEED,
                                    .value = {7},
                                },
                            },
                        },
                    },
                },
                .external = false,
                .target = 2,
            },
            {
                // !(tws >= 5 || twa >= 30) is the same as (tws < 5 && twa < 30)
                .condition = {
                    .type = ConditionType::INVERSE,
                    .data = CompoundConditionData{
                        .operands = {
                            ConditionDefinition{
                                .type = ConditionType::OR,
                                .data = CompoundConditionData{
                                    .operands = {
                                        ConditionDefinition{
                                            .type = ConditionType::GREATER_EQUALS,
                                            .data = NumericalConditionData{
                                                .input = AutopilotNumericalInput::TRUE_WIND_SPEED,
                                                .value = {5},
                                            },
                                        },
                                        ConditionDefinition{
                                            .type = ConditionType::GREATER_EQUALS,
                                            .data = NumericalConditionData{
                                                .input = AutopilotNumericalInput::TRUE_WIND_ANGLE,
                                                .value = {30},
                                            },
                                        },
                                    },

                                },
                            },
                        },
                    },
                },
                .external = false,
                .target = 1,
            },
            TransitionDefinition{
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    TEST_ASSERT(runtime.tick() == AutopilotResult::AUTOPILOT_OK);

    for (size_t i = 0; i < expected.size(); ++i)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = runtime.tick();
        mock_output_manager.tick_and_print_outputs();

        TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);

        auto frl_output = mock_output_manager.current_outputs.find(AutopilotNumericalOutput::FOIL_RAKE_LEEWARD);
        if (frl_output == mock_output_manager.current_outputs.end())
            TEST_FAIL_MESSAGE("FOIL_RAKE_LEEWARD output not found");

        if (frl_output->second != expected[i])
        {
            string msg = "Tick " + to_string(i + 1) + ": Expected " + to_string(expected[i]) +
                         " but got " + to_string(frl_output->second);
            TEST_FAIL_MESSAGE(msg.c_str());
        }
    }
}

TEST_CASE("multiple ticks with transitions on compound conditions", "[state machine runtime]")
{
    // input for multiple ticks
    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::TRUE_WIND_SPEED, {3, 5, 7, 2});
    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::APPARENT_WIND_SPEED, {4, 5, 8, 3});
    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::TRUE_WIND_ANGLE, {30, 35, 40, 25});

    // expected: stay, transition to state 2, stay, transition to state 1
    // expected FOIL_RAKE_LEEWARDS outputs for all ticks
    vector<float> expected = {0, 1, 1, 0};

    // create two states with different outputs
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {2},
                .outputs = {},
            },
            StateDefinition{
                .transitions = {0},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0}},
            },
            StateDefinition{
                .transitions = {1},
                .outputs = {{AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 1}},
            },
        },
        .transitions = {
            {
                .condition = {
                    .type = ConditionType::AND,
                    .data = CompoundConditionData{
                        .operands = {
                            ConditionDefinition{
                                .type = ConditionType::OR,
                                .data = CompoundConditionData{
                                    .operands = {
                                        ConditionDefinition{
                                            .type = ConditionType::GREATER_EQUALS,
                                            .data = NumericalConditionData{
                                                .input = AutopilotNumericalInput::TRUE_WIND_SPEED,
                                                .value = {5},
                                            },
                                        },
                                        ConditionDefinition{
                                            .type = ConditionType::GREATER_EQUALS,
                                            .data = NumericalConditionData{
                                                .input = AutopilotNumericalInput::APPARENT_WIND_SPEED,
                                                .value = {7},
                                            },
                                        },
                                    },

                                },
                            },
                            ConditionDefinition{
                                .type = ConditionType::GREATER_EQUALS,
                                .data = NumericalConditionData{
                                    .input = AutopilotNumericalInput::TRUE_WIND_ANGLE,
                                    .value = {30},
                                },
                            },
                        },
                    },
                },
                .external = false,
                .target = 2,
            },
            {
                .condition = {
                    .type = ConditionType::INVERSE,
                    .data = CompoundConditionData{
                        .operands = {
                            ConditionDefinition{
                                .type = ConditionType::OR,
                                .data = CompoundConditionData{
                                    .operands = {
                                        ConditionDefinition{
                                            .type = ConditionType::GREATER_EQUALS,
                                            .data = NumericalConditionData{
                                                .input = AutopilotNumericalInput::TRUE_WIND_SPEED,
                                                .value = {5},
                                            },
                                        },
                                        ConditionDefinition{
                                            .type = ConditionType::GREATER_EQUALS,
                                            .data = NumericalConditionData{
                                                .input = AutopilotNumericalInput::TRUE_WIND_ANGLE,
                                                .value = {30},
                                            },
                                        },
                                    },

                                },
                            },
                        },
                    },
                },
                .external = false,
                .target = 1,
            },
            TransitionDefinition{
                .condition = {},
                .external = false,
                .target = 1,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    TEST_ASSERT(runtime.tick() == AutopilotResult::AUTOPILOT_OK);

    for (size_t i = 0; i < expected.size(); ++i)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = runtime.tick();
        mock_output_manager.tick_and_print_outputs();

        TEST_ASSERT(result == AutopilotResult::AUTOPILOT_OK);

        auto frl_output = mock_output_manager.current_outputs.find(AutopilotNumericalOutput::FOIL_RAKE_LEEWARD);
        if (frl_output == mock_output_manager.current_outputs.end())
            TEST_FAIL_MESSAGE("FOIL_RAKE_LEEWARD output not found");

        if (frl_output->second != expected[i])
        {
            string msg = "Tick " + to_string(i + 1) + ": Expected " + to_string(expected[i]) +
                         " but got " + to_string(frl_output->second);
            TEST_FAIL_MESSAGE(msg.c_str());
        }
    }
};

TEST_CASE("get external target", "[state machine runtime]")
{
    StateMachineDefinition state_machine = {
        .states = {
            StateDefinition{
                .transitions = {0},
                .outputs = {},
            },
        },
        .transitions = {
            TransitionDefinition{
                .condition = {},
                .external = true,
                .target = 5,
            },
        },
    };

    runtime.set_state_machine(state_machine);
    auto err = runtime.tick();

    TEST_ASSERT_EQUAL(AutopilotResult::RUNTIME_EXTERNAL_TRANSITION, err);
    TEST_ASSERT_EQUAL(5, runtime.get_external_target().value_or(0));
};
