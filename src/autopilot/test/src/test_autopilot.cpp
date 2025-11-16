#include "test_autopilot.hpp"

#include <unity.h>
#include <autopilot.hpp>
#include <config/units/hulls_above_water.hpp>

#include "mocks/mock_input_manager.hpp"
#include "mocks/mock_output_manager.hpp"

static MockInputManager mock_input_manager;
static MockOutputManager mock_output_manager;
static Autopilot autopilot(mock_input_manager, mock_output_manager);

void autopilot_setup()
{
    mock_input_manager.reset();
    mock_output_manager.reset();
}

TEST_CASE("single-state profile", "[autopilot]")
{
    extern const uint8_t single_cbor_start[] asm("_binary_single_state_no_avg_cbor_start");
    extern const uint8_t single_cbor_end[] asm("_binary_single_state_no_avg_cbor_end");
    static const size_t single_cbor_size = single_cbor_end - single_cbor_start;

    mock_input_manager.set_numerical_input(AutopilotNumericalInput::BOAT_SPEED, {0, 2, 1});
    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::POINT_OF_SAIL,
        {
            static_cast<uint8_t>(PointOfSail::UNKNOWN),
            static_cast<uint8_t>(PointOfSail::UPWIND),
            static_cast<uint8_t>(PointOfSail::DOWNWIND),
        });

    // expected outputs for each tick, in order FRL, FRW, RRL, RRW
    vector<unordered_map<AutopilotNumericalOutput, float>> expected = {
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 0},
        },
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, -5},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, -5},
        },
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, -5},
        },
    };

    autopilot.load_config_from_cbor_buffer(single_cbor_start, single_cbor_size);

    for (auto &&expected_output : expected)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = autopilot.tick();
        mock_output_manager.tick_and_print_outputs();

        if (result != AutopilotResult::AUTOPILOT_OK)
            TEST_FAIL_MESSAGE("Something went wrong while calling tick() on the autopilot");

        if (expected_output != mock_output_manager.current_outputs)
            TEST_FAIL_MESSAGE("Did not produce the expected outputs");
    }
}

// same as above, but uses the numerical boat speed input as if it were a defined 5s average
TEST_CASE("single-state profile using averages", "[autopilot]")
{
    extern const uint8_t avg_cbor_start[] asm("_binary_single_state_avg_cbor_start");
    extern const uint8_t avg_cbor_end[] asm("_binary_single_state_avg_cbor_end");
    static const size_t avg_cbor_size = avg_cbor_end - avg_cbor_start;

    mock_input_manager.set_numerical_input(AutopilotNumericalInput::BOAT_SPEED, {0, 2, 1});
    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::POINT_OF_SAIL,
        {
            static_cast<uint8_t>(PointOfSail::UNKNOWN),
            static_cast<uint8_t>(PointOfSail::UPWIND),
            static_cast<uint8_t>(PointOfSail::DOWNWIND),
        });

    // expected outputs for each tick, in order FRL, FRW, RRL, RRW
    vector<unordered_map<AutopilotNumericalOutput, float>> expected = {
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 0},
        },
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, -5},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, -5},
        },
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, -5},
        },
    };

    autopilot.load_config_from_cbor_buffer(avg_cbor_start, avg_cbor_size);

    for (auto &&expected_output : expected)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = autopilot.tick();
        mock_output_manager.tick_and_print_outputs();

        if (result != AutopilotResult::AUTOPILOT_OK)
            TEST_FAIL_MESSAGE("Something went wrong while calling tick() on the autopilot");

        if (expected_output != mock_output_manager.current_outputs)
            TEST_FAIL_MESSAGE("Did not produce the expected outputs");
    }
}

// same as above, but uses the numerical boat speed input as if it were a defined 5s average
TEST_CASE("big profile test", "[autopilot]")
{
    extern const uint8_t cbor_start[] asm("_binary_stable_pitch_120kg_cbor_start");
    extern const uint8_t cbor_end[] asm("_binary_stable_pitch_120kg_cbor_end");
    static const size_t cbor_size = cbor_end - cbor_start;

    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::TRUE_WIND_SPEED,
        {
            2, // standby => standby-0, needs unknown
            2, // standby ===> upwind => upwind-0, needs (upwind) + (tws < 5kn)
            3, // upwind-0 => upwind-1, needs (upwind) + (5kn < tws =< 7kn )
            3, // upwind-1 => upwind-1-0, needs (upwind) + (5kn < tws =< 7kn ) + (speed < 13kn)
            4, // upwind-1-0 => upwind-2, needs (upwind) + (7kn < tws =< 12kn)
            5, // upwind-2 => upwind-2-1, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn)
            6, // upwind-2-1 => upwind-2-1-0, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn) + H2
            3, // upwind-2-1-0 ===> downwind => downwind-1, needs (downwind) + (5kn < tws =< 7kn)
            3, // downwind-1 => downwind-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn)
            3, // downwind-1-1 => downwind-1-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn) + H1
        });

    mock_input_manager.set_numerical_input(
        AutopilotNumericalInput::BOAT_SPEED,
        {
            1.0, // standby => standby-0, needs unknown
            1.0, // standby ===> upwind => upwind-0, needs (upwind) + (tws < 5kn)
            1.0, // upwind-0 => upwind-1, needs (upwind) + (5kn < tws =< 7kn )
            3.1, // upwind-1 => upwind-1-0, needs (upwind) + (5kn < tws =< 7kn ) + (speed < 13kn) [6 kn = ~3.1 m/s]
            3.1, // upwind-1-0 => upwind-2, needs (upwind) + (7kn < tws =< 12kn)
            6.2, // upwind-2 => upwind-2-1, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn) [12 kn = ~6.2 m/s]
            7,   // upwind-2-1 => upwind-2-1-0, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn) + H2
            6.7, // upwind-2-1-0 ===> downwind => downwind-1, needs (downwind) + (5kn < tws =< 7kn)
            6.7, // downwind-1 => downwind-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn) [13 kn = ~6.7 m/s]
            6.7, // downwind-1-1 => downwind-1-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn) + H1
        });

    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::HULLS_ABOVE_WATER,
        {
            static_cast<uint8_t>(HullsAboveWater::H0), // standby => standby-0, needs unknown
            static_cast<uint8_t>(HullsAboveWater::H0), // standby ===> upwind => upwind-0, needs (upwind) + (tws < 5kn)
            static_cast<uint8_t>(HullsAboveWater::H0), // upwind-0 => upwind-1, needs (upwind) + (5kn < tws =< 7kn )
            static_cast<uint8_t>(HullsAboveWater::H0), // upwind-1 => upwind-1-0, needs (upwind) + (5kn < tws =< 7kn ) + (speed < 13kn)
            static_cast<uint8_t>(HullsAboveWater::H0), // upwind-1-0 => upwind-2, needs (upwind) + (7kn < tws =< 12kn)
            static_cast<uint8_t>(HullsAboveWater::H0), // upwind-2 => upwind-2-1, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn)
            static_cast<uint8_t>(HullsAboveWater::H2), // upwind-2-1 => upwind-2-1-0, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn) + H2
            static_cast<uint8_t>(HullsAboveWater::H0), // upwind-2-1-0 ===> downwind => downwind-1, needs (downwind) + (5kn < tws =< 7kn)
            static_cast<uint8_t>(HullsAboveWater::H0), // downwind-1 => downwind-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn)
            static_cast<uint8_t>(HullsAboveWater::H1), // downwind-1-1 => downwind-1-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn) + H1
        });

    mock_input_manager.set_categorical_input(
        AutopilotCategoricalInput::POINT_OF_SAIL,
        {
            static_cast<uint8_t>(PointOfSail::UNKNOWN),  // standby => standby-0, needs unknown
            static_cast<uint8_t>(PointOfSail::UPWIND),   // standby ===> upwind => upwind-0, needs (upwind) + (tws < 5kn)
            static_cast<uint8_t>(PointOfSail::UPWIND),   // upwind-0 => upwind-1, needs (upwind) + (5kn < tws =< 7kn )
            static_cast<uint8_t>(PointOfSail::UPWIND),   // upwind-1 => upwind-1-0, needs (upwind) + (5kn < tws =< 7kn ) + (speed < 13kn)
            static_cast<uint8_t>(PointOfSail::UPWIND),   // upwind-1-0 => upwind-2, needs (upwind) + (7kn < tws =< 12kn)
            static_cast<uint8_t>(PointOfSail::UPWIND),   // upwind-2 => upwind-2-1, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn)
            static_cast<uint8_t>(PointOfSail::UPWIND),   // upwind-2-1 => upwind-2-1-0, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn) + H2
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // upwind-2-1-0 ===> downwind => downwind-1, needs (downwind) + (5kn < tws =< 7kn)
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // downwind-1 => downwind-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn)
            static_cast<uint8_t>(PointOfSail::DOWNWIND), // downwind-1-1 => downwind-1-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn) + H1
        });

    vector<unordered_map<AutopilotNumericalOutput, float>> expected = {
        // standby => standby-0, needs unknown
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 0},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 0},
        },
        // standby ===> upwind => upwind-0, needs (upwind) + (tws < 5kn)
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 3.99},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 3.99},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 2},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 2},
        },
        // upwind-0 => upwind-1, needs (upwind) + (5kn < tws =< 7kn)
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 3.99},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 3.99},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 2},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 2},
        },
        // upwind-1 => upwind-1-0, needs (upwind) + (5kn < tws =< 7kn ) + (speed < 13kn)
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2.25},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2.25},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1.5},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1.5},
        },
        // upwind-1-0 => upwind-2, needs (upwind) + (7kn < tws =< 12kn)
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2.25},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2.25},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1.5},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1.5},
        },
        // upwind-2 => upwind-2-1, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn)
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2.25},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2.25},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1.5},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1.5},
        },
        // upwind-2-1 => upwind-2-1-0, needs (upwind) + (7kn < tws =< 12kn) + (speed >= 12kn) + H2
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2.66},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2.66},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1.5},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1.5},
        },
        // upwind-2-1-0 ===> downwind => downwind-1, needs (downwind) + (5kn < tws =< 7kn)
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2.66},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2.66},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1.5},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1.5},
        },
        // downwind-1 => downwind-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn)
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 2.66},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 2.66},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1.5},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1.5},
        },
        // downwind-1-1 => downwind-1-1-1, needs (downwind) + (5kn < tws =< 7kn) + (speed >= 13kn) + H1
        {
            {AutopilotNumericalOutput::FOIL_RAKE_WINDWARD, 0.8},
            {AutopilotNumericalOutput::FOIL_RAKE_LEEWARD, 0.8},
            {AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD, 1},
            {AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD, 1},
        },
    };

    TEST_ASSERT(autopilot.load_config_from_cbor_buffer(cbor_start, cbor_size) == AutopilotResult::AUTOPILOT_OK);

    for (auto &&expected_output : expected)
    {
        mock_input_manager.tick_and_print_inputs();
        AutopilotResult result = autopilot.tick();
        mock_output_manager.tick_and_print_outputs();

        if (result != AutopilotResult::AUTOPILOT_OK)
            TEST_FAIL_MESSAGE("Something went wrong while calling tick() on the autopilot");

        if (expected_output != mock_output_manager.current_outputs)
            TEST_FAIL_MESSAGE("Did not produce the expected outputs");
    }
}
