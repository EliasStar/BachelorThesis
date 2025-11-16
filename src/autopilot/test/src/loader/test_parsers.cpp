#include "test_parsers.hpp"

#include <cmath>
#include <vector>
#include <unity.h>
#include <loader/parsers/input_output_parser.hpp>
#include <loader/parsers/value_parser.hpp>
#include <config/units/point_of_sail.hpp>
#include <config/units/boat_side.hpp>
#include <config/units/hulls_above_water.hpp>

using namespace std;

extern const uint8_t parsers_cbor_start[] asm("_binary_parsers_cbor_start");
extern const uint8_t parsers_cbor_end[] asm("_binary_parsers_cbor_end");
static const size_t parsers_cbor_size = parsers_cbor_end - parsers_cbor_start;

static CborParser parser;
static CborValue root;

void loader_parsers_setup()
{
    if (cbor_parser_init(parsers_cbor_start, parsers_cbor_size, 0, &parser, &root) != CborNoError)
        TEST_FAIL_MESSAGE("failed to init cbor parser");
}

TEST_CASE("categorical inputs", "[input output parser]")
{
    vector<AutopilotCategoricalInput> expected = {
        AutopilotCategoricalInput::POINT_OF_SAIL,
        AutopilotCategoricalInput::WINDWARD_SIDE,
        AutopilotCategoricalInput::LEEWARD_SIDE,
        AutopilotCategoricalInput::HULLS_ABOVE_WATER,
        AutopilotCategoricalInput::CREW_TRIGGER,
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "categorical_inputs", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    InputOutputParser input_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &input_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<AutopilotCategoricalInput> actual;
    while (!cbor_value_at_end(&input_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(input_parser.try_get_categorical_input(actual.emplace_back()));

        if (cbor_value_advance(&input_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("numerical inputs", "[input output parser]")
{
    vector<AutopilotNumericalInput> expected = {
        AutopilotNumericalInput::HEADING,
        AutopilotNumericalInput::BOAT_SPEED,
        AutopilotNumericalInput::COURSE_OVER_GROUND,
        AutopilotNumericalInput::SPEED_OVER_GROUND,
        AutopilotNumericalInput::APPARENT_WIND_ANGLE,
        AutopilotNumericalInput::APPARENT_WIND_SPEED,
        AutopilotNumericalInput::TRUE_WIND_ANGLE,
        AutopilotNumericalInput::TRUE_WIND_SPEED,
        AutopilotNumericalInput::PITCH,
        AutopilotNumericalInput::ROLL,
        AutopilotNumericalInput::MAST_ANGLE,
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "numerical_inputs", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    InputOutputParser input_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &input_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<AutopilotNumericalInput> actual;
    while (!cbor_value_at_end(&input_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(input_parser.try_get_numerical_input(actual.emplace_back()));

        if (cbor_value_advance(&input_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("numerical outputs", "[input output parser]")
{
    vector<AutopilotNumericalOutput> expected = {
        AutopilotNumericalOutput::FOIL_RAKE_WINDWARD,
        AutopilotNumericalOutput::FOIL_RAKE_LEEWARD,
        AutopilotNumericalOutput::RUDDER_RAKE_WINDWARD,
        AutopilotNumericalOutput::RUDDER_RAKE_LEEWARD,
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "numerical_outputs", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    InputOutputParser output_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &output_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<AutopilotNumericalOutput> actual;
    while (!cbor_value_at_end(&output_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(output_parser.try_get_numerical_output(actual.emplace_back()));

        if (cbor_value_advance(&output_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("point of sail categorical values", "[value parser]")
{
    vector<uint32_t> expected = {
        static_cast<uint8_t>(PointOfSail::UPWIND),
        static_cast<uint8_t>(PointOfSail::DOWNWIND),
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "point_of_sail_categorical_values", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ValueParser value_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &value_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<uint32_t> actual;
    while (!cbor_value_at_end(&value_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(value_parser.try_get_categorical_value(Unit::POINT_OF_SAIL, actual.emplace_back()));

        if (cbor_value_advance(&value_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("boat side categorical values", "[value parser]")
{
    vector<uint32_t> expected = {
        static_cast<uint8_t>(BoatSide::STARBOARD),
        static_cast<uint8_t>(BoatSide::STARBOARD),
        static_cast<uint8_t>(BoatSide::PORT),
        static_cast<uint8_t>(BoatSide::PORT),
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "boat_side_categorical_values", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ValueParser value_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &value_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<uint32_t> actual;
    while (!cbor_value_at_end(&value_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(value_parser.try_get_categorical_value(Unit::BOAT_SIDE, actual.emplace_back()));

        if (cbor_value_advance(&value_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("hulls above water categorical values", "[value parser]")
{
    vector<uint32_t> expected = {
        static_cast<uint8_t>(HullsAboveWater::H0),
        static_cast<uint8_t>(HullsAboveWater::H0),
        static_cast<uint8_t>(HullsAboveWater::H0),
        static_cast<uint8_t>(HullsAboveWater::H1),
        static_cast<uint8_t>(HullsAboveWater::H1),
        static_cast<uint8_t>(HullsAboveWater::H1),
        static_cast<uint8_t>(HullsAboveWater::H2),
        static_cast<uint8_t>(HullsAboveWater::H2),
        static_cast<uint8_t>(HullsAboveWater::H2),
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "hulls_above_water_categorical_values", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ValueParser value_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &value_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<uint32_t> actual;
    while (!cbor_value_at_end(&value_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(value_parser.try_get_categorical_value(Unit::HULLS_ABOVE_WATER, actual.emplace_back()));

        if (cbor_value_advance(&value_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("second numerical values", "[value parser]")
{
    vector<float> expected = {
        1,
        1,
        1,
        1,
        60,
        60,
        60,
        60 * 60,
        60 * 60,
        60 * 60,
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "second_numerical_values", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ValueParser value_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &value_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<float> actual;
    while (!cbor_value_at_end(&value_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(value_parser.try_get_numerical_value(Unit::SECOND, actual.emplace_back()));

        if (cbor_value_advance(&value_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("meter numerical values", "[value parser]")
{
    vector<float> expected = {
        1,
        1,
        1,
        0.1,
        0.1,
        0.1,
        0.01,
        0.01,
        0.01,
        0.001,
        0.001,
        0.001,
        1000,
        1000,
        1000,
        1852,
        1852,
        1852,
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "meter_numerical_values", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ValueParser value_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &value_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<float> actual;
    while (!cbor_value_at_end(&value_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(value_parser.try_get_numerical_value(Unit::METER, actual.emplace_back()));

        if (cbor_value_advance(&value_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("degree numerical values", "[value parser]")
{
    vector<float> expected = {
        1,
        1,
        1,
        180 / M_PI,
        180 / M_PI,
        180 / M_PI,
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "degree_numerical_values", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ValueParser value_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &value_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<float> actual;
    while (!cbor_value_at_end(&value_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(value_parser.try_get_numerical_value(Unit::DEGREE, actual.emplace_back()));

        if (cbor_value_advance(&value_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}

TEST_CASE("meter per second numerical values", "[value parser]")
{
    vector<float> expected = {
        1,
        1,
        1,
        1,
        0.277778,
        0.277778,
        0.277778,
        0.277778,
        0.514444,
        0.514444,
        0.514444,
        0.514444,
    };

    CborValue values;
    if (cbor_value_map_find_value(&root, "meter_per_second_numerical_values", &values) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to find cbor for test case");
        return;
    }

    ValueParser value_parser;
    if (!cbor_value_is_array(&values) || cbor_value_enter_container(&values, &value_parser.cbor_value) != CborNoError)
    {
        TEST_FAIL_MESSAGE("failed to enter cbor array");
        return;
    }

    vector<float> actual;
    while (!cbor_value_at_end(&value_parser.cbor_value))
    {
        TEST_ASSERT_TRUE(value_parser.try_get_numerical_value(Unit::METER_PER_SECOND, actual.emplace_back()));

        if (cbor_value_advance(&value_parser.cbor_value) != CborNoError)
        {
            TEST_FAIL_MESSAGE("failed to enter cbor array");
            return;
        }
    }

    TEST_ASSERT(actual == expected);
}
