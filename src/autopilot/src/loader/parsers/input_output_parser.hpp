#pragma once

#include <cbor.h>

#include "config/autopilot_input.hpp"
#include "config/autopilot_output.hpp"

/**
 * @class InputOutputParser
 * @brief Parses input and output data from a CBOR value for the autopilot system.
 *
 * Provides methods to extract categorical and numerical input/output
 * data from a CBOR value. The `value` member must be set before calling any
 * of the parsing methods.
 *
 * @note The user is responsible for setting the `value` member before using
 *       the parsing methods.
 *
 * @var CborValue value
 *      The CBOR value to parse. Must be set before using the parser methods.
 *
 * @fn bool try_get_categorical_input(AutopilotCategoricalInput &input)
 *      Attempts to parse a categorical input from the CBOR value.
 *      @param input Reference to store the parsed categorical input.
 *      @return True if parsing was successful, false otherwise.
 *
 * @fn bool try_get_numerical_input(AutopilotNumericalInput &input)
 *      Attempts to parse a numerical input from the CBOR value.
 *      @param input Reference to store the parsed numerical input.
 *      @return True if parsing was successful, false otherwise.
 *
 * @fn bool try_get_numerical_output(AutopilotNumericalOutput &output)
 *      Attempts to parse a numerical output from the CBOR value.
 *      @param output Reference to store the parsed numerical output.
 *      @return True if parsing was successful, false otherwise.
 */
class InputOutputParser
{
public:
    CborValue cbor_value; // Set this before using other methods

    bool try_get_categorical_input(AutopilotCategoricalInput &input);
    bool try_get_numerical_input(AutopilotNumericalInput &input);

    bool try_get_numerical_output(AutopilotNumericalOutput &output);
};
