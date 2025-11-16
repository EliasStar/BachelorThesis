#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>

#include <cbor.h>

using namespace std;

using CategoricalMapping = const unordered_map<string, uint32_t>;
using NumericalMapping = const unordered_map<string, float>;

using CategoricalUnit = const function<CategoricalMapping &()>;
using NumericalUnit = const function<NumericalMapping &()>;

namespace Unit
{
    CategoricalMapping &POINT_OF_SAIL();
    CategoricalMapping &BOAT_SIDE();
    CategoricalMapping &HULLS_ABOVE_WATER();

    NumericalMapping &SECOND();
    NumericalMapping &METER();
    NumericalMapping &DEGREE();
    NumericalMapping &METER_PER_SECOND();
}

/**
 * @class ValueParser
 * @brief Parses CBOR values into categorical or numerical units.
 *
 * This class provides methods to extract categorical or numerical values from a CBOR value.
 * The `value` member must be set before using the parsing methods.
 */
class ValueParser
{
public:
    CborValue cbor_value; // Set this before using other methods

    bool try_get_categorical_value(CategoricalUnit &unit, uint32_t &value);
    bool try_get_numerical_value(NumericalUnit &unit, float &value);
};
