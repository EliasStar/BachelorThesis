#include "value_parser.hpp"

#include <algorithm>
#include <cmath>

#include "loader/utils/cbor_extensions.hpp"
#include "config/units/boat_side.hpp"
#include "config/units/hulls_above_water.hpp"
#include "config/units/point_of_sail.hpp"

namespace Unit
{
    CategoricalMapping &POINT_OF_SAIL()
    {
        static CategoricalMapping mapping = {
            //{"unknown", static_cast<uint8_t>(PointOfSail::UNKNOWN)}, // disallow checking for unknown
            {"upwind", static_cast<uint8_t>(PointOfSail::UPWIND)},
            {"downwind", static_cast<uint8_t>(PointOfSail::DOWNWIND)},
        };

        return mapping;
    }

    CategoricalMapping &BOAT_SIDE()
    {
        static CategoricalMapping mapping = {
            {"starboard", static_cast<uint8_t>(BoatSide::STARBOARD)},
            {"right", static_cast<uint8_t>(BoatSide::STARBOARD)},

            {"port", static_cast<uint8_t>(BoatSide::PORT)},
            {"left", static_cast<uint8_t>(BoatSide::PORT)},
        };

        return mapping;
    }

    CategoricalMapping &HULLS_ABOVE_WATER()
    {
        static CategoricalMapping mapping = {
            {"h0", static_cast<uint8_t>(HullsAboveWater::H0)},
            {"0", static_cast<uint8_t>(HullsAboveWater::H0)},
            {"zero", static_cast<uint8_t>(HullsAboveWater::H0)},

            {"h1", static_cast<uint8_t>(HullsAboveWater::H1)},
            {"1", static_cast<uint8_t>(HullsAboveWater::H1)},
            {"one", static_cast<uint8_t>(HullsAboveWater::H1)},

            {"h2", static_cast<uint8_t>(HullsAboveWater::H2)},
            {"2", static_cast<uint8_t>(HullsAboveWater::H2)},
            {"two", static_cast<uint8_t>(HullsAboveWater::H2)},
        };

        return mapping;
    }

    NumericalMapping &SECOND()
    {
        static NumericalMapping mapping = {
            {"s", 1},
            {"sec", 1},
            {"second", 1},
            {"seconds", 1},

            {"min", 60},
            {"minute", 60},
            {"minutes", 60},

            {"h", 60 * 60},
            {"hour", 60 * 60},
            {"hours", 60 * 60},
        };

        return mapping;
    }

    NumericalMapping &METER()
    {
        static NumericalMapping mapping = {
            {"m", 1},
            {"meter", 1},
            {"meters", 1},

            {"dm", 0.1},
            {"decimeter", 0.1},
            {"decimeters", 0.1},

            {"cm", 0.01},
            {"centimeter", 0.01},
            {"centimeters", 0.01},

            {"mm", 0.001},
            {"millimeter", 0.001},
            {"millimeters", 0.001},

            {"km", 1000},
            {"kilometer", 1000},
            {"kilometers", 1000},

            {"nmi", 1852},
            {"nauticalmile", 1852},
            {"nauticalmiles", 1852},
        };

        return mapping;
    }

    NumericalMapping &DEGREE()
    {
        static NumericalMapping mapping = {
            {"deg", 1},
            {"degree", 1},
            {"degrees", 1},

            {"rad", 180 / M_PI},
            {"radian", 180 / M_PI},
            {"radians", 180 / M_PI},
        };

        return mapping;
    }

    NumericalMapping &METER_PER_SECOND()
    {
        static NumericalMapping mapping = {
            {"m/s", 1},
            {"mps", 1},
            {"meterpersecond", 1},
            {"meter_per_second", 1},

            {"km/h", 0.277778},
            {"kmph", 0.277778},
            {"kilometerperhour", 0.277778},
            {"kilometer_per_hour", 0.277778},

            {"kn", 0.514444},
            {"kt", 0.514444},
            {"knot", 0.514444},
            {"knots", 0.514444},
        };

        return mapping;
    }
}

bool ValueParser::try_get_categorical_value(CategoricalUnit &unit, uint32_t &value)
{
    if (!cbor_value_is_text_string(&this->cbor_value))
        return false;

    string str;
    if (cbor_value_get_string_lower(&this->cbor_value, &str) != CborNoError)
        return false;

    auto mapping = unit();
    auto result = mapping.find(str);
    if (result == mapping.end())
        return false;

    value = result->second;
    return true;
}

bool ValueParser::try_get_numerical_value(NumericalUnit &unit, float &value)
{
    if (cbor_value_is_number(&this->cbor_value))
        return cbor_value_get_number(&this->cbor_value, &value) == CborNoError;

    if (cbor_value_is_text_string(&this->cbor_value))
    {
        string str;
        if (cbor_value_get_string_lower(&this->cbor_value, &str) != CborNoError)
            return false;

        size_t pos = 0;
        value = stof(str, &pos);
        str.erase(0, pos);

        auto mapping = unit();
        auto result = mapping.find(str);
        if (result == mapping.end())
            return false;

        value *= result->second;
        return true;
    }

    if (cbor_value_is_map(&this->cbor_value))
    {
        CborValue element;
        if (cbor_value_map_find_value(&this->cbor_value, "value", &element) != CborNoError)
            return false;

        if (!cbor_value_is_number(&element))
            return false;

        if (cbor_value_get_number(&this->cbor_value, &value) != CborNoError)
            return false;

        if (cbor_value_map_find_value(&this->cbor_value, "unit", &element) != CborNoError)
            return false;

        if (!cbor_value_is_text_string(&element))
            return false;

        string str;
        if (cbor_value_get_string_lower(&element, &str) != CborNoError)
            return false;

        auto mapping = unit();
        auto result = mapping.find(str);
        if (result == mapping.end())
            return false;

        value *= result->second;
        return true;
    }

    return false;
}
