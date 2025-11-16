#pragma once

#include <cstdint>

enum struct AutopilotCategoricalInput : uint8_t
{
    POINT_OF_SAIL, // PointOfSail

    WINDWARD_SIDE, // BoatSide
    LEEWARD_SIDE,  // BoatSide

    HULLS_ABOVE_WATER, // HullsAboveWater

    CREW_TRIGGER, // uint32_t
};

enum struct AutopilotNumericalInput : uint8_t
{
    HEADING,    // degrees [0, 360)
    BOAT_SPEED, // meters/second

    COURSE_OVER_GROUND, // degrees [0, 360)
    SPEED_OVER_GROUND,  // meters/second

    APPARENT_WIND_ANGLE, // degrees [0, 180)
    APPARENT_WIND_SPEED, // meters/second

    TRUE_WIND_ANGLE, // degrees [0, 180)
    TRUE_WIND_SPEED, // meters/second

    PITCH, // degrees [-180, 180)
    ROLL,  // degrees [-180, 180)

    MAST_ANGLE, // degrees [-180, 180)
};
