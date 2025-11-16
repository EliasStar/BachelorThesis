#pragma once

#include <cstdint>

enum struct AutopilotNumericalOutput : uint8_t
{
    FOIL_RAKE_WINDWARD, // degrees [-2, 4]
    FOIL_RAKE_LEEWARD,  // degrees [-2, 4]

    RUDDER_RAKE_WINDWARD, // degrees [-6, 6]
    RUDDER_RAKE_LEEWARD,  // degrees [-6, 6]
};
