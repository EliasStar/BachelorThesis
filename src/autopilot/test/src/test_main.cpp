#include <unity.h>

#include "loader/test_parsers.hpp"
#include "loader/test_conditions.hpp"
#include "loader/test_states.hpp"
#include "loader/test_profiles.hpp"
#include "runtime/test_state_machine_runtime.hpp"
#include "runtime/test_autopilot_runtime.hpp"
#include "test_autopilot.hpp"

void setUp()
{
    loader_parsers_setup();
    loader_conditions_setup();
    loader_states_setup();
    loader_profiles_setup();

    state_machine_runtime_setup();
    autopilot_runtime_setup();

    autopilot_setup();
}
