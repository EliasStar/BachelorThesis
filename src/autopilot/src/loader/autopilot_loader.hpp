#pragma once

#include <memory>
#include <string>
#include <unordered_map>

#include <cbor.h>

#include "autopilot_result.hpp"
#include "config/autopilot_config.hpp"
#include "state_machine_loader.hpp"

using namespace std;

class AutopilotLoader
{
public:
    AutopilotResult load_autopilot_config(const CborValue &value, AutopilotConfig &config);

private:
    // maps the name of avg used in the config, e.g. "upwind_5s_avg", to its (numerical) input type
    unordered_map<string, pair<AverageId, AutopilotNumericalInput>> average_name_to_id_and_input;

    // vector in which the loader collects the averages defined in the config
    vector<AverageDefinition> averages;

    vector<string> crew_trigger_names;

    // Used to load transition conditions
    unique_ptr<ConditionLoader> condition_loader;

    // Maps from a state machine name, e.g. "@auto" or "@maneuvers/tack", to its StateMachineId.
    unordered_map<string, StateMachineId> state_machine_name_to_id;

    /**
     * A vector of state machine loaders which are used to load the individual
     * upwind, downwind and standby state machines, as well as those contained in maneuvers
     */
    vector<StateMachineLoader> state_machine_loaders;

    // Called after the whole config has been loaded.
    void reset();

    AutopilotResult load_averages(const CborValue &averages_value);
    AutopilotResult load_crew_triggers(const CborValue &crew_triggers_value);
    AutopilotResult load_predefined_modes(const CborValue &maneuvers_value);
    AutopilotResult load_maneuvers(const CborValue &maneuvers_value);
};
