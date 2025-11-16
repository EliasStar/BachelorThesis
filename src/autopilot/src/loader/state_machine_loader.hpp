#pragma once

#include <optional>
#include <string>
#include <unordered_map>

#include <cbor.h>

#include "autopilot_result.hpp"
#include "config/state_machine_definition.hpp"
#include "condition_loader.hpp"

class StateMachineLoader
{
public:
    StateMachineLoader(ConditionLoader &condition_loader);

    // loads the entire state machine which can be retrieved with get_state_machine() later
    AutopilotResult load_state_machine(const CborValue &value);

    // tries to add transitions to the transition list that go to maneuvers instead of a state within the same layer.
    AutopilotResult insert_external_transitions(const unordered_map<string, StateMachineId> &external_name_to_id);

    // returns the loaded StateMachineDefinition via reference. load_state_machine() needs to be called first
    AutopilotResult get_state_machine(StateMachineDefinition &state_machine);

private:
    using TransitionFixupList = vector<pair<string, TransitionId>>;

    /**
     * Represents a group of states with the same parent, i.e. one level.
     */
    struct LayerNode
    {
        enum
        {
            INITIAL = 0,
            NAMED,
            UNNAMED
        } type;

        StateId parent_state;
        vector<StateId> state_ids;
        vector<LayerNode> sub_layers;

        StateId initial_state;                 // named only
        vector<TransitionId> when_transitions; // unnamed only
    };

    // Used to load transition conditions
    ConditionLoader &condition_loader;

    // "global" states and transitions
    vector<StateDefinition> states;

    // all transitions in the config
    vector<TransitionDefinition> transitions;

    /*
     * Used to store transitions within a layer.
     *
     * Each entry consists of the target state name and the ID of a transition
     * that has not yet had its target set (i.e., an incomplete transition definition).
     *
     * This list is populated by load_transitions and later used in load_states to resolve
     * and assign the correct target states for each transition.
     */
    TransitionFixupList external_transition_fixups;

    // get passed down the tree so that outputs can be made relative to parent outputs (and bc child states inherit parent outputs)
    LayerNode initial_layer;

    // called after the state machine has been loaded
    void reset();

    // used to load a states map or array.
    AutopilotResult load_states(const CborValue &states_value, LayerNode &layer);

    AutopilotResult load_named_states(const CborValue &states_value, LayerNode &layer);
    AutopilotResult load_unnamed_states(const CborValue &states_value, LayerNode &layer);

    AutopilotResult load_outputs(const CborValue &outputs_value, StateDefinition &state);
    AutopilotResult load_transitions(const CborValue &transitions_value, StateDefinition &state, TransitionFixupList &transition_fixups);

    // flattens the entire hierarchy of nested states represented by the layers.
    AutopilotResult flatten_layer(const LayerNode &layer);
    AutopilotResult flatten_named_layer(const LayerNode &layer);
    AutopilotResult flatten_unnamed_layer(const LayerNode &layer);
};
