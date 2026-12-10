#ifndef CARTESIAN_ABSTRACTIONS_TRANSITION_REWIRER_H
#define CARTESIAN_ABSTRACTIONS_TRANSITION_REWIRER_H

#include "extension_strategy.h"
#include "types.h"
#include "utils.h"

#include "../utils/collections.h"

#include <cassert>
#include <deque>
#include <vector>

struct FactPair;
class OperatorsProxy;
class VariablesProxy;
class TaskProxy;

namespace cartesian_abstractions {
class ExtensionStrategy;
class VariableDependencies;

class TransitionRewirer {

    const VariablesProxy vars;
    const VariableHelper var_helper;
    std::unique_ptr<ExtensionStrategyInstance> extension_strategy_instance;
    std::unique_ptr<ExtensionStrategyInstance> pruning_extension_strategy_instance;

    const std::vector<std::vector<FactPair>> preconditions_by_operator;
    const std::vector<std::vector<FactPair>> postconditions_by_operator;
    // derived precondition per operator
    std::vector<std::vector<FactPair>> derived_pre_per_op;

    const std::shared_ptr<const VariableDependencies> variable_dependencies;

    const bool verify_transitions_debug;
    const bool task_has_axioms;

    int get_precondition_value(int op_id, int var) const;
    int get_postcondition_value(int op_id, int var) const;

    void rewire_incoming_transitions(
        std::deque<Transitions> &incoming, std::deque<Transitions> &outgoing,
        const AbstractStates &states, int v_id, const AbstractState &v1,
        const AbstractState &v2, int var, const std::pair<bool, bool> &cons,
        utils::LogProxy &log) const;
    void rewire_outgoing_transitions(
        std::deque<Transitions> &incoming, std::deque<Transitions> &outgoing,
        const AbstractStates &states, int v_id, const AbstractState &v1,
        const AbstractState &v2, int var, const std::pair<bool, bool> &cons,
        utils::LogProxy &log) const;
    CartesianSet update_cartesian_set(const CartesianSet &a, int op_id) const;
    CartesianSet intersect_cartesian_sets_on_basics(const CartesianSet &a,
        const CartesianSet &b) const;
    void intersect_on_basics_inplace(CartesianSet &a,
        const CartesianSet &b) const;
    bool conflict_derived_domains(
        const CartesianSet &a, int op_id, const CartesianSet &b,
        int var_id) const;
    bool precondition_derived_conflict(
        const CartesianSet &a, int op_id, int var_id) const;

    bool explicit_transition_check(
        const AbstractState &source, const AbstractState &target, int op) const;
    void verify_rewiring_incoming(
        const AbstractState &u, const AbstractState &v1,
        const AbstractState &v2, int op_id, bool added_u_v1, bool added_u_v2,
        std::pair<bool, bool> cons) const;
    void verify_rewiring_outgoing(
        const AbstractState &w, const AbstractState &v1,
        const AbstractState &v2, int op_id, bool added_v1_w, bool added_v2_w,
        std::pair<bool, bool> cons) const;
    void verify_rewiring_loops(
        const AbstractState &v1, const AbstractState &v2, int op_id,
        bool added_loop_v1, bool added_loop_v2, bool added_v1_v2,
        bool added_v2_v1, std::pair<bool, bool> cons) const;

public:
    explicit TransitionRewirer(const TaskProxy &task,
        const std::shared_ptr<ExtensionStrategy> &extension_strategy,
        const std::shared_ptr<const VariableDependencies> &variable_dependencies,
        bool verify_transitions_debug);

    void rewire_transitions(
        std::deque<Transitions> &incoming, std::deque<Transitions> &outgoing,
        const AbstractStates &states, int v_id, const AbstractState &v1,
        const AbstractState &v2, int var, const std::pair<bool, bool> &cons,
        utils::LogProxy &log) const;

    void rewire_loops(
        std::deque<Loops> &loops, std::deque<Transitions> &incoming,
        std::deque<Transitions> &outgoing, int v_id, const AbstractState &v1,
        const AbstractState &v2, int var, const std::pair<bool, bool> &cons,
        utils::LogProxy &log) const;

    const std::vector<FactPair> &get_preconditions(int op_id) const {
        assert(utils::in_bounds(op_id, preconditions_by_operator));
        return preconditions_by_operator[op_id];
    }
    const std::vector<FactPair> &get_postconditions(int op_id) const {
        assert(utils::in_bounds(op_id, postconditions_by_operator));
        return postconditions_by_operator[op_id];
    }

    const std::vector<Facts> &get_preconditions() const {
        return preconditions_by_operator;
    }
    const std::vector<Facts> &get_postconditions() const {
        return postconditions_by_operator;
    }

    const std::pair<std::vector<int>,std::vector<int>> &get_var_dependencies(int var_id) const {
        return variable_dependencies->get(var_id);
    }

    int get_num_operators() const;
    std::pair<bool, bool> consistency_check(
        const AbstractState &v1, const AbstractState &v2, int var) const;
    /*
        Return true if the precise extension proves that tested transition
        is non-induced (i.e. no concrete state in source has an op target-
        state in target)
     */
    bool is_non_induced(const AbstractState &source, int op_id,
        const AbstractState &target) const;
    bool is_non_induced(const AbstractState &source, int op_id,
        const AbstractState &target,
        ExtensionStrategyInstance &extension) const;

};
}

#endif
