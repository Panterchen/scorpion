#ifndef CARTESIAN_ABSTRACTIONS_COST_SATURATION_H
#define CARTESIAN_ABSTRACTIONS_COST_SATURATION_H

#include "flaw_search.h"
#include "refinement_hierarchy.h"
#include "split_selector.h"
#include "regression_strategy.h"
#include "extension_strategy.h"

#include <memory>
#include <vector>

namespace utils {
class CountdownTimer;
class Duration;
class RandomNumberGenerator;
class LogProxy;
}

namespace cartesian_abstractions {
class CartesianHeuristicFunction;
enum class DotGraphVerbosity;
class SubtaskGenerator;
class ExtensionStrategy;
class RegressionStrategy;

/*
  Get subtasks from SubtaskGenerators, reduce their costs by wrapping
  them in ModifiedOperatorCostsTasks, compute Abstractions, move
  RefinementHierarchies from Abstractions to
  CartesianHeuristicFunctions, allow extracting
  CartesianHeuristicFunctions into AdditiveCartesianHeuristic.
*/
class CostSaturation {
    const std::vector<std::shared_ptr<SubtaskGenerator>> subtask_generators;
    const std::shared_ptr<ExtensionStrategy> extension_strategy;
    const std::shared_ptr<RegressionStrategy> regression_strategy;
    const int max_states;
    const int max_transitions;
    const double max_time;
    const bool use_general_costs;
    const bool verify_transitions_debug;
    const bool prune_non_induced_transitions;
    const bool direct_deviation_pruning;
    const PickFlawedAbstractState pick_flawed_abstract_state;
    const PickSplit pick_split;
    const PickSplit tiebreak_split;
    const int max_concrete_states_per_abstract_state;
    const int max_state_expansions;
    const TransitionRepresentation transition_representation;
    const GoalProcessing goal_processing;
    const int memory_padding_mb;
    utils::RandomNumberGenerator &rng;
    utils::LogProxy &log;
    const cartesian_abstractions::DotGraphVerbosity dot_graph_verbosity;

    void (*fast_downward_new_handler)();
    std::vector<CartesianHeuristicFunction> heuristic_functions;
    std::vector<int> remaining_costs;
    int num_states;
    int num_transitions;

    void reset(const TaskProxy &task_proxy);
    void reduce_remaining_costs(const std::vector<int> &saturated_costs);
    std::shared_ptr<AbstractTask> get_remaining_costs_task(
        std::shared_ptr<AbstractTask> &parent) const;
    bool state_is_dead_end(const State &state) const;
    void build_abstractions(
        const std::vector<std::shared_ptr<AbstractTask>> &subtasks,
        const utils::CountdownTimer &timer,
        const std::function<bool()> &should_abort);
    void print_statistics(utils::Duration init_time) const;

public:
    CostSaturation(
        const std::vector<std::shared_ptr<SubtaskGenerator>> &subtask_generators,
        const std::shared_ptr<ExtensionStrategy> &extension_strategy,
        const std::shared_ptr<RegressionStrategy> &regression_strategy,
        int max_states, int max_transitions, double max_time,
        bool use_general_costs, bool verify_transitions_debug,
        bool prune_non_induced_transitions,
        bool direct_deviation_pruning,
        PickFlawedAbstractState pick_flawed_abstract_state,
        PickSplit pick_split, PickSplit tiebreak_split,
        int max_concrete_states_per_abstract_state, int max_state_expansions,
        TransitionRepresentation transition_representation,
        GoalProcessing goal_processing,
        int memory_padding_mb, utils::RandomNumberGenerator &rng,
        utils::LogProxy &log, DotGraphVerbosity dot_graph_verbosity);

    std::vector<CartesianHeuristicFunction> generate_heuristic_functions(
        const std::shared_ptr<AbstractTask> &task);
};

extern int get_subtask_limit(int limit, int used, int remaining_subtasks);
extern std::vector<int> compute_saturated_costs(
    const Abstraction &abstraction, const std::vector<int> &h_values,
    bool use_general_costs);
}

#endif
