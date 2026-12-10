#ifndef COST_SATURATION_CARTESIAN_ABSTRACTION_GENERATOR_H
#define COST_SATURATION_CARTESIAN_ABSTRACTION_GENERATOR_H

#include "abstraction_generator.h"

#include "../cartesian_abstractions/types.h"

#include <memory>
#include <vector>

namespace cartesian_abstractions {
class Abstraction;
enum class DotGraphVerbosity;
enum class PickFlawedAbstractState;
enum class PickSplit;
class SubtaskGenerator;
enum class TransitionRepresentation;
enum class GoalProcessing;
class ExtensionStrategy;
class RegressionStrategy;
}

namespace utils {
class CountdownTimer;
class RandomNumberGenerator;
}

namespace cost_saturation {
class CartesianAbstractionGenerator : public AbstractionGenerator {
    const std::vector<std::shared_ptr<cartesian_abstractions::SubtaskGenerator>>
        subtask_generators;
    const std::shared_ptr<cartesian_abstractions::ExtensionStrategy> extension_strategy;
    const std::shared_ptr<cartesian_abstractions::RegressionStrategy> regression_strategy;
    const int max_states;
    const int max_transitions;
    const double max_time;
    const bool verify_transitions_debug;
    const bool prune_non_induced_transitions;
    const bool direct_deviation_pruning;
    const cartesian_abstractions::TransitionRepresentation
        transition_representation;
    const cartesian_abstractions::GoalProcessing goal_processing;
    const cartesian_abstractions::PickFlawedAbstractState
        pick_flawed_abstract_state;
    const cartesian_abstractions::PickSplit pick_split;
    const cartesian_abstractions::PickSplit tiebreak_split;
    const int max_concrete_states_per_abstract_state;
    const int max_state_expansions;
    const int extra_memory_padding_mb;
    const std::shared_ptr<utils::RandomNumberGenerator> rng;
    const cartesian_abstractions::DotGraphVerbosity dot_graph_verbosity;

    int num_states;
    int num_transitions;

    bool has_reached_resource_limit(const utils::CountdownTimer &timer) const;

    void build_abstractions_for_subtasks(
        const std::vector<std::shared_ptr<AbstractTask>> &subtasks,
        const utils::CountdownTimer &timer, Abstractions &abstractions);

public:
    CartesianAbstractionGenerator(
        const std::vector<
            std::shared_ptr<cartesian_abstractions::SubtaskGenerator>>
            &subtasks,
        const std::shared_ptr<cartesian_abstractions::ExtensionStrategy> &extension_strategy,
        const std::shared_ptr<cartesian_abstractions::RegressionStrategy> &regression_strategy,
        int max_states, int max_transitions, double max_time,
        bool verify_transitions_debug,
        bool prune_non_induced_transitions,
        bool direct_deviation_pruning,
        cartesian_abstractions::PickFlawedAbstractState
            pick_flawed_abstract_state,
        cartesian_abstractions::PickSplit pick_split,
        cartesian_abstractions::PickSplit tiebreak_split,
        int max_concrete_states_per_abstract_state, int max_state_expansions,
        cartesian_abstractions::TransitionRepresentation
            transition_representation,
        cartesian_abstractions::GoalProcessing goal_processing,
        int memory_padding, int random_seed,
        cartesian_abstractions::DotGraphVerbosity dot_graph_verbosity,
        utils::Verbosity verbosity);

    Abstractions generate_abstractions(
        const std::shared_ptr<AbstractTask> &task,
        DeadEnds *dead_ends) override;
};
}

#endif
