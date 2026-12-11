#include "flaw_search.h"

#include "abstract_state.h"
#include "abstraction.h"
#include "extension_strategy.h"
#include "extension_strategy_coi.h"
#include "extension_strategy_hybrid.h"
#include "extension_strategy_uncertainty.h"
#include "flaw.h"
#include "regression_strategy.h"
#include "shortest_paths.h"
#include "split_selector.h"
#include "transition_system.h"
#include "utils.h"

#include "../state_registry.h"
#include "../task_proxy.h"

#include "../plugins/plugin.h"
#include "../task_utils/successor_generator.h"
#include "../task_utils/task_properties.h"
#include "../utils/countdown_timer.h"
#include "../utils/memory.h"
#include "../utils/rng.h"

#include <algorithm>
#include <bits/locale_facets_nonio.h>

using namespace std;

namespace cartesian_abstractions {
int FlawSearch::get_abstract_state_id(const State &state) const {
    return abstraction.get_abstract_state_id(state);
}

Cost FlawSearch::get_h_value(int abstract_state_id) const {
    return shortest_paths.get_64bit_goal_distance(abstract_state_id);
}

OptimalTransitions FlawSearch::get_f_optimal_transitions(
    int abstract_state_id) const {
    return shortest_paths.get_optimal_transitions(
        abstraction, abstract_state_id);
}

void FlawSearch::add_flaw(int abs_id, const State &state) {
    assert(abstraction.get_state(abs_id).includes(state));

    if (log.is_at_least_debug()) {
        log << "Add flaw abs:" << abs_id << " conc:" << state.get_id() << endl;
    }

    // We limit the number of concrete states we consider per abstract state.
    // For a new abstract state (with a potentially unseen h-value),
    // this if-statement is never true.
    if (flawed_states.num_concrete_states(abs_id) >=
        max_concrete_states_per_abstract_state) {
        return;
    }

    Cost h = get_h_value(abs_id);
    if (pick_flawed_abstract_state == PickFlawedAbstractState::MIN_H &&
        !retry_on_stall) {
        if (best_flaw_h > h) {
            flawed_states.clear();
        }
        if (best_flaw_h >= h) {
            best_flaw_h = h;
            flawed_states.add_state(abs_id, state, h);
        }
    } else if (pick_flawed_abstract_state == PickFlawedAbstractState::MAX_H &&
        !retry_on_stall) {
        if (best_flaw_h < h) {
            flawed_states.clear();
        }
        if (best_flaw_h <= h) {
            best_flaw_h = h;
            flawed_states.add_state(abs_id, state, h);
        }
    } else {
        assert(
            retry_on_stall ||
            pick_flawed_abstract_state == PickFlawedAbstractState::RANDOM ||
            pick_flawed_abstract_state == PickFlawedAbstractState::FIRST ||
            pick_flawed_abstract_state == PickFlawedAbstractState::BATCH_MIN_H);
        flawed_states.add_state(abs_id, state, h);
    }
}

void FlawSearch::initialize() {
    ++num_searches;
    last_refined_flawed_state = FlawedState::no_state;
    best_flaw_h = (pick_flawed_abstract_state == PickFlawedAbstractState::MAX_H)
                      ? 0
                      : INF_COSTS;
    assert(open_list.empty());
    assert(flawed_states.empty());
    state_registry = make_unique<StateRegistry>(task_proxy);
    search_space = make_unique<SearchSpace>(*state_registry, silent_log);
    const State &initial_state = state_registry->get_initial_state();
    SearchNode node = search_space->get_node(initial_state);
    node.open_initial();
    cached_abstract_state_ids = make_unique<PerStateInformation<int>>(MISSING);
    (*cached_abstract_state_ids)[initial_state] =
        abstraction.get_initial_state().get_id();
    open_list.push(initial_state.get_id());
}

SearchStatus FlawSearch::step() {
    if (open_list.empty()) {
        // Completely explored f-optimal state space.
        return FAILED;
    }
    StateID id = open_list.top();
    open_list.pop();
    State s = state_registry->lookup_state(id);
    SearchNode node = search_space->get_node(s);
    assert(!node.is_closed());
    node.close();
    assert(!node.is_dead_end());
    ++num_overall_expanded_concrete_states;
    bool is_goal = task_properties::is_goal_state(task_proxy, s);

    if (is_goal &&
    // if (task_properties::is_goal_state(task_proxy, s) &&
        pick_flawed_abstract_state != PickFlawedAbstractState::MAX_H) {
        return SOLVED;
    }

    bool found_flaw = false;
    int abs_id = (*cached_abstract_state_ids)[s];
    assert(abs_id == get_abstract_state_id(s));

    if (abstraction.get_goals().count(abs_id) && !is_goal) {
        // !task_properties::is_goal_state(task_proxy, s)) {
        add_flaw(abs_id, s);
        found_flaw = true;
        if (log.is_at_least_debug()) {
            log << "Goal Flaw on abs state #" << abs_id
                << " in s = " << s.get_id() << endl;
        }
        if (pick_flawed_abstract_state == PickFlawedAbstractState::FIRST) {
            return FAILED;
        }
    }
    // Check for each transition if the operator is applicable or if there is a
    // deviation.
    for (auto &pair : get_f_optimal_transitions(abs_id)) {
        if (!utils::extra_memory_padding_is_reserved()) {
            return TIMEOUT;
        }

        int op_id = pair.first;
        const vector<int> &targets = pair.second;

        OperatorProxy op = task_proxy.get_operators()[op_id];

        if (!task_properties::is_applicable(op, s)) {
            // Applicability flaw
            if (!found_flaw) {
                add_flaw(abs_id, s);
                found_flaw = true;
                if (log.is_at_least_debug()) {
                    log << "Applicability Flaw on abs state #" << abs_id <<
                        " in s = " << s.get_id() << " with operator " <<
                            op_id << endl;
                }
            }
            if (pick_flawed_abstract_state == PickFlawedAbstractState::FIRST) {
                return FAILED;
            }
            continue;
        }

        State succ_state = state_registry->get_successor_state(s, op);
        SearchNode succ_node = search_space->get_node(succ_state);
        assert(!succ_node.is_dead_end());

        for (int target : targets) {
            if (!abstraction.get_state(target).includes(succ_state)) {
                // Deviation flaw
                if (!found_flaw) {
                    add_flaw(abs_id, s);
                    found_flaw = true;
                    if (log.is_at_least_debug()) {
                        log << "Deviation Flaw on abs state #" << abs_id <<
                        " in s = " << s.get_id() << " with operator " <<
                            op_id << " to concrete succ " << succ_state.get_id() <<
                                " not contained in abstract target " << target
                        << endl;
                    }
                }
                if (pick_flawed_abstract_state ==
                    PickFlawedAbstractState::FIRST) {
                    return FAILED;
                }
            } else if (succ_node.is_new()) {
                // No flaw
                (*cached_abstract_state_ids)[succ_state] = target;
                succ_node.open_new_node(node, op, op.get_cost());
                open_list.push(succ_state.get_id());

                if (pick_flawed_abstract_state ==
                    PickFlawedAbstractState::FIRST) {
                    // Only consider one successor.
                    break;
                }
            }
        }
        if (pick_flawed_abstract_state == PickFlawedAbstractState::FIRST) {
            // Only consider one successor as in the legacy variant.
            break;
        }
    }
    return IN_PROGRESS;
}

static void add_split(vector<vector<Split>> &splits, Split &&new_split) {
    vector<Split> &var_splits = splits[new_split.var_id];
    bool is_duplicate = false;
    for (auto &old_split : var_splits) {
        if (old_split == new_split) {
            is_duplicate = true;
            old_split.count += new_split.count;
            break;
        }
    }
    if (!is_duplicate) {
        var_splits.push_back(move(new_split));
    }
}

static vector<int> get_unaffected_variables(
    const OperatorProxy &op, VariablesProxy vars) {
    vector<bool> affected(vars.size(), false);
    for (EffectProxy effect : op.get_effects()) {
        FactPair fact = effect.get_fact().get_pair();
        affected[fact.var] = true;
    }
    for (FactProxy precondition : op.get_preconditions()) {
        FactPair fact = precondition.get_pair();
        affected[fact.var] = true;
    }
    vector<int> unaffected_vars;
    unaffected_vars.reserve(vars.size());
    for (size_t var = 0; var < vars.size(); ++var) {
        if (!affected[var] && !vars[var].is_derived()) {
            unaffected_vars.push_back(var);
        }
    }
    return unaffected_vars;
}

// bool FlawSearch::add_candidates_for_basic_targets(
//     const std::vector<AxiomSplitTarget> &targets, int count,
//     const AbstractState &abs_state, std::vector<std::vector<Split>> &splits,
//     const AbstractState &target_abs_state) const {
//     /* If a split cannot be found on a derived variable, we try to split on
//      * a basic variable it depends on.
//      * targets contains the list of basic variable facts that trigger the
//      * relevant derived variable value
//      * force is true, if we want to split s.t. we force the triggering of
//      * the axiom after the split
//      * force is false, if we want to split s.t. the axiom does not trigger
//      * after the split
//      */
//     bool found_split = false;
//     for (const AxiomSplitTarget &target : targets) {
//         int bv = target.fact.var;
//         if (log.is_at_least_debug()) {
//             log << "  candidate target: var=" << bv << " value=" << target.fact.value
//          << " abs_state.contains=" << abs_state.contains(bv, target.fact.value)
//          << " count(bv)=" << abs_state.get_cartesian_set().count(bv) << endl;
//         }
//         if (!abs_state.contains(bv, target.fact.value)) {
//             // we cannot split on the target pair, if the abstract state
//             // does not contain it.
//             continue;
//         }
//         if (target.force) {
//             int other = -1;
//             bool used_target_aligned = false;
//             for (int val = 0; val < domain_sizes[bv]; ++val) {
//                 // Try finding a value allowed in both abs and target_abs
//                 if (val != target.fact.value && abs_state.contains(bv, val)
//                     && target_abs_state.contains(bv, val)) {
//                     // we terminate as soon as we find any value other than the
//                     // target in abs_state and target_abs_state (split possible)
//                     other = val;
//                     used_target_aligned = true;
//                     break;
//                     }
//             }
//             if (other == -1) {
//                 for (int val = 0; val < domain_sizes[bv]; ++val) {
//                     // Fallback: any target independent value
//                     if (val != target.fact.value && abs_state.contains(bv, val)) {
//                         // we terminate as soon as we find any value other than the
//                         // target in abs_state (split possible)
//                         other = val;
//                         break;
//                     }
//                 }
//             }
//             if (other == -1) continue;
//             if (log.is_at_least_debug()) {
//                 log << "  force-split bv=" << bv << " other=" << other
//                     << " target_aligned=" << used_target_aligned << endl;
//             }
//             add_split(splits, Split(abs_state.get_id(), bv, other,
//                 {target.fact.value}, count));
//         } else {
//             vector<int> wanted;
//             bool used_target_aligned = false;
//             for (int val = 0; val < domain_sizes[bv]; ++val) {
//                 if (val != target.fact.value && abs_state.contains(bv, val)
//                     && target_abs_state.contains(bv, val)) {
//                     used_target_aligned = true;
//                     wanted.push_back(val);
//                     }
//             }
//             if (wanted.empty()) {
//                 for (int val = 0; val < domain_sizes[bv]; ++val) {
//                     if (val != target.fact.value && abs_state.contains(bv, val)) {
//                         wanted.push_back(val);
//                     }
//                 }
//             }
//             if (wanted.empty()) continue;
//             if (log.is_at_least_debug()) {
//                 log << "  force-split bv=" << bv << " wanted=" << wanted
//                     << " target_aligned=" << used_target_aligned << endl;
//             }
//             add_split(splits, Split(abs_state.get_id(), bv, target.fact.value,
//                 move(wanted), count));
//         }
//         found_split = true;
//     }
//     return found_split;
// }
//
// void FlawSearch::add_axiom_fallback_candidates(
//     const AbstractState &abs_state, const AbstractState &target_abs_state,
//     int var, int bad_value, int count,
//     std::vector<std::vector<Split>> &splits) const {
//     if (log.is_at_least_debug()) {
//         log << "try splitting on basic targets for pair " << var << "=" << bad_value << endl;
//     }
//     bool found_split = add_candidates_for_basic_targets( //TODO: rename targets in this context...
//         variable_dependencies->get_basic_targets(var, bad_value, false), count,
//         abs_state, splits, target_abs_state);
//     if (log.is_at_least_debug()) log << "split successful ? " << found_split << endl;
// }

bool FlawSearch::is_deviation_non_induced(
    const AbstractState &source, int op_id, const AbstractState &target) const {
    assert(deviation_verification_extension_instance);
    return transition_rewirer.is_non_induced(source, op_id, target,
        *deviation_verification_extension_instance);
}

bool FlawSearch::add_basic_dependency_splits(
    const AbstractState &abs_state, const State &s,
    const vector<int> &derived_vars, const vector<int> &unaffected_vars,
    vector<vector<Split>> &splits) const {
    assert(is_sorted(unaffected_vars.begin(), unaffected_vars.end()));
    /*
      Fallback for a deviation flaw <s, a \ c'> if s is in c.
      For each deviating derived variable v, collect the set I_B(v) of bv
      in bcoi(v) where bv is not fixed in a (i.e. where |a[bv]| > 1).
      If I_B(v) is empty for one v, the transition is non-induced and we can
      prune instead of splitting.
      Else we select v with min(|I_B(v)|) and collect the splits such that a is
      split into {s[bv]} (the child c' containing s) and a[bv] \ {s[bv]}.
    */
    vector<int> best_candidates;
    bool has_best = false;
    for (int v : derived_vars) {
        vector<int> candidates;
        for (int bv : variable_dependencies->get_basic_dependencies(v)) {
            if (abs_state.get_cartesian_set().count(bv) > 1 &&
                binary_search(unaffected_vars.begin(), unaffected_vars.end(),bv)) {
                candidates.push_back(bv);
            }
        }
        sort(candidates.begin(), candidates.end());
        candidates.erase(unique(candidates.begin(), candidates.end()), candidates.end());
        if (candidates.empty()) {
            // dependies fixed for one deviating var -> transition
            // is non induced and can be pruned.
            return false;
        }
        if (!has_best || candidates.size() < best_candidates.size()) {
            best_candidates = move(candidates);
            has_best = true;
        }
    }

    // sort(candidates.begin(), candidates.end());
    // candidates.erase(unique(candidates.begin(), candidates.end()), candidates.end());
    // if (candidates.empty()) {
    //     return false;
    // }

    for (int bv : best_candidates) {
        int value = s[bv].get_value();
        assert(abs_state.contains(bv, value));
        vector<int> wanted;
        for (int val = 0; val < domain_sizes[bv]; ++val) {
            if (val != value && abs_state.contains(bv, val)) {
                wanted.push_back(val);
            }
        }
        assert(!wanted.empty());
        add_split(splits, Split(abs_state.get_id(), bv, value, move(wanted), 1));
    }
    return true;
}

void FlawSearch::get_deviation_splits(
    const AbstractState &abs_state, const CompactFactMap &fact_count,
    const AbstractState &target_abs_state, int op_id,
    const vector<int> &unaffected_variables,
    const vector<DeviatingState> &deviating_states,
    vector<vector<Split>> &splits, bool &prune_transition) const {
    /*
      For each fact in the concrete state that is not contained in the
      target abstract state, loop over all values in the domain of the
      corresponding variable. The values that are in both the current and
      the target abstract state are the "wanted" ones, i.e., the ones that
      we want to split off. This test can be specialized for applicability and
      deviation flaws. Here, we consider deviation flaws.

      Let the desired abstract transition be (a, o, t) and the deviation be
      (a, o, b). We distinguish three cases for each basic variable v:

      pre(o)[v] defined: no split possible since o is applicable in s.
      pre(o)[v] undefined, eff(o)[v] defined: no split possible since regression
      adds whole domain.
      pre(o)[v] and eff(o)[v] undefined: if s[v] \notin t[v],
      wanted = intersect(a[v], b[v]).

      For derived variables v we distinguish two cases (in naive regression):
      pre(o)[v] defined: no split possible since o is applicable in s.
      else: regr(t, o)[v] is approximated as the entire domain of v, so
      wanted = intersect(a[v], domain(v)) = a[v]

       deviating_states is empty iff the task has no derived variables.
       For each deviating state s with s in c = a ∩ regr(b, o) (no regular
       split separates s from c) we use an alternative method:
       I_B is the set of all basic dependencies for any deviating derived
       variable. We split on a basic variable in I_B, or, if I_B is empty,
       mark the transition for pruning.
    */
    assert(task_properties::has_axioms(task_proxy) == !deviating_states.empty());
    const bool has_derived = !deviating_states.empty();

    // wanted values of derived variables for which a direct split was added
    vector<vector<int>> direct_wanted;
    if (has_derived) {
        direct_wanted.resize(domain_sizes.size());
    }

    for (auto &[fact, count] : fact_count) {
        assert(count > 0);
        int var = fact.var;
        if (target_abs_state.contains(var, fact.value)) {
            continue;
        }
        // Case A: variable is not derived
        if (!task_proxy.get_variables()[var].is_derived()) {
            // Note: we could precompute the "wanted" vector, but not the split.
            vector<int> wanted;
            for (int value = 0; value < domain_sizes[var]; ++value) {
                if (abs_state.contains(var, value) &&
                    target_abs_state.contains(var, value)) {
                        wanted.push_back(value);
                    }
            }
            assert(!wanted.empty());
            add_split(
                splits,
                Split(abs_state.get_id(), var, fact.value, move(wanted), count));
            continue;
        }
        // Case B: variable is derived
        if (abs_state.get_cartesian_set().count(var) > 1) {
            vector<int> wanted = regression_strategy_instance->get_wanted_values(
                abs_state, target_abs_state, var, op_id);
            if (!wanted.empty() &&
                wanted.size() < static_cast<size_t>(abs_state.get_cartesian_set().count(var))) {
                direct_wanted[var] = wanted;   // Kopie vor dem move
                add_split(splits, Split(abs_state.get_id(), var, fact.value,
                                        move(wanted), count));
            }
        }
        // bool found_split_on_var = false;
        // if (log.is_at_least_debug()) {
        //     log << "direct split attempt on derived var=" << var << endl;
        //     log << "var domain size in abs_state: " << abs_state.get_cartesian_set().count(var);
        //     log << ", wanted="
        //         << regression_strategy_instance->get_wanted_values(abs_state, target_abs_state, var, op_id) << endl;
        // }
        // if (abs_state.get_cartesian_set().count(var) > 1) {
        //     // we ignore variables with |a[var]| = 1 -> unsplittable
        //     vector<int> wanted = regression_strategy_instance->get_wanted_values(abs_state, target_abs_state, var, op_id);
        //     if (!wanted.empty() && wanted.size() < static_cast<size_t>(abs_state.get_cartesian_set().count(var))) {
        //         /* We can only split on a derived variable if the wanted vector
        //          * is non-empty and if the wanted vector is strictly smaller
        //          * than the current variable domain in a */
        //         add_split(splits, Split(abs_state.get_id(), var, fact.value,
        //                                 move(wanted), count));
        //         found_split_on_var = true;
        //     }
        // }
        // if (!found_split_on_var) {
        //     if (log.is_at_least_debug()) log << "direct split unsuccessful, attempt fallback onto base variables" << endl;
        //     add_axiom_fallback_candidates(
        //         abs_state, target_abs_state, var, fact.value, count, splits);
        // }
    }

    if (!has_derived) {
        return;
    }

    // construct splits for derived variables where standard split was not possible
    vector<int> derived_vars;
    for (VariableProxy v : task_proxy.get_variables()) {
        if (v.is_derived()) derived_vars.push_back(v.get_id());
    }

    for (const DeviatingState &dev : deviating_states) {
        const State &s = dev.state;

        // Regular split on an unaffected basic variable => s not in c
        bool outside_c = any_of(
            unaffected_variables.begin(), unaffected_variables.end(),
            [&](int var) { return !target_abs_state.contains(var, s[var].get_value()); });

        vector<int> deviating_derived;   // V_D
        for (int v : derived_vars) {
            if (target_abs_state.contains(v, dev.succ_state[v].get_value())) continue;
            deviating_derived.push_back(v);
            const vector<int> &w = direct_wanted[v];
            if (!w.empty() && find(w.begin(), w.end(), s[v].get_value()) == w.end()) {
                outside_c = true;   // direct split separates s from wanted
            }
        }
        if (outside_c) continue;

        assert(!deviating_derived.empty());
        if (!add_basic_dependency_splits(
                abs_state, s, deviating_derived, unaffected_variables, splits)) {
            prune_transition = true;   // I_B is empty
        }
    }


}

void FlawSearch::get_goal_splits(
    const AbstractState &abs_state, const std::vector<State> &states,
    std::vector<std::vector<Split>> &splits) const {
    /*
      Goal Flaw: abs_state is an abstract goal state but the concrete states
      are not goal states. For each goal fact g = (var, goal_value)
      that is violated by some concrete state, we want to split off the
      violating value from the goal value.

      Basic variables: split (var, value) vs {goal_value}
      Note: we treat derived variables the same (split only on the goal value)
      and ignore dependencies on basic variables for now // TODO for later.
    */
    assert(abstraction.get_goals().count(abs_state.get_id()));
    for (FactProxy goal : task_proxy.get_goals()) {
        FactPair goal_fact = goal.get_pair();
        int var = goal_fact.var;

        vector<int> value_count(domain_sizes[var], 0);
        for (const State &state : states) {
            int value = state[var].get_value();
            if (value != goal_fact.value) {
                ++value_count[value];
            }
        }

        bool is_derived = task_proxy.get_variables()[var].is_derived();
        for (int value = 0; value < domain_sizes[var]; ++value) {
            int count = value_count[value];
            if (count == 0) {
                continue;
            }
            assert(abs_state.contains(var, value));

            if (!is_derived) {
                assert(abs_state.contains(var, goal_fact.value));
                add_split(
                    splits,
                    Split(abs_state.get_id(), var, value,
                          {goal_fact.value}, count));
                continue;
            }

            // Derived goal variable.
            if (abs_state.get_cartesian_set().count(var) > 1 &&
                abs_state.contains(var, goal_fact.value)) {
                add_split(
                    splits,
                    Split(abs_state.get_id(), var, value,
                          {goal_fact.value}, count));
                } else {
                    if (log.is_at_least_debug()) {
                        log << "goal split on derived var=" << var
                            << " not directly possible, fallback to base variables"
                            << endl;
                    }
                    // TODO: check if this happens, if so, add the fallback logic
                    // like in deviation flaws
                }
        }
    }

}

// TODO: Add comment about split considering multiple transitions.
unique_ptr<Split> FlawSearch::create_split(
    const vector<StateID> &state_ids, int abstract_state_id) {
    compute_splits_timer.resume();
    const AbstractState &abstract_state =
        abstraction.get_state(abstract_state_id);

    if (log.is_at_least_debug()) {
        log << endl;
        log << "Create split for abstract state " << abstract_state_id
            << " and " << state_ids.size() << " concrete states." << endl;
	}

    vector<vector<Split>> splits(task_proxy.get_variables().size());

    // Goal flaws: only relevant if the abstract state is a goal state.
    if (abstraction.get_goals().count(abstract_state_id)) {
        vector<State> non_goal_states;
        non_goal_states.reserve(state_ids.size());
        for (const StateID &state_id : state_ids) {
            State state = state_registry->lookup_state(state_id);
            assert(abstract_state.includes(state));
            if (!task_properties::is_goal_state(task_proxy, state)) {
                non_goal_states.push_back(state);
            }
        }
        if (!non_goal_states.empty()) {
            get_goal_splits(abstract_state, non_goal_states, splits);
        }
    }

    const bool has_derived = task_properties::has_axioms(task_proxy);
    // transitions that maybe pruned at a later time
    vector<StalledTransition> prunable_transitions;
    // (op, target) pairs with deviation flaw; cached if no split is found
    vector<StalledTransition> deviating_transitions;
    vector<State> states;
    states.reserve(state_ids.size());
    for (const StateID &state_id : state_ids) {
        states.push_back(state_registry->lookup_state(state_id));
        assert(abstract_state.includes(states.back()));
    }
    for (auto &pair : get_f_optimal_transitions(abstract_state_id)) {
        int op_id = pair.first;
        const vector<int> &targets = pair.second;
        OperatorProxy op = task_proxy.get_operators()[op_id];

        if (log.is_at_least_debug()) {
            log << "TransitionSystem raw outgoing from #" << abstract_state_id << " via op " << op_id << ": ";
            for (const Transition &t : abstraction.get_outgoing_transitions(abstract_state_id)) {
                log << "-> " << t.target_id << ", ";
            }
            log << endl;
            log << "op_id=" << op_id << " #targets=" << targets.size() << " targets=" << targets << endl;
        }

        // vector<State> states;
        // states.reserve(state_ids.size());
        // for (const StateID &state_id : state_ids) {
        //     states.push_back(state_registry->lookup_state(state_id));
        //     assert(abstract_state.includes(states.back()));
        // }

        vector<bool> applicable(states.size(), true);
        for (FactPair fact : abstraction.get_preconditions(op_id)) {
            vector<int> state_value_count(domain_sizes[fact.var], 0);
            for (size_t i = 0; i < states.size(); ++i) {
                const State &state = states[i];
                int state_value = state[fact.var].get_value();
                if (state_value != fact.value) {
                    // Applicability flaw
                    applicable[i] = false;
                    ++state_value_count[state_value];
                }
            }
            for (int value = 0; value < domain_sizes[fact.var]; ++value) {
                if (state_value_count[value] > 0) {
                    assert(value != fact.value);
                    add_split(
                        splits, Split(
                                    abstract_state_id, fact.var, value,
                                    {fact.value}, state_value_count[value]));
                }
            }
        }

        int num_vars = domain_sizes.size();
        vector<int> unaffected_variables =
            get_unaffected_variables(op, task_proxy.get_variables());

        phmap::flat_hash_map<int, CompactFactMap> fact_count_by_target;
        phmap::flat_hash_map<int, vector<DeviatingState>> deviating_states_by_target;
        for (size_t i = 0; i < states.size(); ++i) {
            if (!applicable[i]) {
                continue;
            }
            const State &state = states[i];
            assert(task_properties::is_applicable(op, state));
            State succ_state = state_registry->get_successor_state(state, op);

            bool target_hit = false;
            for (int target : targets) {
                if (!utils::extra_memory_padding_is_reserved()) {
                    return nullptr;
                }

                // At most one of the f-optimal targets can include the
                // successor state.
                if (!target_hit &&
                    abstraction.get_state(target).includes(succ_state)) {
                    // No flaw
                    target_hit = true;
                } else {
                    // Deviation flaw
                    if (log.is_at_least_debug()) {
                        log << "try to resolve deviation flaw for successor state :"
                        << succ_state.get_id() << " : ";
                        for (int var = 0; var < num_vars; ++var) {
                            log << "<" << var << "=" << succ_state[var].get_value() << ">, ";
                        }
                        log << endl;
                    }
                    assert(target != get_abstract_state_id(succ_state));
                    auto pos = fact_count_by_target.find(target);
                    if (pos == fact_count_by_target.end()) {
                        pos = fact_count_by_target.emplace_hint(
                            pos, target, CompactFactMap{});
                    }
                    CompactFactMap &fact_count = pos->second;
                    for (int var : unaffected_variables) {
                        int state_value = state[var].get_value();
                        ++fact_count[FactPair(var, state_value)];
                    }
                    // derived variables get counted in the successor states
                    for (VariableProxy var : task_proxy.get_variables()) {
                        if (var.is_derived()) {
                            ++fact_count[FactPair(var.get_id(), succ_state[var.get_id()].get_value())];
                        }
                    }
                    if (has_derived) {
                        deviating_states_by_target[target].push_back({state, succ_state});
                    }
                }
            }
        }

        for (const auto &[target, fact_count] : fact_count_by_target) {
            deviating_transitions.push_back({abstract_state_id, op_id, target});
            if (log.is_at_least_debug()) {
                log << "--- start deviation splitting ---" << endl;
                // For Debugging: print out info about the operator, and the abstract states involved
                log << "Abstract State : " << abstract_state.get_cartesian_set() << endl;
                log << "operator " << op_id << " with preconditions {" ;
                for (auto pre : task_proxy.get_operators()[op_id].get_preconditions()) {
                    log << "<" << pre.get_var_id() << "=" << pre.get_value() << ">, ";
                }
                log << "}, effects {";
                for (auto eff : task_proxy.get_operators()[op_id].get_effects()) {
                    log << "<" << eff.get_fact().get_var_id() << "=" << eff.get_fact().get_value() << ">, ";
                }
                log << "}" << endl;
                log << "Abstract target state : " << abstraction.get_state(target).get_cartesian_set() << endl;

            }
            // optional: for tasks with axioms, check if transition is induced before attempting to find a split
            if (direct_deviation_pruning && has_derived &&
                is_deviation_non_induced(abstract_state, op_id, abstraction.get_state(target))) {
                // Transition is provably non-induced: no split necessary
                prunable_transitions.push_back({abstract_state_id, op_id, target, true});
                continue;
            }


            // only relevant for composed regression option... not currently used
            regression_strategy_instance->prepare(
                abstraction.get_state(target).get_cartesian_set(), op_id);
            // if we have an empty regression approximation and derived variables, we can prune the transition directly
            if (has_derived) {
                bool prune = false;
                for (VariableProxy var : task_proxy.get_variables()) {
                    if (!var.is_derived()) {
                        vector<int> regr_var = regression_strategy_instance
                        ->get_regression_values(abstraction.get_state(target).get_cartesian_set(), var.get_id(), op_id);
                        if (regr_var.empty()) {
                            prunable_transitions.push_back({abstract_state_id, op_id, target, true});
                            prune = true;
                            break;
                        }
                    }
                }
                if (prune) {
                    continue;
                }
            }

            static const vector<DeviatingState> no_states;
            auto states_it = deviating_states_by_target.find(target);
            const vector<DeviatingState> &dev_states =
                states_it != deviating_states_by_target.end() ? states_it->second : no_states;
            bool prune = false;
            get_deviation_splits(
                abstract_state, fact_count, abstraction.get_state(target), op_id,
                unaffected_variables, dev_states, splits, prune);
            if (prune) {
                prunable_transitions.push_back({abstract_state_id, op_id, target});
            }
            if (log.is_at_least_debug()) log << "--- finished deviation splitting ---" << endl;
        }
    }

    int num_splits = 0;
    for (auto &var_splits : splits) {
        num_splits += var_splits.size();
    }
    if (log.is_at_least_debug()) {
        log << "Unique splits: " << num_splits << endl;
    }
    compute_splits_timer.stop();

    // TODO: can goal flaws lead to stalls -> theoretically not
    assert(num_splits > 0 || deviating_transitions.empty() || !prunable_transitions.empty());
    if (num_splits == 0) {
        // stalled_transitions.insert(
        //     stalled_transitions.end(), deviating_transitions.begin(),
        //     deviating_transitions.end());
        stalled_transitions.insert(
            stalled_transitions.end(), prunable_transitions.begin(),
            prunable_transitions.end());
        return  nullptr;
    }

    pick_split_timer.resume();
    Split split = split_selector.pick_split(abstract_state, move(splits), rng);
    pick_split_timer.stop();
    return make_unique<Split>(move(split));
}

std::unique_ptr<Split> FlawSearch::split_or_stall(
    const std::vector<StateID> &state_ids, int abstract_state_id) {
    unique_ptr<Split> split = create_split(state_ids, abstract_state_id);
    if (!split) {
        last_stop_reason = utils::extra_memory_padding_is_reserved()
                               ? StopReason::REFINEMENT_STALLED
                               : StopReason::MEMORY_LIMIT;
    }
    return split;
}

FlawedState FlawSearch::get_next_usable_flawed_state(
    std::unordered_set<int> &unsplittable_abstract_states) {
    FlawedState flawed_state = get_flawed_state_with_min_h();
    while (flawed_state != FlawedState::no_state  &&
        unsplittable_abstract_states.contains(flawed_state.abs_id)) {
        flawed_state = get_flawed_state_with_min_h();
    }
    return flawed_state;
}

SearchStatus FlawSearch::search_for_flaws(
    const utils::CountdownTimer &cegar_timer) {
    flaw_search_timer.resume();
    if (log.is_at_least_debug()) {
        log << "Search for flaws" << endl;
    }
    initialize();
    int num_expansions_in_prev_searches = num_overall_expanded_concrete_states;
    SearchStatus search_status = IN_PROGRESS;
    while (search_status == IN_PROGRESS) {
        if (cegar_timer.is_expired()) {
            search_status = TIMEOUT;
            break;
        }

        int current_num_expanded_states = num_overall_expanded_concrete_states -
                                          num_expansions_in_prev_searches;
        // To remain complete, only take the expansions limit into account once
        // at least one flaw has been found.
        if (current_num_expanded_states >= max_state_expansions &&
            flawed_states.num_abstract_states() > 0) {
            log << "Expansion limit reached with flaws." << endl;
            search_status = FAILED;
            break;
        }
        search_status = step();
    }
    // Clear open list.
    stack<StateID>().swap(open_list);

    int current_num_expanded_states =
        num_overall_expanded_concrete_states - num_expansions_in_prev_searches;
    max_expanded_concrete_states =
        max(max_expanded_concrete_states, current_num_expanded_states);
    if (log.is_at_least_debug()) {
        log << "Flaw search expanded " << current_num_expanded_states
            << " states." << endl;
    }
    // TODO: check if this still works with lazy goal splitting
    /* For MAX_H, we don't return SOLVED when hitting a goal state. So if MAX_H
       fails to find a single flaw, we adapt the search status here. */
    if (pick_flawed_abstract_state == PickFlawedAbstractState::MAX_H &&
        search_status == FAILED && flawed_states.num_abstract_states() == 0) {
        search_status = SOLVED;
    }

    flaw_search_timer.stop();
    return search_status;
}

unique_ptr<Split> FlawSearch::get_single_split(
    const utils::CountdownTimer &cegar_timer) {
    auto search_status = search_for_flaws(cegar_timer);

    if (search_status == TIMEOUT) {
        last_stop_reason = StopReason::TIMEOUT;
        return nullptr;
    }

    if (search_status == FAILED) {
        assert(!flawed_states.empty());

        if (retry_on_stall) {
            return get_single_split_with_retries();
        }

        FlawedState flawed_state =
            flawed_states.pop_random_flawed_state_and_clear(rng);
        StateID state_id = *rng.choose(flawed_state.concrete_states);

        if (log.is_at_least_debug()) {
            vector<OperatorID> trace = search_space->trace_path(
                task_proxy,
                successor_generator::g_successor_generators[task_proxy],
                state_registry->lookup_state(state_id));
            vector<string> operator_names;
            operator_names.reserve(trace.size());
            for (OperatorID op_id : trace) {
                operator_names.push_back(
                    task_proxy.get_operators()[op_id].get_name());
            }
            log << "Path (without last operator): " << operator_names << endl;
        }

        unique_ptr<Split> split = create_split({state_id}, flawed_state.abs_id);
        if (split) {
            return split;
        }
        last_stop_reason = StopReason::REFINEMENT_STALLED;
        return nullptr;
    }
    assert(search_status == SOLVED);
    last_stop_reason = StopReason::SOLVED;
    return nullptr;
}
std::unique_ptr<Split> FlawSearch::get_single_split_with_retries() {
    assert(retry_on_stall);
    /*
        Without precise extension, create_split may fail for a flawed abstract
        state in tasks with axioms (approximated regression over derived
        variables). Instead of giving up, try the other collected flaws.

        Order: uniformly random, so the first candidate is distributed like the
        pick of pop_random_flawed_state_and_clear. For min_h/max_h, stable sort
        by h (ties stay random). For each candidate, we first try one random
        concrete state (as in the variant without retries) and then all concrete
        states of the abstract state.
     */
    vector<FlawedState> candidates;
    while (!flawed_states.empty()) {
        candidates.push_back(flawed_states.pop_flawed_state_with_min_h());
    }
    rng.shuffle(candidates);
    if (pick_flawed_abstract_state == PickFlawedAbstractState::MIN_H) {
        stable_sort(candidates.begin(), candidates.end(),
            [](const FlawedState &a, const FlawedState &b) {return a.h < b.h;});
    } else if (pick_flawed_abstract_state == PickFlawedAbstractState::MAX_H) {
        stable_sort(candidates.begin(), candidates.end(),
            [](const FlawedState &a, const FlawedState &b) {return a.h > b.h;});
    }
    for (const FlawedState &candidate : candidates) {
        if (log.is_at_least_debug()) {
            log << "Try flawed state: " << candidate << endl;
        }
        StateID state_id = *rng.choose(candidate.concrete_states);
        unique_ptr<Split> split = create_split({state_id}, candidate.abs_id);
        if (!split && candidate.concrete_states.size() > 1) {
            split = create_split(candidate.concrete_states, candidate.abs_id);
        }
        if (!utils::extra_memory_padding_is_reserved()) {
            last_stop_reason = StopReason::MEMORY_LIMIT;
            return nullptr;
        }
        if (split) {
            return split;
        }
    }
    // stalled_transitions were collected by create_split.
    last_stop_reason = StopReason::REFINEMENT_STALLED;
    return nullptr;
}

FlawedState FlawSearch::get_flawed_state_with_min_h() {
    while (!flawed_states.empty()) {
        FlawedState flawed_state = flawed_states.pop_flawed_state_with_min_h();
        Cost old_h = flawed_state.h;
        int abs_id = flawed_state.abs_id;
        assert(get_h_value(abs_id) >= old_h);
        if (get_h_value(abs_id) == old_h) {
            if (log.is_at_least_debug()) {
                log << "Reuse flawed state: " << abs_id << endl;
            }
            return flawed_state;
        } else {
            if (log.is_at_least_debug()) {
                log << "Ignore flawed state with increased f value: " << abs_id
                    << endl;
            }
        }
    }
    // The f value increased for all states.
    return FlawedState::no_state;
}

unique_ptr<Split> FlawSearch::get_min_h_batch_split(
    const utils::CountdownTimer &cegar_timer) {
    assert(pick_flawed_abstract_state == PickFlawedAbstractState::BATCH_MIN_H);

    // Recycle flaws of the last refined abstract state: re-evaluate all
    // concrete states that were in the last refined abstract state and
    // add them back to flawed_states if their h-value is unchanged.
    if (last_refined_flawed_state != FlawedState::no_state) {
        Cost old_h = last_refined_flawed_state.h;
        for (const StateID &state_id :
             last_refined_flawed_state.concrete_states) {
            State state = state_registry->lookup_state(state_id);
            assert(!task_properties::is_goal_state(task_proxy, state));
            int abs_id = get_abstract_state_id(state);
            if (get_h_value(abs_id) == old_h) {
                // TODO (for goal flaws check again, if there is still a flaw)
                add_flaw(abs_id, state);
            }
        }
    }

    // Tracks abstract states for which create_split returned nullptr in
    // this round (i.e. no valid split could be found despite a flaw existing).
    // This happens with axioms when all split candidates are derived variables
    // whose wanted vectors are degenerate, i.e. the wanted vector equals the
    // current variable domain of the abstract state (naive regression).
    // For tasks without derived variables, this set always stays empty.
    // The set is reset after each call to search_for_flaws since the
    // flawed_states collection is freshly populated at that point.
    std::unordered_set<int> unsplittable_abs_states;
    while (true) {
        FlawedState flawed_state = get_next_usable_flawed_state(unsplittable_abs_states);
        if (flawed_state == FlawedState::no_state) {
            // Known pool (aside from already-unsplittable states) is
            // exhausted. Run a fresh flaw search — it may explore further
            // into the concrete state space and uncover new flaws.
            if (log.is_at_least_debug()) {
                log << "No usable flawed state found, search for flaws again." << endl;
            }
            SearchStatus search_status = search_for_flaws(cegar_timer);

            if (search_status == SearchStatus::TIMEOUT) {
                last_stop_reason = StopReason::TIMEOUT;
                return nullptr;
            }

            if (search_status == SearchStatus::SOLVED) {
                last_stop_reason = StopReason::SOLVED;
                return nullptr;
            }

            // FAILED: search added new flaws. But those new flaws might
            // themselves all belong to abstract states we already know are
            // unsplittable — check explicitly instead of assuming progress.
            flawed_state = get_next_usable_flawed_state(unsplittable_abs_states);

            if (flawed_state == FlawedState::no_state) {
                // A fresh search found nothing beyond already-known-unsplittable
                // states — no further progress possible this round, stop.
                last_refined_flawed_state = FlawedState::no_state;
                // if (!unsplittable_abs_states.empty()) {
                //     last_stop_reason = StopReason::REFINEMENT_STALLED;
                //     return nullptr;
                // }
                last_stop_reason = StopReason::REFINEMENT_STALLED;
                return nullptr;
            }
        }
        if (log.is_at_least_debug()) {
            log << "Use flawed state: " << flawed_state << endl;
        }

        unique_ptr<Split> split =
            create_split(flawed_state.concrete_states, flawed_state.abs_id);

        if (!utils::extra_memory_padding_is_reserved()) {
            last_stop_reason = StopReason::MEMORY_LIMIT;
            return nullptr;
        }

        if (split) {
            // Valid split found — store the refined state for recycling
            // on the next call and return the split to the caller.
            last_refined_flawed_state = move(flawed_state);
            // consecutive_rescue_splits = 0;
            return split;
        } else {
            // create_split returned nullptr — no valid split could be
            // found for this abstract state despite a flaw existing. Mark
            // it as unsplittable for this round and try the next flawed
            // state (looping back to the top).
            unsplittable_abs_states.insert(flawed_state.abs_id);
            last_refined_flawed_state = FlawedState::no_state;
        }
    }
}

FlawSearch::FlawSearch(
    const shared_ptr<AbstractTask> &task, const Abstraction &abstraction,
    const ShortestPaths &shortest_paths, const TransitionRewirer &transition_rewirer,
    utils::RandomNumberGenerator &rng,
    PickFlawedAbstractState pick_flawed_abstract_state, PickSplit pick_split,
    PickSplit tiebreak_split, int max_concrete_states_per_abstract_state,
    int max_state_expansions,
    const shared_ptr<ExtensionStrategy> &extension_strategy,
    const shared_ptr<RegressionStrategy> &regression_strategy,
    const shared_ptr<const VariableDependencies> &variable_dependencies,
    bool direct_deviation_pruning,
    const utils::LogProxy &log)
    : task_proxy(*task),
      retry_on_stall(task_properties::has_axioms(task_proxy) &&
          !extension_strategy->supports_precise_checks()),
      domain_sizes(get_domain_sizes(task_proxy)),
      abstraction(abstraction),
      shortest_paths(shortest_paths),
      transition_rewirer(transition_rewirer),
      split_selector(task, pick_split, tiebreak_split, log.is_at_least_debug()),
      rng(rng),
      pick_flawed_abstract_state(pick_flawed_abstract_state),
      regression_strategy_instance(regression_strategy->create(task_proxy,
          extension_strategy)),
      variable_dependencies(variable_dependencies),
      direct_deviation_pruning(direct_deviation_pruning),
      deviation_verification_extension_instance(direct_deviation_pruning && task_properties::has_axioms(task_proxy)
          ? make_unique<ExtensionStrategyHybridInstance>(
              make_unique<ExtensionStrategyUncertaintyInstance>(task_proxy),
              make_unique<ExtensionStrategyCoiInstance>(task_proxy),
              true) : nullptr),
      max_concrete_states_per_abstract_state(
          max_concrete_states_per_abstract_state),
      max_state_expansions(max_state_expansions),
      log(log),
      silent_log(utils::get_silent_log()),
      last_refined_flawed_state(FlawedState::no_state),
      best_flaw_h(
          (pick_flawed_abstract_state == PickFlawedAbstractState::MAX_H) ? 0
                                                                         : INF),
      num_searches(0),
      num_overall_expanded_concrete_states(0),
      max_expanded_concrete_states(0),
      flaw_search_timer(false),
      compute_splits_timer(false),
      pick_split_timer(false) {
}

unique_ptr<Split> FlawSearch::get_split(
    const utils::CountdownTimer &cegar_timer) {
    unique_ptr<Split> split;
    last_stop_reason = StopReason::NONE;
    stalled_transitions.clear();

    switch (pick_flawed_abstract_state) {
    case PickFlawedAbstractState::FIRST:
    case PickFlawedAbstractState::RANDOM:
    case PickFlawedAbstractState::MIN_H:
    case PickFlawedAbstractState::MAX_H:
        split = get_single_split(cegar_timer);
        break;
    case PickFlawedAbstractState::BATCH_MIN_H:
        split = get_min_h_batch_split(cegar_timer);
        break;
    default:
        log << "Invalid pick flaw strategy: "
            << static_cast<int>(pick_flawed_abstract_state) << endl;
        utils::exit_with(utils::ExitCode::SEARCH_INPUT_ERROR);
    }

    if (split) {
        assert(
            retry_on_stall ||
            (pick_flawed_abstract_state != PickFlawedAbstractState::MAX_H &&
             pick_flawed_abstract_state != PickFlawedAbstractState::MIN_H) ||
            best_flaw_h == get_h_value(split->abstract_state_id));
    }
    return split;
}


unique_ptr<Split> FlawSearch::get_split_legacy(const Solution &solution) {
    last_stop_reason = StopReason::NONE;
    stalled_transitions.clear();
    state_registry = make_unique<StateRegistry>(task_proxy);
    bool debug = log.is_at_least_debug();
    if (debug)
        log << "Check solution:" << endl;

    const AbstractState *abstract_state = &abstraction.get_initial_state();
    State concrete_state = state_registry->get_initial_state();
    assert(abstract_state->includes(concrete_state));

    if (debug)
        log << "  Initial abstract state: " << *abstract_state << endl;

    for (const Transition &step : solution) {
        OperatorProxy op = task_proxy.get_operators()[step.op_id];
        const AbstractState *next_abstract_state =
            &abstraction.get_state(step.target_id);
        if (task_properties::is_applicable(op, concrete_state)) {
            if (debug)
                log << "  Move to " << *next_abstract_state << " with "
                    << op.get_name() << endl;
            State next_concrete_state =
                state_registry->get_successor_state(concrete_state, op);
            if (!next_abstract_state->includes(next_concrete_state)) {
                if (debug)
                    log << "  Paths deviate." << endl;
                return split_or_stall({concrete_state.get_id()},
                    abstract_state->get_id());
            }
            abstract_state = next_abstract_state;
            concrete_state = move(next_concrete_state);
        } else {
            if (debug)
                log << "  Operator not applicable: " << op.get_name() << endl;
            return split_or_stall({concrete_state.get_id()},
            abstract_state->get_id());
        }
    }
    assert(abstraction.get_goals().count(abstract_state->get_id()));
    if (task_properties::is_goal_state(task_proxy, concrete_state)) {
        // We found a concrete solution.
        last_stop_reason = StopReason::SOLVED;
        return nullptr;
    } else {
        if (debug)
            log << "  Goal test failed." << endl;
        return split_or_stall({concrete_state.get_id()},
            abstract_state->get_id());
    }
}

void FlawSearch::print_statistics() const {
    int refinements = abstraction.get_num_states() - 1;
    int expansions = num_overall_expanded_concrete_states;
    log << "Flaw searches: " << num_searches << endl;
    log << "Expanded concrete states: " << expansions << endl;
    log << "Maximum expanded concrete states in single flaw search: "
        << max_expanded_concrete_states << endl;
    log << "Flaw search time: " << flaw_search_timer << endl;
    log << "Time for computing splits: " << compute_splits_timer << endl;
    log << "Time for selecting splits: " << pick_split_timer << endl;
    if (num_searches > 0) {
        log << "Average number of refinements per flaw search: "
            << refinements / static_cast<float>(num_searches) << endl;
        log << "Average number of expanded concrete states per flaw search: "
            << expansions / static_cast<float>(num_searches) << endl;
        log << "Average flaw search time: "
            << flaw_search_timer() / num_searches << endl;
    }
}

static plugins::TypedEnumPlugin<PickFlawedAbstractState> _enum_plugin({
    {"first",
     "Consider first encountered flawed abstract state and a random concrete state."},
    {"first_on_shortest_path",
     "Follow the arbitrary solution in the shortest path tree (no flaw search). "
     "Consider first encountered flawed abstract state and a random concrete state."},
    {"random",
     "Collect all flawed abstract states and then consider a random abstract state "
     "and a random concrete state."},
    {"min_h",
     "Collect all flawed abstract states and then consider a random abstract state "
     "with minimum h value and a random concrete state."},
    {"max_h",
     "Collect all flawed abstract states and then consider a random abstract state "
     "with maximum h value and a random concrete state."},
    {"batch_min_h",
     "Collect all flawed abstract states and iteratively refine them (by increasing "
     "h value). Only start a new flaw search once all remaining flawed abstract "
     "states are refined. For each abstract state consider all concrete states."},
});
}
