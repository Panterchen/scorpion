#include "utils.h"

#include "abstract_state.h"
#include "abstraction.h"
#include "flaw_search.h"
#include "split_selector.h"
#include "transition.h"
#include "transition_system.h"

#include "../plugins/plugin.h"
#include "../task_utils/task_properties.h"
#include "../utils/logging.h"
#include "../utils/rng_options.h"

#include <algorithm>
#include <cassert>
#include <fstream>
#include <iostream>
#include <map>
#include <unordered_set>
#include <variant>

using namespace std;

namespace cartesian_abstractions {
class SubtaskGenerator;
class ExtensionStrategy;
class RegressionStrategy;

VariableHelper::VariableHelper(const VariablesProxy &vars) {
    int num_vars = vars.size();
    is_derived.assign(num_vars, 0);
    fact_offset.assign(num_vars + 1, 0);
    int num_facts = 0;
    for (VariableProxy var : vars) {
        int id = var.get_id();
        is_derived[id] = var.is_derived();
        (var.is_derived() ? derived_vars : basic_vars).push_back(id);
        fact_offset[id] = num_facts;
        num_facts += var.get_domain_size();
    }
    fact_offset[num_vars] = num_facts;
    assert(basic_vars.size() + derived_vars.size() == vars.size());
}

VariableDependencies::VariableDependencies(const TaskProxy &task)
    : vars(task.get_variables()) {
    int num_vars = vars.size();
    deps.resize(num_vars);
    rules.resize(num_vars);
    basic_deps_cache.resize(num_vars);
    basic_targets_cache.resize(num_vars);
    transitive_dependents_cache.resize(num_vars);
    for (VariableProxy var : vars) {
        rules[var.get_id()].resize(var.get_domain_size());
        basic_targets_cache[var.get_id()].resize(var.get_domain_size());
        for (int c = 0; c < var.get_domain_size(); ++c) {
            basic_targets_cache[var.get_id()][c].resize(2);
        }
    }

    if (!task_properties::has_axioms(task)) {
        return;
    }

    vector<unordered_set<int>> seen_dep(num_vars);
    vector<unordered_set<int>> seen_aff(num_vars);

    for (OperatorProxy axiom : task.get_axioms()) {
        FactPair head = axiom.get_effects()[0].get_fact().get_pair();
        int head_var = head.var;

        vector<FactPair> body;
        for (FactProxy cond : axiom.get_effects()[0].get_conditions()) {
            body.push_back(cond.get_pair());
        }

        rules[head_var][head.value].push_back(AxiomRule{head, body});

        for (const FactPair &cond : body) {
            int cond_var = cond.var;
            if (seen_dep[head_var].insert(cond_var).second) {
                deps[head_var].first.push_back(cond_var);
            }
            if (seen_aff[cond_var].insert(head_var).second) {
                deps[cond_var].second.push_back(head_var);
            }
        }
    }

    for (auto &[depends_on, affected_by] : deps) {
        sort(depends_on.begin(), depends_on.end());
        sort(affected_by.begin(), affected_by.end());
    }
}

const pair<vector<int>, vector<int>> &VariableDependencies::get(int var_id) const {
    assert(var_id >= 0 && var_id < static_cast<int>(deps.size()));
    return deps[var_id];
}

const std::vector<AxiomRule> &VariableDependencies::get_rules(
    int var_id, int value) const {
    assert(var_id >= 0 && var_id < static_cast<int>(rules.size()));
    assert(value >= 0 && value < static_cast<int>(rules[var_id].size()));
    return rules[var_id][value];
}

void VariableDependencies::resolve_basic_dependencies(
    int var_id, std::vector<int> &result, std::vector<bool> &visited) const {
    if (visited[var_id]) {
        return;
    }
    visited[var_id] = true;
    if (!vars[var_id].is_derived()) {
        result.push_back(var_id);
        return;
    }
    for (int dep_var : deps[var_id].first) {
        resolve_basic_dependencies(dep_var, result, visited);
    }

}

const std::vector<int> &VariableDependencies::get_basic_dependencies(
    int var_id) const {
    assert(var_id >= 0 && var_id < static_cast<int>(basic_deps_cache.size()));
    if (!basic_deps_cache[var_id].has_value()) {
        vector<int> result;
        vector<bool> visited(vars.size(), false);
        resolve_basic_dependencies(var_id, result, visited);
        sort(result.begin(), result.end());
        result.erase(unique(result.begin(), result.end()), result.end());
        basic_deps_cache[var_id] = move(result);
    }
    return *basic_deps_cache[var_id];
}

void VariableDependencies::resolve_basic_targets(
    int var_id, int value, bool force, vector<AxiomSplitTarget> &result,
    vector<vector<vector<bool>>> &visited) const {
    if (visited[var_id][value][force]) {
        return;
    }
    visited[var_id][value][force] = true;
    const vector<AxiomRule> &direct_rules = get_rules(var_id, value);
    if (!direct_rules.empty()) {
        for (const AxiomRule &rule : direct_rules) {
            for (const FactPair &cond : rule.body) {
                if (!vars[cond.var].is_derived()) {
                    // cout << "  basic condition: var=" << cond.var << " value=" << cond.value << endl; // TODO: debug output remove later
                    result.push_back({cond, force});
                } else {
                    // cout << "  derived condition: var=" << cond.var << " value=" << cond.value << endl; // TODO: debug output remove later
                    resolve_basic_targets(cond.var, cond.value, force, result, visited);
                }
            }
        }
        return;
    }
    /* If no rule explicitly defines (var_id, value), it is the default value of
     * the variable under Negation-as-failure logic. We approximate 'value holds'
     * by 'prevent any rule for any other value of var_id'. Every of this
     * preventions isn't a guarantee by itself, but CEGAR can iteratively tackle
     * them. It is sufficient to make progress each round.
     */
    int domain_size = static_cast<int>(rules[var_id].size()); // use variable domain size from initailisation
    for (int other_value = 0; other_value < domain_size; ++other_value) {
        if (other_value != value) {
            // TODO: double check if this actually does what its supposed to...
            resolve_basic_targets(var_id, other_value, !force, result, visited);
        }
    }
}

const vector<AxiomSplitTarget> &VariableDependencies::get_basic_targets(
    int var_id, int value, bool force) const {
    assert(var_id >= 0 && var_id < static_cast<int>(basic_targets_cache.size()));
    assert(value >= 0 &&
        utils::in_bounds(value, basic_targets_cache[var_id]));
    assert(utils::in_bounds(force, basic_targets_cache[var_id][value]));
    if (!basic_targets_cache[var_id][value][force].has_value()) {
        vector<AxiomSplitTarget> result;
        vector<vector<vector<bool>>> visited(vars.size());
        for (VariableProxy v : vars) {
            visited[v.get_id()].assign(v.get_domain_size(), vector<bool>(2,false));
            // visited[v.get_id()].resize(v.get_domain_size());
            // for (int c = 0; c < v.get_domain_size(); ++c) {
            //     visited[v.get_id()][c].resize(2, false);
            // }
        }
        resolve_basic_targets(var_id, value, force, result, visited);
        sort(result.begin(), result.end());
        result.erase(unique(result.begin(), result.end()), result.end());
        basic_targets_cache[var_id][value][force] = move(result);
    }
    return *basic_targets_cache[var_id][value][force];
}

void VariableDependencies::resolve_transitive_dependents(
    int var_id, vector<int> &result, vector<bool> &visited) const {
    if (visited[var_id]) return;
    visited[var_id] = true;
    for (int dependent : deps[var_id].second) {
        result.push_back(dependent);
        resolve_transitive_dependents(dependent, result, visited);
    }
}

const vector<int> &VariableDependencies::get_transitive_dependents(int var_id) const {
    assert(var_id >= 0 && var_id < static_cast<int>(transitive_dependents_cache.size()));
    if (!transitive_dependents_cache[var_id].has_value()) {
        vector<int> result;
        vector<bool> visited(vars.size(), false);
        resolve_transitive_dependents(var_id, result, visited);
        sort(result.begin(), result.end());
        result.erase(unique(result.begin(), result.end()), result.end());
        transitive_dependents_cache[var_id] = move(result);
    }
    return *transitive_dependents_cache[var_id];
}

bool g_hacked_sort_transitions = false;

static bool operator_applicable(
    const OperatorProxy &op, const utils::HashSet<FactProxy> &facts) {
    for (FactProxy precondition : op.get_preconditions()) {
        if (facts.count(precondition) == 0)
            return false;
    }
    return true;
}

static bool operator_achieves_fact(
    const OperatorProxy &op, const FactProxy &fact) {
    for (EffectProxy effect : op.get_effects()) {
        if (effect.get_fact() == fact)
            return true;
    }
    return false;
}

static utils::HashSet<FactProxy> compute_possibly_before_facts(
    const TaskProxy &task, const FactProxy &last_fact) {
    utils::HashSet<FactProxy> pb_facts;

    // Add facts from initial state.
    for (FactProxy fact : task.get_initial_state())
        pb_facts.insert(fact);
    /*
        For tasks with axioms:
        Negation as failure: the default value of a derived variable holds
        when none of its axiom rules fire. The derived value is only added
        above, so if the default value is not true in the initial state, it
        would never be considered reachable, since it is never added by the
        loop above.
        We overapproximate: The default value of a derived variable
        is possible.
     */
    bool has_axioms = task_properties::has_axioms(task);
    if (has_axioms) {
        for (VariableProxy var : task.get_variables()) {
            if (var.is_derived()) {
                FactProxy default_fact = var.get_fact(var.get_default_axiom_value());
                if (!(default_fact == last_fact)) {
                    pb_facts.insert(default_fact);
                }
            }
        }
    }

    // Until no more facts can be added:
    size_t last_num_reached = 0;
    /*
      Note: This can be done more efficiently by maintaining the number
      of unsatisfied preconditions for each operator and a queue of
      unhandled effects.

      TODO: Find out if this code is time critical, and change it if it
      is.
    */
    while (last_num_reached != pb_facts.size()) {
        last_num_reached = pb_facts.size();
        for (OperatorProxy op : task.get_operators()) {
            // Ignore operators that achieve last_fact.
            if (operator_achieves_fact(op, last_fact))
                continue;
            // Add all facts that are achieved by an applicable operator.
            if (operator_applicable(op, pb_facts)) {
                for (EffectProxy effect : op.get_effects()) {
                    pb_facts.insert(effect.get_fact());
                }
            }
        }
        // For tasks with axioms: also check those (treat them like zero-cost
        // operators that are always applicable
        if (has_axioms) {
            for (OperatorProxy axiom : task.get_axioms()) {
                FactProxy head = axiom.get_effects()[0].get_fact();
                if (head == last_fact) {
                    continue; // analogous to operator_achieves fact
                }
                bool body_reached = true;
                for (FactProxy cond : axiom.get_effects()[0].get_conditions()) {
                    if (pb_facts.count(cond) == 0) {
                        body_reached = false;
                        break;
                    }
                }
                if (body_reached) {
                    pb_facts.insert(head);
                }
            }
        }
    }
    return pb_facts;
}

utils::HashSet<FactProxy> get_relaxed_possible_before(
    const TaskProxy &task, const FactProxy &fact) {
    utils::HashSet<FactProxy> reachable_facts =
        compute_possibly_before_facts(task, fact);
    reachable_facts.insert(fact);
    return reachable_facts;
}

vector<int> get_domain_sizes(const TaskProxy &task) {
    vector<int> domain_sizes;
    for (VariableProxy var : task.get_variables())
        domain_sizes.push_back(var.get_domain_size());
    return domain_sizes;
}

// implementaion for precomputing operator pre / postconditions
vector<vector<FactPair>> compute_preconditions_by_operator(
    const OperatorsProxy &ops) {
    vector<vector<FactPair>> preconditions_by_operator;
    preconditions_by_operator.reserve(ops.size());
    for (OperatorProxy op : ops) {
        vector<FactPair> preconditions =
            task_properties::get_fact_pairs(op.get_preconditions());
        sort(preconditions.begin(), preconditions.end());
        preconditions_by_operator.push_back(move(preconditions));
    }
    return preconditions_by_operator;
}

vector<FactPair> compute_postconditions(const OperatorProxy &op) {
    // Use map to obtain sorted postconditions.
    map<int, int> var_to_post;
    for (FactProxy fact : op.get_preconditions()) {
        if (!fact.get_variable().is_derived()) {
            /* preconditions on derived variables are not relevant to postconditions
             * since the derived variable value is newly derived in the successor state
             */
            var_to_post[fact.get_variable().get_id()] = fact.get_value();
        }
    }
    for (EffectProxy effect : op.get_effects()) {
        FactPair fact = effect.get_fact().get_pair();
        var_to_post[fact.var] = fact.value;
    }
    vector<FactPair> postconditions;
    postconditions.reserve(var_to_post.size());
    for (const pair<const int, int> &fact : var_to_post) {
        postconditions.emplace_back(fact.first, fact.second);
    }
    return postconditions;
}

vector<vector<FactPair>> compute_postconditions_by_operator(
    const OperatorsProxy &ops) {
    vector<vector<FactPair>> postconditions_by_operator;
    postconditions_by_operator.reserve(ops.size());
    for (OperatorProxy op : ops) {
        postconditions_by_operator.push_back(compute_postconditions(op));
    }
    return postconditions_by_operator;
}

int lookup_value(const vector<FactPair> &facts, int var) {
    assert(is_sorted(facts.begin(), facts.end()));
    for (const FactPair &fact : facts) {
        if (fact.var == var) {
            return fact.value;
        } else if (fact.var > var) {
            return UNDEFINED;
        }
    }
    return UNDEFINED;
}


static void add_pick_flawed_abstract_state_strategies(
    plugins::Feature &feature) {
    feature.add_option<cartesian_abstractions::PickFlawedAbstractState>(
        "pick_flawed_abstract_state", "flaw-selection strategy", "batch_min_h");
}

static void add_pick_split_strategies(plugins::Feature &feature) {
    feature.add_option<PickSplit>(
        "pick_split", "split-selection strategy", "max_cover");
    feature.add_option<PickSplit>(
        "tiebreak_split", "split-selection strategy for breaking ties",
        "max_refined");
}

static void add_memory_padding_option(plugins::Feature &feature) {
    feature.add_option<int>(
        "memory_padding",
        "amount of extra memory in MB to reserve for recovering from "
        "out-of-memory situations gracefully. When the memory runs out, we "
        "stop refining and start the search. Due to memory fragmentation, "
        "the memory used for building the abstraction (states, transitions, "
        "etc.) often can't be reused for things that require big continuous "
        "blocks of memory. It is for this reason that we require a rather "
        "large amount of memory padding by default.",
        "500", plugins::Bounds("0", "infinity"));
}

static void add_dot_graph_verbosity(plugins::Feature &feature) {
    feature.add_option<DotGraphVerbosity>(
        "dot_graph_verbosity", "verbosity of printing/writing dot graphs",
        "silent");
}

static void add_transition_representation_option(plugins::Feature &feature) {
    feature.add_option<TransitionRepresentation>(
        "transition_representation",
        "how to compute transitions between abstract states", "store");
}

static void add_goal_processing_option(plugins::Feature &feature) {
    feature.add_option<GoalProcessing>(
        "goal_processing",
        "how goals should be handled in the abstraction refinement."
        "Default is 'greedy' (i.e. preprocess all goal atoms before searching"
        "for flaws). Other options: 'lazy' (only fix goal flaws when detected),"
        "'greedy_single' (if we have a single goal atom, preprocess it, else"
        "fix goal flaws lazy)",
        "greedy"
        );
}


string create_dot_graph(
    const TaskProxy &task_proxy, const Abstraction &abstraction) {
    ostringstream oss;
    int num_states = abstraction.get_num_states();
    oss << "digraph transition_system";
    oss << " {" << endl;
    oss << "    node [shape = none] start;" << endl;
    for (int i = 0; i < num_states; ++i) {
        bool is_init = (i == abstraction.get_initial_state().get_id());
        bool is_goal = abstraction.get_goals().count(i);
        oss << "    node [shape = " << (is_goal ? "doublecircle" : "circle")
            << "] " << i << ";" << endl;
        if (is_init)
            oss << "    start -> " << i << ";" << endl;
    }
    for (int state_id = 0; state_id < num_states; ++state_id) {
        map<int, vector<int>> parallel_transitions;
        for (const Transition &t :
             abstraction.get_outgoing_transitions(state_id)) {
            parallel_transitions[t.target_id].push_back(t.op_id);
        }
        for (auto &pair : parallel_transitions) {
            int target = pair.first;
            vector<int> &operators = pair.second;
            sort(operators.begin(), operators.end());
            vector<string> operator_names;
            operator_names.reserve(operators.size());
            for (int op_id : operators) {
                operator_names.push_back(
                    task_proxy.get_operators()[op_id].get_name());
            }
            oss << "    " << state_id << " -> " << target << " [label = \""
                << utils::join(operator_names, ", ") << "\"];" << endl;
        }
    }
    oss << "}" << endl;
    return oss.str();
}

void write_to_file(const string &file_name, const string &content) {
    ofstream output_file(file_name);
    if (output_file.is_open()) {
        output_file << content;
        output_file.close();
    } else {
        ABORT("failed to open " + file_name);
    }
    if (output_file.fail()) {
        ABORT("failed to write to " + file_name);
    }
}

void add_common_cegar_options(plugins::Feature &feature) {
    feature.add_list_option<shared_ptr<SubtaskGenerator>>(
        "subtasks", "subtask generators",
        "[landmarks(order=random), goals(order=random)]");
    // Extension strategy option.
    feature.add_option<shared_ptr<ExtensionStrategy>>(
        "extension_strategy",
        "See detailed documentation for extension strategies.",
        "extend_naive()");
    // Regression strategy option.
    feature.add_option<shared_ptr<RegressionStrategy>>(
        "regression_strategy",
        "See detailed documentation for regression strategies.",
        "regress_naive()");
    feature.add_option<int>(
        "max_states", "maximum sum of abstract states over all abstractions",
        "infinity", plugins::Bounds("1", "infinity"));
    feature.add_option<int>(
        "max_transitions",
        "If transition_representation=store, this value limits the maximum sum of "
        "state-changing transitions (excluding self-loops) over all abstractions. "
        "Otherwise, this value limits the number of cached transitions in the "
        "shortest path tree of each abstraction individually.",
        "1M", plugins::Bounds("0", "infinity"));
    feature.add_option<double>(
        "max_time", "maximum time in seconds for building abstractions",
        "infinity", plugins::Bounds("0.0", "infinity"));
    feature.add_option<bool>(
        "sort_transitions",
        "sort transitions to ensure the different transition system representations "
        "yield the same abstractions",
        "false");
    feature.add_option<bool>(
        "verify_transitions_debug",
        "verify updated transitions against explicitly calculated transitions "
        "via the inefficient pseudocode algorithm from the original CEGAR paper. Only use for "
        "debugging.",
        "false");
    feature.add_option<bool>(
        "prune_non_induced_transitions",
        "prune non-induced transitions when refinement via splitting stalls.",
        "true");
    feature.add_option<bool>(
        "direct_deviation_pruning",
        "greedy check if deviating transitions are induced before attempting to split",
        "false");

    add_goal_processing_option(feature);
    add_transition_representation_option(feature);
    add_pick_flawed_abstract_state_strategies(feature);
    add_pick_split_strategies(feature);
    feature.add_option<int>(
        "max_concrete_states_per_abstract_state",
        "maximum number of flawed concrete states stored per abstract state",
        "infinity", plugins::Bounds("1", "infinity"));
    feature.add_option<int>(
        "max_state_expansions",
        "maximum number of state expansions per flaw search if a flaw has already been found",
        "1M", plugins::Bounds("1", "infinity"));
    add_memory_padding_option(feature);
    utils::add_rng_options_to_feature(feature);
    add_dot_graph_verbosity(feature);
}

static plugins::TypedEnumPlugin<DotGraphVerbosity>
    _enum_plugin_dot_graph_verbosity(
        {{"silent", ""}, {"write_to_console", ""}, {"write_to_file", ""}});

static plugins::TypedEnumPlugin<TransitionRepresentation>
    _enum_plugin_transition_representation({
        {"store", "store transitions"},
        {"compute", "efficiently compute transitions on demand"},
    });

static plugins::TypedEnumPlugin<GoalProcessing>
    _enum_plugin_goal_processing({
        {"greedy", "preprocess greedily"},
        {"lazy", "don't preprocess, detect goal flaws lazy"},
        {"greedy_single", "preprocess greedy for single goal, lazy detection"
                          "for more than one goal"},
    });

}
