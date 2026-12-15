#include "extension_strategy_coi.h"

#include "cartesian_set.h"
#include "../plugins/plugin.h"

using namespace std;

namespace cartesian_abstractions {

// ---- ExtensionStrategyCoiInstance ----

ExtensionStrategyCoiInstance::ExtensionStrategyCoiInstance(
    const TaskProxy &task_proxy)
    : axiom_evaluator(task_proxy),
      variables(task_proxy.get_variables()),
      var_helper(variables),
      var_deps(VariableDependencies(task_proxy)),
      vals(variables.size(), 0),
      is_single(variables.size(), 0),
      constant_value(variables.size(), -1) {

    axiom_evaluator.evaluate(vals);

    for (int d : var_helper.derived_vars) {
        const vector<int> &sup = var_deps.get_basic_dependencies(d);
        if (sup.empty()) {
            constant_derived.push_back(d);
            constant_value[d] = vals[d];
        } else {
            dependent_derived.push_back(d);
            relevant_basic.insert(relevant_basic.end(), sup.begin(), sup.end());
        }
    }

    sort(relevant_basic.begin(), relevant_basic.end());
    relevant_basic.erase(
        unique(relevant_basic.begin(), relevant_basic.end()),
        relevant_basic.end());
    eligible.reserve(dependent_derived.size());
}

CartesianSet ExtensionStrategyCoiInstance::get_extension(const CartesianSet &a) {
    if (var_helper.derived_vars.empty()) {
        return a;
    }

    for (int b : relevant_basic) {
        is_single[b] = (a.count(b) == 1);
    }
    //
    // for (int v : var_helper.basic_vars) {
    //     is_single[v] = (a.count(v) == 1);
    //     vals[v] = a.get_values(v)[0];  // Wert für Nicht-Singletons ist beliebig
    // }

    eligible.clear();
    for (int d : var_helper.derived_vars) {
        const vector<int> &sup = var_deps.get_basic_dependencies(d);
        bool ok = true;
        for (int b : sup) {
            if (!is_single[b]) { ok = false; break; }
        }
        if (ok) eligible.push_back(d);
    }

    bool constants_to_fix = false;
    for (int d : constant_derived) {
        if (a.count(d) != 1 || a.test(d, constant_value[d])) {
            constants_to_fix = true;
            break;
        }
    }

    if (eligible.empty() && !constants_to_fix) return a;

    //axiom_evaluator.evaluate(vals);  // setzt Derived-Defaults selbst

    CartesianSet result = a;
    for (int d : constant_derived) {
        if (!result.test(d, constant_value[d])) {
            result.remove_all(d);
            return result;
        }
        result.set_single_value(d, constant_value[d]);
    }

    if (!eligible.empty()) {
        for (int b : relevant_basic) {
            if (is_single[b]) {
                vals[b] = a.get_values(b)[0];
            }
        }
        axiom_evaluator.evaluate(vals);
        for (int d : eligible) {
            if (!result.test(d, vals[d])) {
                result.remove_all(d);
                return result;
            }
            result.set_single_value(d, vals[d]);
        }
    }

    return result;
}

int ExtensionStrategyCoiInstance::get_extension_value(
    const CartesianSet &a, int var) {
    if (a.count(var) == 1) {
        return a.get_values(var)[0];
    }
    return UNDEFINED;
}

// ---- ExtensionStrategyCoi (generator) ----

ExtensionStrategyCoi::ExtensionStrategyCoi(utils::Verbosity verbosity)
    : ExtensionStrategy(verbosity) {
}

unique_ptr<ExtensionStrategyInstance> ExtensionStrategyCoi::create(
    const TaskProxy &task_proxy) const {
    return make_unique<ExtensionStrategyCoiInstance>(task_proxy);
}

string ExtensionStrategyCoi::name() const {
    return "coi";
}

void ExtensionStrategyCoi::dump_strategy_specific_options() const {
}

class ExtensionStrategyCoiFeature
    : public plugins::TypedFeature<ExtensionStrategy, ExtensionStrategyCoi> {
public:
    ExtensionStrategyCoiFeature() : TypedFeature("extend_coi") {
        document_title("COI extension strategy");
        document_synopsis(
            "Cone of influence extension: derived variables that depend only "
            "on basic variables with a single value in the Cartesian set are "
            "set by evaluating the axioms.");
        add_extension_strategy_options_to_feature(*this);
    }

    virtual shared_ptr<ExtensionStrategyCoi> create_component(
        const plugins::Options &opts) const override {
        return plugins::make_shared_from_arg_tuples<ExtensionStrategyCoi>(
            get_extension_strategy_arguments_from_options(opts));
    }
};

static plugins::FeaturePlugin<ExtensionStrategyCoiFeature> _plugin;

}