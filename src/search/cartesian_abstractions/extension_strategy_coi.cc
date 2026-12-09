#include "extension_strategy_coi.h"

#include "cartesian_set.h"
#include "../plugins/plugin.h"

using namespace std;

namespace cartesian_abstractions {

// ---- ExtensionStrategyCoiInstance ----

ExtensionStrategyCoiInstance::ExtensionStrategyCoiInstance(
    const TaskProxy &task_proxy)
    : axiom_evaluator(AxiomEvaluator(task_proxy)),
      variables(task_proxy.get_variables()),
      var_helper(variables),
      var_deps(VariableDependencies(task_proxy)) {
    default_value.assign(variables.size(), -1);
    for (int v : var_helper.derived_vars) {
        default_value[v] = variables[v].get_default_axiom_value();
    }
}

CartesianSet ExtensionStrategyCoiInstance::get_extension(
    const CartesianSet &a) {
    CartesianSet result = a;

    // fix concrete valuation for every variable in result
    vector<int> vals(result.get_num_variables());
    for (int v : var_helper.basic_vars) {
        vals[v] = result.get_values(v)[0];
    }
    for (int d : var_helper.derived_vars) {
        vals[d] = default_value[d];
    }

    axiom_evaluator.evaluate(vals);

    for (int d : var_helper.derived_vars) {
        vector<int> sup = var_deps.get_basic_dependencies(d);
        bool singleton = true;
        for (int b : sup) {
            if (a.count(b) > 1) {
                singleton = false;
                break;
            }
        }
        if (!singleton) {
            continue;
        }
        if (!result.test(d, vals[d])) {
            result.remove_all(d);
            return result;
        }
        result.set_single_value(d, vals[d]);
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