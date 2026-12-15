#ifndef CARTESIAN_ABSTRACTIONS_EXTENSION_STRATEGY_COI_H
#define CARTESIAN_ABSTRACTIONS_EXTENSION_STRATEGY_COI_H

#include "extension_strategy.h"
#include "types.h"
#include "utils.h"
#include "../axioms.h"

#include "../utils/collections.h"

#include <memory>
#include <vector>

class TaskProxy;
class CartesianSet;

namespace cartesian_abstractions {

/*
 * Instance: cone of influence extension. Derived variables whose basic
 * dependencies are all singletons in the Cartesian set are set to the value
 * obtained by evaluating the axioms on the corresponding concrete valuation.
 */
class ExtensionStrategyCoiInstance : public ExtensionStrategyInstance {
    AxiomEvaluator axiom_evaluator;
    const VariablesProxy variables;
    const VariableHelper var_helper;
    const VariableDependencies var_deps;
    std::vector<int> vals;                  // Scratch-Buffer
    std::vector<char> is_single;            // Scratch: is bv singleton?
    std::vector<int> eligible;              // Scratch: computable dvs
    std::vector<int> constant_derived;    // d with empty basic dependencies
    std::vector<int> constant_value;      // per var, only for const_derived
    std::vector<int> dependent_derived;   // remaining derived vars
    std::vector<int> relevant_basic;        // bv relevant for dependent_derived

public:
    explicit ExtensionStrategyCoiInstance(const TaskProxy &task_proxy);
    virtual ~ExtensionStrategyCoiInstance() override = default;
    virtual CartesianSet get_extension(const CartesianSet &a) override;
    virtual int get_extension_value(const CartesianSet &a, int var) override;
};

/*
 * Generator: cone of influence extension.
 * Plugin name: extend_coi
 */
class ExtensionStrategyCoi : public ExtensionStrategy {
protected:
    virtual std::string name() const override;
    virtual void dump_strategy_specific_options() const override;
public:
    explicit ExtensionStrategyCoi(utils::Verbosity verbosity);
    virtual ~ExtensionStrategyCoi() override = default;
    virtual std::unique_ptr<ExtensionStrategyInstance> create(
        const TaskProxy &task_proxy) const override;
};
}

#endif