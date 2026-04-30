#pragma once

#include "analyzer_base.hpp"
#include <memory>
#include <string>
#include <vector>

class PipelineManager {
public:
    void add(std::unique_ptr<AnalyzerBase> analyzer);

    // Resolves execution order via topological sort. Must be called after all add().
    void init();

    // Loads enabled analyzers from a YAML config file and calls init().
    // Requires analyzers to be registered in AnalyzerFactory.
    void loadFromYaml(const std::string& path);

    void run(DataPool& pool);

    const std::vector<AnalyzerBase*>& executionOrder() const { return execution_order_; }

private:
    std::vector<std::unique_ptr<AnalyzerBase>> analyzers_;
    std::vector<AnalyzerBase*> execution_order_;
};
