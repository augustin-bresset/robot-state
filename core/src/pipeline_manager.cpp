#include "robot_state/pipeline_manager.hpp"
#include "robot_state/analyzer_factory.hpp"

#include <yaml-cpp/yaml.h>
#include <queue>
#include <stdexcept>
#include <unordered_map>

void PipelineManager::add(std::unique_ptr<AnalyzerBase> analyzer) {
    analyzers_.push_back(std::move(analyzer));
}

void PipelineManager::init() {
    const int n = static_cast<int>(analyzers_.size());

    // Map: provided key -> index of the analyzer that produces it
    std::unordered_map<std::string, int> provider;
    for (int i = 0; i < n; ++i)
        for (const auto& key : analyzers_[i]->provides())
            provider[key] = i;

    // Build DAG: edge j->i means j must run before i
    std::vector<std::vector<int>> adj(n);
    std::vector<int> in_degree(n, 0);

    for (int i = 0; i < n; ++i) {
        for (const auto& req : analyzers_[i]->requires()) {
            auto it = provider.find(req);
            if (it == provider.end()) continue; // external input, no ordering constraint
            int j = it->second;
            adj[j].push_back(i);
            ++in_degree[i];
        }
    }

    // Kahn's algorithm
    std::queue<int> q;
    for (int i = 0; i < n; ++i)
        if (in_degree[i] == 0) q.push(i);

    execution_order_.clear();
    execution_order_.reserve(n);
    while (!q.empty()) {
        int cur = q.front(); q.pop();
        execution_order_.push_back(analyzers_[cur].get());
        for (int next : adj[cur])
            if (--in_degree[next] == 0) q.push(next);
    }

    if (static_cast<int>(execution_order_.size()) != n)
        throw std::runtime_error("PipelineManager: circular dependency detected among analyzers");
}

void PipelineManager::loadFromYaml(const std::string& path) {
    YAML::Node config = YAML::LoadFile(path);
    const auto& factory = AnalyzerFactory::instance();

    for (const auto& entry : config) {
        const auto node = entry.second;
        if (!node["enable"].as<bool>(false)) continue;

        std::string type = node["type"] ? node["type"].as<std::string>()
                                        : entry.first.as<std::string>();

        std::unordered_map<std::string, double> params;
        if (node["params"])
            for (const auto& p : node["params"])
                params[p.first.as<std::string>()] = p.second.as<double>();

        add(factory.create(type, params));
    }

    init();
}

void PipelineManager::run(DataPool& pool) {
    for (AnalyzerBase* analyzer : execution_order_)
        analyzer->compute(pool);
}
