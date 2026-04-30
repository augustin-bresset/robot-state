#pragma once

#include "analyzer_base.hpp"
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>

// Maps analyzer type names (strings) to constructor functions.
// Analyzers register themselves via AnalyzerFactory::instance().registerType(...).
class AnalyzerFactory {
public:
    using Creator = std::function<std::unique_ptr<AnalyzerBase>(const std::unordered_map<std::string, double>&)>;

    static AnalyzerFactory& instance() {
        static AnalyzerFactory factory;
        return factory;
    }

    void registerType(const std::string& type_name, Creator creator) {
        registry_[type_name] = std::move(creator);
    }

    std::unique_ptr<AnalyzerBase> create(const std::string& type_name,
                                         const std::unordered_map<std::string, double>& params) const {
        auto it = registry_.find(type_name);
        if (it == registry_.end())
            throw std::runtime_error("AnalyzerFactory: unknown type '" + type_name + "'");
        return it->second(params);
    }

    bool has(const std::string& type_name) const { return registry_.count(type_name) > 0; }

private:
    AnalyzerFactory() = default;
    std::unordered_map<std::string, Creator> registry_;
};

// Helper for static self-registration at program startup.
struct AnalyzerRegistrar {
    AnalyzerRegistrar(const std::string& type_name, AnalyzerFactory::Creator creator) {
        AnalyzerFactory::instance().registerType(type_name, std::move(creator));
    }
};
