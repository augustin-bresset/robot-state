#pragma once

#include "data_pool.hpp"
#include <string>
#include <vector>

class AnalyzerBase {
public:
    virtual ~AnalyzerBase() = default;

    virtual void compute(DataPool& pool) = 0;

    virtual std::string name() const = 0;
    virtual std::vector<std::string> requires() const = 0;
    virtual std::vector<std::string> provides() const = 0;
};
