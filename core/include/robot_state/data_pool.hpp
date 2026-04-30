#pragma once

#include <any>
#include <string>
#include <unordered_map>
#include <stdexcept>

class DataPool {
public:
    template<typename T>
    void set(const std::string& key, T value) {
        data_[key] = std::move(value);
    }

    template<typename T>
    const T& get(const std::string& key) const {
        auto it = data_.find(key);
        if (it == data_.end())
            throw std::out_of_range("DataPool: key not found: " + key);
        return std::any_cast<const T&>(it->second);
    }

    bool has(const std::string& key) const {
        return data_.count(key) > 0;
    }

    void clear() { data_.clear(); }

private:
    std::unordered_map<std::string, std::any> data_;
};
