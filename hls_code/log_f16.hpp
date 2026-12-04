#ifndef __SYNTHESIS__

#include <iostream>
#include <fstream>
#include <string>
#include <map>
#include <vector>
#include <cmath>
#include <functional>


float float16_to_float32(uint16_t binary) {
    int sign = (binary >> 15) & 0x1;
    int exponent = (binary >> 10) & 0x1F;
    int fraction = binary & 0x3FF;

    if (exponent == 0) {
        if (fraction == 0) {
            return sign ? -0.0f : 0.0f; // Zero
        } else {
            // Subnormal numbers
            return (sign ? -1.0f : 1.0f) * (fraction / std::pow(2, 10)) * std::pow(2, -14);
        }
    } else if (exponent == 0x1F) {
        if (fraction == 0) {
            return sign ? -INFINITY : INFINITY; // Infinity
        } else {
            return NAN; // NaN
        }
    } else {
        // Normalized number
        return (sign ? -1.0f : 1.0f) * (1.0f + fraction / std::pow(2, 10)) * std::pow(2, exponent - 15);
    }
}

class Probe {
public:
    // Capture float (automatically cast to double)
    void capture(const std::string& var_name, float value) {
        data[var_name].push_back(static_cast<double>(value));
    }

    // Capture half (with custom conversion)
    void capture(const std::string& var_name, half value) {
        double converted_value = double(float16_to_float32(value.m_data));
        data[var_name].push_back(converted_value);
    }

    // Capture fixed_point (with custom conversion)
    //void capture(const std::string& var_name, fixed_point value) {
    //    double converted_value = static_cast<double>(value.value) / 1000.0; // Example conversion
    //    data[var_name].push_back(converted_value);
    //}

    // Generic capture for other types (requires custom conversion function)
    template <typename T>
    void capture(const std::string& var_name, T value, std::function<double(T)> convert) {
        data[var_name].push_back(convert(value));
    }

    // Define custom conversion for custom_type
    // auto custom_to_double = [](custom_type ct) { return static_cast<double>(ct.value) / 100.0; };

    // Log statistics for all captured variables
    void log_statistics(const std::string& log_file) {
        std::ofstream out_file(log_file);
        if (!out_file.is_open()) {
            std::cerr << "Error: Could not open log file." << std::endl;
            return;
        }

        for (const auto& [var_name, values] : data) {
            double min_val = *std::min_element(values.begin(), values.end());
            double max_val = *std::max_element(values.begin(), values.end());
            double mean_val = std::accumulate(values.begin(), values.end(), 0.0) / values.size();

            out_file << "Variable: " << var_name << "\n"
                     << "  Min: " << min_val << "\n"
                     << "  Max: " << max_val << "\n"
                     << "  Mean: " << mean_val << "\n"
                     << "  Values: ";
            for (double val : values) {
                out_file << val << " ";
            }
            out_file << "\n\n";
        }

        out_file.close();
    }

private:
    std::map<std::string, std::vector<double>> data;
};

#endif // __SYNTHESIS