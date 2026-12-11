#pragma once

#include <cmath>
#include <cstddef>
#include <optional>
#include <ranges>

namespace dsf {
  /// @brief The Measurement struct represents the mean of a quantity and its standard deviation
  /// @tparam T The type of the quantity
  /// @param mean The mean of the sample
  /// @param std The sample standard deviation (variance over n - 1), empty with fewer than two samples
  /// @param n The number of samples
  /// @param is_valid True if the measurement is valid, false otherwise (i.e. checks if the sample is not empty)
  template <typename T>
  struct Measurement {
    T mean = static_cast<T>(0);
    std::optional<T> std;
    std::size_t n = 0;
    bool is_valid = false;

    Measurement() = default;
    Measurement(T mean, std::optional<T> std, std::size_t n)
        : mean{mean}, std{std}, n{n}, is_valid{true} {}
    /// @brief Build the measurement from any input range (container, span or view) in a
    /// single pass, so lazy views such as std::views::filter can be used directly
    template <std::ranges::input_range TRange>
    Measurement(TRange&& data) {
      auto x_mean = static_cast<T>(0), x2_mean = static_cast<T>(0);
      for (auto const value : data) {
        x_mean += value;
        x2_mean += value * value;
        ++n;
      }
      if (n == 0) {
        return;
      }
      is_valid = true;
      mean = x_mean / n;
      if (n < 2) {
        return;
      }
      auto const variance = (x2_mean - n * mean * mean) / (n - 1);
      std = variance > static_cast<T>(0) ? std::sqrt(variance) : static_cast<T>(0);
    }
  };
}  // namespace dsf