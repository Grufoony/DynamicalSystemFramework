#pragma once

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <vector>

namespace dsf {
  /// @brief A set meant for a handful of elements, stored unsorted in a vector
  /// @details The elements are unique and kept in insertion order in contiguous memory.
  ///          Lookups are a linear scan, which for a few elements is cheaper than a tree or
  ///          a hash table, and an empty set does not allocate. Two sets with the same
  ///          elements compare equal, whatever the insertion order.
  /// @tparam T The type of the elements, which must be comparable with ==
  template <typename T>
  class small_unordered_set {
    std::vector<T> m_data;

  public:
    using const_iterator = typename std::vector<T>::const_iterator;

    small_unordered_set() = default;
    /// @brief Construct a new small_unordered_set object
    /// @param values The elements; repeated ones are kept once
    small_unordered_set(std::initializer_list<T> values) {
      for (auto const& value : values) {
        insert(value);
      }
    }

    /// @brief Insert an element, if not already in the set
    /// @param value The element to insert
    /// @return bool True if the element has been inserted, false if it was already there
    bool insert(T const& value) {
      if (contains(value)) {
        return false;
      }
      m_data.push_back(value);
      return true;
    }
    /// @brief Check if an element is in the set
    /// @param value The element to look for
    /// @return bool True if the element is in the set
    bool contains(T const& value) const noexcept {
      return std::ranges::find(m_data, value) != m_data.end();
    }

    bool empty() const noexcept { return m_data.empty(); }
    std::size_t size() const noexcept { return m_data.size(); }
    const_iterator begin() const noexcept { return m_data.begin(); }
    const_iterator end() const noexcept { return m_data.end(); }

    friend bool operator==(small_unordered_set const& lhs,
                           small_unordered_set const& rhs) noexcept {
      return lhs.size() == rhs.size() && std::ranges::all_of(lhs, [&rhs](T const& value) {
               return rhs.contains(value);
             });
    }
  };
}  // namespace dsf
