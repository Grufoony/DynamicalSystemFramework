#pragma once

#include "../base/Node.hpp"
#include "../utility/FlowAccumulator.hpp"
#include "Street.hpp"

#include <atomic>
#include <cstdint>
#include <format>
#include <ranges>
#include <span>

#include <tbb/concurrent_vector.h>

namespace dsf::mobility {
  class RoadJunction : public Node {
    std::size_t m_capacity;
    double m_transportCapacity;
    FlowAccumulator m_flowAccumulator;  // Exit gate
    // A dynamics may step only the junctions which are awake, i.e. which may hold agents, in
    // themselves or on their ingoing streets: a junction it put to sleep tells it when it
    // wakes up (see reportWakeUps)
    tbb::concurrent_vector<std::uint32_t>* m_pWokenJunctions{nullptr};
    std::uint32_t m_wakeUpIndex{0};
    std::atomic<bool> m_bAwake{true};

    // A RoadNetwork only links streets to road junctions, so the cast is safe
    template <typename TStreet>
    static auto m_asStreets(std::span<Edge* const> edges) noexcept {
      return edges | std::views::transform(
                         [](Edge* pEdge) { return static_cast<TStreet*>(pEdge); });
    }

  public:
    explicit RoadJunction(Id id);
    RoadJunction(Id id, geometry::Point coords);
    RoadJunction(RoadJunction const& other);

    RoadJunction& operator=(RoadJunction const& other) {
      if (this != &other) {
        Node::operator=(other);
        m_capacity = other.m_capacity;
        m_transportCapacity = other.m_transportCapacity;
        m_flowAccumulator = other.m_flowAccumulator;
      }
      return *this;
    }

    /// @brief Set the junction's capacity
    /// @param capacity The junction's capacity
    virtual void setCapacity(std::size_t const capacity);
    /// @brief Set the junction's transport capacity
    /// @param capacity The junction's transport capacity, i.e. the number of agents per time
    ///   step it can release, enforced by its exit gate (see flowAccumulator())
    void setTransportCapacity(double capacity);
    /// @brief Set where the junction reports that it woke up (see wake())
    /// @param pWokenJunctions The list the junction appends its index to when it wakes up,
    ///   which must outlive it, or nullptr to report nothing (the default)
    /// @param index The index of the junction in that list
    /// @details Copies of the junction do not report.
    inline void reportWakeUps(tbb::concurrent_vector<std::uint32_t>* pWokenJunctions,
                              std::uint32_t const index = 0) noexcept {
      m_pWokenJunctions = pWokenJunctions;
      m_wakeUpIndex = index;
    }
    /// @brief Wake the junction up, as it now holds an agent, in itself or on an ingoing
    ///   street: called by Street::addAgent, Street::setQueue and by the junctions which
    ///   host agents
    /// @details Thread-safe. A junction which was asleep reports it (see reportWakeUps).
    inline void wake() {
      if (!m_bAwake.load(std::memory_order_relaxed) && !m_bAwake.exchange(true) &&
          m_pWokenJunctions != nullptr) {
        m_pWokenJunctions->push_back(m_wakeUpIndex);
      }
    }
    /// @brief Put the junction to sleep: it holds no agent, in itself or on its ingoing
    ///   streets, until it is woken up (see wake())
    inline void sleep() noexcept { m_bAwake = false; }
    /// @brief Check whether the junction is awake (the default)
    inline bool isAwake() const noexcept { return m_bAwake; }

    /// @brief Get the junction's capacity
    /// @return std::size_t The junction's capacity
    inline std::size_t capacity() const { return m_capacity; }
    /// @brief Get the junction's transport capacity
    /// @return double The junction's transport capacity
    inline double transportCapacity() const { return m_transportCapacity; }
    /// @brief Get the junction's exit gate, refilled by the transport capacity at each time step
    /// @return FlowAccumulator& The exit gate
    inline FlowAccumulator& flowAccumulator() noexcept { return m_flowAccumulator; }
    inline FlowAccumulator const& flowAccumulator() const noexcept {
      return m_flowAccumulator;
    }
    /// @brief Get the junction's ingoing streets
    /// @return A random-access view of Street pointers, in insertion order
    inline auto ingoingEdges() noexcept {
      return m_asStreets<Street>(Node::ingoingEdges());
    }
    inline auto ingoingEdges() const noexcept {
      return m_asStreets<Street const>(Node::ingoingEdges());
    }
    /// @brief Get the junction's outgoing streets
    /// @return A random-access view of Street pointers, in insertion order
    inline auto outgoingEdges() noexcept {
      return m_asStreets<Street>(Node::outgoingEdges());
    }
    inline auto outgoingEdges() const noexcept {
      return m_asStreets<Street const>(Node::outgoingEdges());
    }

    virtual inline double density() const { return 0.; }
    virtual inline bool isFull() const { return true; }

    virtual constexpr bool isIntersection() const noexcept { return false; }
    virtual constexpr bool isTrafficLight() const noexcept { return false; }
    virtual constexpr bool isRoundabout() const noexcept { return false; }
  };

  // A RoadNetwork only links streets to road junctions, so the casts below are safe
  inline RoadJunction* Street::source() noexcept {
    return static_cast<RoadJunction*>(Edge::source());
  }
  inline RoadJunction const* Street::source() const noexcept {
    return static_cast<RoadJunction const*>(Edge::source());
  }
  inline RoadJunction* Street::target() noexcept {
    return static_cast<RoadJunction*>(Edge::target());
  }
  inline RoadJunction const* Street::target() const noexcept {
    return static_cast<RoadJunction const*>(Edge::target());
  }
}  // namespace dsf::mobility

// Specialization of std::formatter for dsf::mobility::RoadJunction
template <>
struct std::formatter<dsf::mobility::RoadJunction> {
  constexpr auto parse(format_parse_context& ctx) { return ctx.begin(); }
  template <typename FormatContext>
  auto format(dsf::mobility::RoadJunction const& junction, FormatContext&& ctx) const {
    auto out =
        std::format_to(ctx.out(),
                       "RoadJunction(id: {}, name: {}, capacity: {}, transportCapacity: "
                       "{}, coords: ",
                       junction.id(),
                       junction.name(),
                       junction.capacity(),
                       junction.transportCapacity());
    if (junction.geometry().has_value()) {
      out = std::format_to(out, "{})", *junction.geometry());
    } else {
      out = std::format_to(out, "N/A)");
    }
    return out;
  }
};