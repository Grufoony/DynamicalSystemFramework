#pragma once

#include "../base/Edge.hpp"
#include "../utility/small_unordered_set.hpp"

#include <atomic>
#include <cstdint>
#include <format>
#include <memory>
#include <optional>
#include <string>

namespace dsf::mobility {
  enum class RoadStatus : std::uint8_t {
    OPEN = 0,
    CLOSED = 1,
  };

  class RoadNetwork;

  /// @brief The Road class represents a road in the network.
  class Road : public Edge {
    friend class RoadNetwork;

  protected:
    static double m_meanVehicleLength;
    // Bumped by every change which affects routing, see routingRevision
    static std::atomic<std::uint64_t> m_routingRevision;
    double m_length;
    double m_maxSpeed;
    int m_nLanes;
    std::size_t m_capacity;
    double m_transportCapacity;
    std::string m_name;
    bool m_hasPriority = false;
    small_unordered_set<Id> m_forbiddenTurns;  // Stores the forbidden turns (road ids)
    std::uint8_t m_mobilityClass = 0u;
    RoadStatus m_roadStatus = RoadStatus::OPEN;

    /// @brief Record a change which affects routing (see routingRevision)
    static void m_bumpRoutingRevision() noexcept;

  public:
    /// @brief Construct a new Road object
    /// @param id The road's id
    /// @param nodePair The road's node pair
    /// @param length The road's length, in meters (default is the mean vehicle length)
    /// @param nLanes The road's number of lanes (default is 1)
    /// @param maxSpeed The road's speed limit, in m/s (default is 50 km/h)
    /// @param name The road's name (default is an empty string)
    /// @param geometry The road's geometry (default is empty)
    /// @param capacity The road's capacity (default is the maximum number of vehicles that can fit in the road)
    /// @param transportCapacity The road's transport capacity (default is 1)
    Road(Id id,
         std::pair<Node*, Node*> nodePair,
         double length = m_meanVehicleLength,
         double maxSpeed = 13.8888888889,
         int nLanes = 1,
         std::string name = std::string(),
         geometry::PolyLine geometry = {},
         std::optional<int> capacity = std::nullopt,
         double transportCapacity = 1.);
    /// @brief Set the mean vehicle length, in meters (default is 5)
    /// @param meanVehicleLength The mean vehicle length
    /// @throws std::invalid_argument If the mean vehicle length is less or equal to 0
    static void setMeanVehicleLength(double meanVehicleLength);
    /// @brief Get the mean vehicle length
    /// @return double The mean vehicle length
    static double meanVehicleLength();
    /// @brief Get the routing revision, shared by all roads
    /// @details It changes whenever a road is opened or closed, or its maximum speed or
    ///   forbidden turns change, and when a node becomes a roundabout, a traffic light or a
    ///   station: the routes planned before may no longer be valid
    /// @return std::uint64_t The routing revision
    static std::uint64_t routingRevision() noexcept;

    /// @brief Set the maximum speed, in meters per second (default is 50 km/h)
    /// @param speed The maximum speed
    /// @throws std::invalid_argument If the speed is less or equal to 0
    void setMaxSpeed(double speed);
    /// @brief Set the capacity, in number of agents
    /// @param capacity The capacity
    /// @throws std::invalid_argument If the capacity is less or equal to 0
    void setCapacity(int capacity);
    /// @brief Set the transport capacity, in number of agents per lane and time step
    /// @param transportCapacity The transport capacity, enforced by each lane's exit gate
    ///   (see Lane::flowAccumulator)
    /// @throws std::invalid_argument If the transport capacity is less or equal to 0
    void setTransportCapacity(double transportCapacity);
    /// @brief Set the road's priority to true
    inline void setPriority() { m_hasPriority = true; }
    /// @brief Add a road id to the forbidden turns
    /// @param roadId The road id to add
    void addForbiddenTurn(Id roadId);
    /// @brief Replace the road's forbidden turns with the given set
    /// @param forbiddenTurns The set of forbidden turns
    void setForbiddenTurns(small_unordered_set<Id> forbiddenTurns);
    /// @brief Set the road type
    /// @param mobilityClass The road type
    inline void setMobilityClass(std::uint8_t const mobilityClass) {
      m_mobilityClass = mobilityClass;
    }
    /// @brief Set the road status
    /// @param status The road status
    void setStatus(RoadStatus const status);

    /// @brief Get the length, in meters
    /// @return double The length, in meters
    inline auto length() const noexcept { return m_length; }
    /// @brief Get the maximum speed, in meters per second
    /// @return double The maximum speed, in meters per second
    inline auto maxSpeed() const noexcept { return m_maxSpeed; }
    /// @brief Get the number of lanes
    /// @return int The number of lanes
    inline auto nLanes() const noexcept { return m_nLanes; }
    /// @brief Get the road's capacity, in number of agents
    /// @return int The road's capacity, in number of agents
    inline auto capacity() const noexcept { return m_capacity; }
    /// @brief Get the road's density in \f$m^{-1}\f$ or in \f$a.u.\f$, if normalized
    /// @tparam Normalized If true, the road's density is normalized by the road's capacity
    /// @return double, The road's density in \f$m^{-1}\f$ or in \f$a.u.\f$, if normalized
    template <bool Normalized>
    double density() const noexcept;
    /// @brief Check if the road is full
    /// @return bool, True if the road is full, false otherwise
    inline bool isFull() const final { return this->nAgents() >= this->capacity(); }
    /// @brief Check if the road is active (i.e., open)
    /// @return bool, True if the road is active, false otherwise
    inline bool isActive() const final { return m_roadStatus == RoadStatus::OPEN; }
    /// @brief Get the road's transport capacity, in number of agents per lane and time step
    /// @return double The road's transport capacity, in number of agents per lane and time step
    inline auto transportCapacity() const noexcept { return m_transportCapacity; }
    /// @brief Get the name
    /// @return std::string The name
    inline auto const& name() const noexcept { return m_name; }
    /// @brief Get the priority
    /// @return bool Whether the road has priority
    inline auto hasPriority() const noexcept { return m_hasPriority; }
    /// @brief Get the road's forbidden turns
    /// @return small_unordered_set<Id> const& The road's forbidden turns
    /// @details The forbidden turns are the road ids that are not allowed to be used by the agents
    ///          when they are on the road.
    inline auto const& forbiddenTurns() const noexcept { return m_forbiddenTurns; }
    /// @brief Get the road mobility class
    /// @return std::uint8_t The mobility class of the road, which is a number between 0 and 255
    inline auto mobilityClass() const noexcept { return m_mobilityClass; }

    /// @brief Get the road status
    /// @return RoadStatus The road status
    inline auto roadStatus() const noexcept { return m_roadStatus; }
    /// @brief Get the road's turn direction given the previous road angle
    /// @param previousStreetAngle The angle of the previous road
    /// @return Direction The turn direction
    /// @details The turn direction is the direction that the agent must take when it is on the road.
    ///          The possible values are:
    ///          - UTURN (abs of delta is greater than pi)
    ///          - STRAIGHT (abs of delta is less than pi /8)
    ///          - RIGHT (delta is negative and not covered by the above conditions)
    ///          - LEFT (delta is positive and not covered by the above conditions)
    Direction turnDirection(double const& previousStreetAngle) const;

    virtual std::size_t nAgents() const = 0;
  };

  template <bool Normalized>
  inline double Road::density() const noexcept {
    if constexpr (Normalized) {
      return this->nAgents() / static_cast<double>(this->capacity());
    }
    return this->nAgents() / (this->length() * this->nLanes());
  }
}  // namespace dsf::mobility

template <>
struct std::formatter<dsf::mobility::RoadStatus> {
  constexpr auto parse(std::format_parse_context& ctx) { return ctx.begin(); }
  template <typename FormatContext>
  auto format(dsf::mobility::RoadStatus const& status, FormatContext&& ctx) const {
    std::string_view name;
    switch (status) {
      case dsf::mobility::RoadStatus::OPEN:
        name = "OPEN";
        break;
      case dsf::mobility::RoadStatus::CLOSED:
        name = "CLOSED";
        break;
      default:
        name = "UNKNOWN";
        break;
    }
    return std::format_to(ctx.out(), "{}", name);
  }
};