#include "Road.hpp"

#include <cassert>
#include <cmath>
#include <format>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace dsf::mobility {
  double Road::m_meanVehicleLength = 5.;
  std::atomic<std::uint64_t> Road::m_routingRevision{0};

  void Road::m_bumpRoutingRevision() noexcept {
    m_routingRevision.fetch_add(1, std::memory_order_relaxed);
  }
  std::uint64_t Road::routingRevision() noexcept {
    return m_routingRevision.load(std::memory_order_relaxed);
  }

  Road::Road(Id id,
             std::pair<Node*, Node*> nodePair,
             double length,
             double maxSpeed,
             int nLanes,
             std::string name,
             geometry::PolyLine polyline,
             std::optional<int> capacity,
             double transportCapacity)
      : Edge(id, std::move(nodePair), std::move(polyline)),
        m_length{length},
        m_maxSpeed{maxSpeed},
        m_nLanes{nLanes},
        m_name{std::move(name)} {
    if (!(length > 0.)) {
      throw std::invalid_argument(
          std::format("The length of a road ({}) must be greater than 0.", length));
    }
    if (!(maxSpeed > 0.)) {
      throw std::invalid_argument(std::format(
          "The maximum speed of a road ({}) must be greater than 0.", maxSpeed));
    }
    if (nLanes < 1) {
      throw std::invalid_argument(std::format(
          "The number of lanes of a road ({}) must be greater than 0.", nLanes));
    }
    m_capacity = capacity.value_or(std::ceil((length * nLanes) / m_meanVehicleLength));
    if (m_capacity < 1) {
      throw std::invalid_argument(
          std::format("The capacity of a road ({}) must be greater than 0.", m_capacity));
    }
    if (transportCapacity <= 0.) {
      throw std::invalid_argument(
          std::format("The transport capacity of a road ({}) must be greater than 0.",
                      transportCapacity));
    }
    m_transportCapacity = transportCapacity;
  }
  void Road::setMeanVehicleLength(double meanVehicleLength) {
    if (!(meanVehicleLength > 0.)) {
      throw std::invalid_argument(std::format(
          "The mean vehicle length ({}) must be greater than 0.", meanVehicleLength));
    }
    m_meanVehicleLength = meanVehicleLength;
  }
  double Road::meanVehicleLength() { return m_meanVehicleLength; }

  void Road::addForbiddenTurn(Id roadId) {
    m_forbiddenTurns.insert(roadId);
    m_bumpRoutingRevision();
  }
  void Road::setForbiddenTurns(small_unordered_set<Id> forbiddenTurns) {
    m_forbiddenTurns = std::move(forbiddenTurns);
    m_bumpRoutingRevision();
  }
  void Road::setStatus(RoadStatus const status) {
    m_roadStatus = status;
    m_bumpRoutingRevision();
  }

  void Road::setMaxSpeed(double speed) {
    if (speed <= 0.) {
      throw std::invalid_argument(
          std::format("The maximum speed of a road ({}) must be greater than 0.", speed));
    }
    m_maxSpeed = speed;
    m_bumpRoutingRevision();
  }
  void Road::setCapacity(int capacity) {
    if (capacity < 1) {
      throw std::invalid_argument(
          std::format("The capacity of a road ({}) must be greater than 0.", capacity));
    }
    m_capacity = capacity;
  }
  void Road::setTransportCapacity(double transportCapacity) {
    if (transportCapacity <= 0.) {
      throw std::invalid_argument(
          std::format("The transport capacity of a road ({}) must be greater than 0.",
                      transportCapacity));
    }
    m_transportCapacity = transportCapacity;
  }

  Direction Road::turnDirection(double const& previousStreetAngle) const {
    auto const deltaAngle{this->deltaAngle(previousStreetAngle)};
    if (std::abs(deltaAngle) >= std::numbers::pi) {
      return Direction::UTURN;
    }
    if (std::abs(deltaAngle) < std::numbers::pi / 8) {
      return Direction::STRAIGHT;
    }
    if (deltaAngle < 0.) {
      return Direction::RIGHT;
    }
    return Direction::LEFT;
  }
};  // namespace dsf::mobility