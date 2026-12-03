/// @file      /src/dsf/mobility/Station.hpp
/// @brief     Defines the Station class.
///
/// @details   The Station class represents a train station in the network.
///            It is a derived class of the RoadJunction class.

#pragma once

#include "RoadJunction.hpp"
#include "Train.hpp"

#include <ctime>
#include <memory>
#include <vector>

namespace dsf::mobility {
  /// @brief The Station class represents a train station in the network.
  /// @details A station has as many tracks as its capacity. A train departs from a free
  ///   track, which is then busy for the station's management time. The trains waiting in
  ///   the station are kept in order of priority: the highest type first and, among trains
  ///   of the same type, the lowest queue number first.
  class Station : public RoadJunction {
  private:
    Delay m_managementTime;
    std::vector<std::time_t> m_tracks;  // The time step from which each track is free
    std::vector<std::unique_ptr<Train>> m_trains;
    std::size_t m_congestion{0};

  public:
    /// @brief Construct a new Station object
    /// @param id The station's id
    /// @param managementTime The time it takes between two train departures from a track
    Station(Id id, Delay managementTime);
    /// @brief Construct a new Station object
    /// @param id The station's id
    /// @param point A geometry::Point containing the station's coordinates
    /// @param managementTime The time it takes between two train departures from a track
    Station(Id id, geometry::Point point, Delay managementTime);
    /// @brief Construct a new Station object
    /// @param node A Node object representing the station
    /// @param managementTime The time it takes between two train departures from a track
    Station(RoadJunction const& node, Delay managementTime);
    Station(Station const&) = delete;

    /// @brief Set the station's capacity, i.e. its number of tracks
    /// @param capacity The number of tracks: new tracks are free
    /// @throws std::invalid_argument if the capacity is zero
    void setCapacity(std::size_t const capacity) override;
    /// @brief Put a train in the station
    /// @param pTrain The train
    void enqueue(std::unique_ptr<Train> pTrain);
    /// @brief Remove a train from the station
    /// @param trainId The id of the train
    /// @return std::unique_ptr<Train> The train
    /// @throws std::invalid_argument if the train is not in the station
    std::unique_ptr<Train> dequeue(Id const trainId);
    /// @brief Make a free track busy for the management time, because of a departure
    /// @param time The time step of the departure
    void occupyTrack(std::time_t const time);
    /// @brief Count a train which could not depart at its planned time
    inline void increaseCongestion() noexcept { ++m_congestion; }

    /// @brief Get the time it takes between two train departures from a track
    /// @return The management time
    Delay managementTime() const;
    /// @brief Get the trains in the station
    /// @return std::vector<std::unique_ptr<Train>> const& The trains, in order of priority
    inline auto const& trains() const noexcept { return m_trains; }
    /// @brief Get the number of tracks which are free at a given time
    /// @param time The time step
    /// @return std::size_t The number of tracks no departure keeps busy at that time
    std::size_t nFreeTracks(std::time_t const time) const;
    /// @brief Get the first time step at which a track is free
    /// @return std::time_t The time step: any time not before it has a free track
    std::time_t nextFreeTime() const;
    /// @brief Get the number of times a train could not depart at its planned time
    /// @return std::size_t The number of postponed departures
    inline std::size_t congestion() const noexcept { return m_congestion; }
    /// @brief Get the train density of the station
    /// @return The train density of the station
    double density() const override;
    /// @brief Check if the station is full
    /// @return True if the station is full, false otherwise
    bool isFull() const override;
    /// @brief Check if the node is a station
    /// @return True
    constexpr bool isStation() const noexcept final { return true; }
  };
}  // namespace dsf::mobility
