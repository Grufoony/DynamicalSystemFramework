/// @file       /src/dsf/mobility/Train.hpp
/// @brief      Defines the Train class.
///
/// @details    This file contains the definition of the Train class.
///             A Train is an Agent which follows a timetable: an ordered list of stations,
///             each with a scheduled arrival and departure time step.

#pragma once

#include "Agent.hpp"
#include "../utility/Typedef.hpp"

#include <ctime>
#include <limits>
#include <string>
#include <vector>

namespace dsf::mobility {
  /// @brief A stop of a train's timetable
  struct TrainStop {
    /// @brief The id of the station
    Id stationId;
    /// @brief The scheduled arrival time step (unused for the first stop)
    std::time_t arrival;
    /// @brief The scheduled departure time step (unused for the last stop)
    std::time_t departure;
  };

  /// @brief The Train class represents a train following a timetable.
  /// @details Between its stops a train travels the street joining them, with its free
  ///   time set to its arrival; at a stop it waits in the Station for its departure. Its
  ///   type gives its priority: a higher type departs first.
  class Train : public Agent {
  private:
    std::string m_name;
    train_t m_type;
    std::vector<TrainStop> m_stops;
    std::size_t m_stopIndex{0};  // The stop the train departs next from
    std::time_t m_departure;     // Planned departure from that stop
    std::time_t m_arrivalDelay{0};
    std::time_t m_departureDelay{0};
    std::size_t m_congestion{0};
    std::size_t m_queueNumber{0};

  public:
    /// @brief Construct a new Train object, waiting at its first stop
    /// @param id The train's id
    /// @param spawnTime The time step at which the train is created
    /// @param name The train's name
    /// @param type The train's type
    /// @param stops The train's timetable, in travel order
    /// @throws std::invalid_argument if the timetable has less than two stops
    Train(Id const id,
          std::time_t const spawnTime,
          std::string name,
          train_t const type,
          std::vector<TrainStop> stops);

    /// @brief Set the train's type
    /// @param type The train's type
    inline void setType(train_t const type) noexcept { m_type = type; }
    /// @brief Set the train's number in the queue of the station it departs next from
    /// @param queueNumber The number: among trains of the same type, the lowest goes first
    inline void setQueueNumber(std::size_t const queueNumber) noexcept {
      m_queueNumber = queueNumber;
    }
    /// @brief Postpone the departure from the current stop
    /// @param departure The new departure time step
    /// @details Counts as a congestion event for the train (see congestion())
    void postpone(std::time_t const departure);
    /// @brief Leave the current stop, at the planned departure time, for the next one
    /// @param arrival The time step at which the train reaches the next stop, which becomes
    ///   its free time
    /// @details The delays of this departure and of this arrival are added to the train's
    ///   ones. From the next stop the train plans to leave on schedule or, if it gets there
    ///   later than that, one time step after its arrival.
    /// @throws std::logic_error if the train is at its last stop
    void depart(std::time_t const arrival);

    /// @brief Get the train's name
    /// @return std::string const& The train's name
    inline auto const& name() const noexcept { return m_name; }
    /// @brief Get the train's type
    /// @return train_t The train's type
    inline train_t type() const noexcept { return m_type; }
    /// @brief Get the train's timetable
    /// @return std::vector<TrainStop> const& The stops, in travel order
    inline auto const& stops() const noexcept { return m_stops; }
    /// @brief Get the index of the stop the train departs next from
    /// @return std::size_t The index: the stop the train waits at or travels to
    inline std::size_t stopIndex() const noexcept { return m_stopIndex; }
    /// @brief Get the station the train departs next from
    /// @return Id The id of the station the train waits at or travels to
    inline Id stationId() const noexcept { return m_stops[m_stopIndex].stationId; }
    /// @brief Check if the train has no more departures
    /// @return bool True if the train waits at, or travels to, its last stop
    inline bool isAtLastStop() const noexcept {
      return m_stopIndex + 1 == m_stops.size();
    }
    /// @brief Get the planned departure from the station the train departs next from
    /// @return std::time_t The time step, or the largest std::time_t at the last stop
    inline std::time_t departure() const noexcept { return m_departure; }
    /// @brief Get the scheduled travel time from the current stop to the next one
    /// @return std::time_t The scheduled travel time
    /// @throws std::logic_error if the train is at its last stop
    std::time_t scheduledTravelTime() const;
    /// @brief Get the scheduled duration of the whole trip
    /// @return std::time_t The time between the first departure and the last arrival
    inline std::time_t duration() const noexcept {
      return m_stops.back().arrival - m_stops.front().departure;
    }
    /// @brief Get the mean arrival delay over the stops reached so far
    /// @return double The mean difference between actual and scheduled arrival (negative if
    ///   early), 0 if the train has not left its first stop
    double meanArrivalDelay() const noexcept;
    /// @brief Get the mean departure delay over the stops left so far
    /// @return double The mean difference between actual and scheduled departure, 0 if the
    ///   train has not left its first stop
    double meanDepartureDelay() const noexcept;
    /// @brief Get the number of times the train's departure has been postponed
    /// @return std::size_t The number of postponements
    inline std::size_t congestion() const noexcept { return m_congestion; }
    /// @brief Get the train's number in the queue of the station it departs next from
    /// @return std::size_t The number: among trains of the same type, the lowest goes first
    inline std::size_t queueNumber() const noexcept { return m_queueNumber; }
  };
}  // namespace dsf::mobility
