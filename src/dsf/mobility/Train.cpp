#include "Train.hpp"

#include <cassert>
#include <format>
#include <stdexcept>
#include <utility>

namespace dsf::mobility {
  Train::Train(Id const id,
               std::time_t const spawnTime,
               std::string name,
               train_t const type,
               std::vector<TrainStop> stops)
      : Agent(id,
              spawnTime,
              std::nullopt,
              stops.empty() ? std::nullopt : std::make_optional(stops.front().stationId)),
        m_name{std::move(name)},
        m_type{type},
        m_stops{std::move(stops)} {
    if (m_stops.size() < 2) {
      throw std::invalid_argument(
          std::format("The timetable of train {} has {} stops, at least 2 are needed",
                      id,
                      m_stops.size()));
    }
    m_departure = m_stops.front().departure;
  }

  void Train::postpone(std::time_t const departure) {
    assert(departure > m_departure);
    m_departure = departure;
    ++m_congestion;
  }

  void Train::depart(std::time_t const arrival) {
    if (isAtLastStop()) {
      throw std::logic_error(
          std::format("Train {} cannot depart from its last stop", this->id()));
    }
    m_departureDelay += m_departure - m_stops[m_stopIndex].departure;
    ++m_stopIndex;
    auto const& stop{m_stops[m_stopIndex]};
    m_arrivalDelay += arrival - stop.arrival;
    this->setFreeTime(arrival);
    if (isAtLastStop()) {
      m_departure = std::numeric_limits<std::time_t>::max();
    } else {
      m_departure = arrival > stop.departure ? arrival + 1 : stop.departure;
    }
  }

  std::time_t Train::scheduledTravelTime() const {
    if (isAtLastStop()) {
      throw std::logic_error(
          std::format("Train {} has no stop after its last one", this->id()));
    }
    return m_stops[m_stopIndex + 1].arrival - m_stops[m_stopIndex].departure;
  }

  double Train::meanArrivalDelay() const noexcept {
    return m_stopIndex == 0 ? 0. : static_cast<double>(m_arrivalDelay) / m_stopIndex;
  }
  double Train::meanDepartureDelay() const noexcept {
    return m_stopIndex == 0 ? 0. : static_cast<double>(m_departureDelay) / m_stopIndex;
  }
}  // namespace dsf::mobility
