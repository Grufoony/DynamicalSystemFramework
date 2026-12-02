#include "Station.hpp"

#include <algorithm>
#include <format>
#include <stdexcept>

namespace dsf::mobility {
  Station::Station(Id id, Delay managementTime)
      : RoadJunction(id),
        m_managementTime{managementTime},
        m_tracks(this->capacity(), 0) {}

  Station::Station(Id id, geometry::Point point, Delay managementTime)
      : RoadJunction(id, point),
        m_managementTime{managementTime},
        m_tracks(this->capacity(), 0) {}

  Station::Station(RoadJunction const& node, Delay managementTime)
      : RoadJunction(node),
        m_managementTime{managementTime},
        m_tracks(this->capacity(), 0) {}

  void Station::setCapacity(std::size_t const capacity) {
    if (capacity == 0) {
      throw std::invalid_argument(
          std::format("Station {} needs at least one track", this->id()));
    }
    RoadJunction::setCapacity(capacity);
    m_tracks.resize(capacity, 0);
  }

  void Station::enqueue(std::unique_ptr<Train> pTrain) {
    auto const it{std::ranges::upper_bound(
        m_trains, pTrain, [](auto const& pLhs, auto const& pRhs) {
          return pLhs->type() != pRhs->type() ? pLhs->type() > pRhs->type()
                                              : pLhs->queueNumber() < pRhs->queueNumber();
        })};
    m_trains.insert(it, std::move(pTrain));
  }

  std::unique_ptr<Train> Station::dequeue(Id const trainId) {
    auto const it{
        std::ranges::find(m_trains, trainId, [](auto const& p) { return p->id(); })};
    if (it == m_trains.end()) {
      throw std::invalid_argument(
          std::format("Train {} is not in station {}", trainId, this->id()));
    }
    auto pTrain{std::move(*it)};
    m_trains.erase(it);
    return pTrain;
  }

  void Station::occupyTrack(std::time_t const time) {
    *std::ranges::min_element(m_tracks) = time + m_managementTime;
  }

  Delay Station::managementTime() const { return m_managementTime; }

  std::size_t Station::nFreeTracks(std::time_t const time) const {
    return std::ranges::count_if(
        m_tracks, [time](auto const freeTime) { return freeTime <= time; });
  }

  std::time_t Station::nextFreeTime() const {
    return *std::ranges::min_element(m_tracks);
  }

  double Station::density() const {
    return static_cast<double>(m_trains.size()) / this->capacity();
  }

  bool Station::isFull() const { return m_trains.size() >= this->capacity(); }
}  // namespace dsf::mobility
