#include "TrainDynamics.hpp"
#include "../utility/csv_writer.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <format>
#include <stdexcept>

#include <csv.hpp>
#include <spdlog/spdlog.h>

namespace dsf::mobility {
  TrainDynamics::TrainDynamics(RoadNetwork&& graph, std::optional<unsigned int> seed)
      : Dynamics<RoadNetwork>(std::move(graph), seed) {
    for (auto const& [nodeId, pNode] : this->graph().nodes()) {
      if (pNode->isStation()) {
        m_stations.push_back(static_cast<Station*>(pNode));
      }
    }
    std::ranges::sort(m_stations, {}, &Station::id);
    m_departures.resize(m_stations.size());
    m_nextEvents.resize(m_stations.size(), std::numeric_limits<std::time_t>::max());
  }

  std::size_t TrainDynamics::m_stationIndex(Id const stationId) const {
    return static_cast<std::size_t>(
        std::ranges::lower_bound(m_stations, stationId, {}, &Station::id) -
        m_stations.begin());
  }

  void TrainDynamics::setTravelTimeNoise(double const location,
                                         double const rate,
                                         double const asymmetry) {
    if (!(rate > 0.) || !(asymmetry > 0.)) {
      throw std::invalid_argument(
          std::format("The rate ({}) and the asymmetry ({}) of the travel time noise "
                      "must be positive",
                      rate,
                      asymmetry));
    }
    m_noiseLocation = location;
    m_noiseScale = 1. / rate;
    m_noiseAsymmetry = asymmetry;
  }

  std::time_t TrainDynamics::m_travelTime(Train const& train) const {
    auto noise{m_noiseLocation};
    if (m_noiseScale > 0.) {
      // SplitMix64 of the seed, the train and the stop: the same noise on every platform,
      // whichever thread asks for it
      auto z{
          (this->seed() + 0x9E3779B97F4A7C15ULL * train.id()) ^
          (0x9E3779B97F4A7C15ULL * (static_cast<std::uint64_t>(train.stopIndex()) + 1))};
      z += 0x9E3779B97F4A7C15ULL;
      z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
      z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
      z ^= z >> 31;
      // Uniform in (0, 1), from the top 53 bits
      auto const u{(static_cast<double>(z >> 11) + 0.5) * 0x1.0p-53};
      // Inverse of the cumulative distribution of the asymmetric Laplace
      auto const k2{m_noiseAsymmetry * m_noiseAsymmetry};
      noise += m_noiseScale * (u * (1. + k2) >= k2
                                   ? -std::log((1. + k2) * (1. - u)) / m_noiseAsymmetry
                                   : m_noiseAsymmetry * std::log(u * (1. + k2) / k2));
    }
    return std::max<std::time_t>(
        static_cast<std::time_t>(train.scheduledTravelTime() * (1. + noise)), 1);
  }

  void TrainDynamics::m_evolveStation(std::size_t const stationIndex) {
    auto const now{this->time_step()};
    auto& nextEvent{m_nextEvents[stationIndex]};
    if (nextEvent > now) {
      return;
    }
    auto& station{*m_stations[stationIndex]};
    // The trains reaching the station. Its ingoing streets only hold trains, put there by
    // this dynamics, and during this phase no other station touches them
    for (auto* pStreet : station.ingoingEdges()) {
      auto& movingTrains{pStreet->movingAgents()};
      while (!movingTrains.empty() && movingTrains.top()->freeTime() <= now) {
        std::unique_ptr<Train> pTrain{
            static_cast<Train*>(pStreet->dequeueMovingAgent().release())};
        if (pTrain->isAtLastStop()) {
          m_arrivedTrains.push_back(std::move(pTrain));
        } else {
          station.enqueue(std::move(pTrain));
        }
      }
    }
    // The trains departing within a management time, in order of priority: the ones in the
    // station and the ones still travelling to it
    auto const horizon{now + station.managementTime()};
    nextEvent = std::numeric_limits<std::time_t>::max();
    std::vector<Train*> board;
    auto const addToBoard = [&](Train* pTrain) {
      if (pTrain->departure() < horizon) {
        board.push_back(pTrain);
      } else {
        // The first time step at which the train is on the board
        nextEvent =
            std::min(nextEvent, pTrain->departure() - station.managementTime() + 1);
      }
    };
    for (auto const& pTrain : station.trains()) {
      addToBoard(pTrain.get());
    }
    for (auto* pStreet : station.ingoingEdges()) {
      for (auto const& pAgent : pStreet->movingAgents()) {
        nextEvent = std::min(nextEvent, pAgent->freeTime());
        addToBoard(static_cast<Train*>(pAgent.get()));
      }
    }
    std::ranges::sort(board, [](Train const* pLhs, Train const* pRhs) {
      return pLhs->type() != pRhs->type() ? pLhs->type() > pRhs->type()
                                          : pLhs->queueNumber() < pRhs->queueNumber();
    });
    // The departures, later than now, of the trains before the current one, sorted
    std::vector<std::time_t> upcoming;
    for (std::size_t i{0}; i < board.size(); ++i) {
      auto* pTrain{board[i]};
      if (pTrain->departure() > now) {
        upcoming.insert(std::ranges::upper_bound(upcoming, pTrain->departure()),
                        pTrain->departure());
        continue;
      }
      assert(pTrain->departure() == now);
      // Each of those trains must find a free track, besides the one this train takes
      std::size_t nTracks{1};
      auto it{upcoming.begin()};
      while (it != upcoming.end() && station.nFreeTracks(*it) > nTracks) {
        ++nTracks;
        ++it;
      }
      if (it != upcoming.end()) {
        // This train waits for that departure, and so do the trains after it
        auto const departure{*it + 1};
        station.increaseCongestion();
        for (auto j{i}; j < board.size(); ++j) {
          if (board[j]->departure() < departure) {
            board[j]->postpone(departure);
          }
        }
        break;
      }
      if (auto const freeTime{station.nextFreeTime()}; freeTime > now) {
        pTrain->postpone(freeTime);
        station.increaseCongestion();
        continue;
      }
      // The train departs
      auto const nextStationId{pTrain->stops()[pTrain->stopIndex() + 1].stationId};
      auto const outgoingStreets{station.outgoingEdges()};
      auto const itStreet{
          std::ranges::find_if(outgoingStreets, [nextStationId](Street const* pStreet) {
            return pStreet->target()->id() == nextStationId;
          })};
      assert(itStreet != outgoingStreets.end());
      station.occupyTrack(now);
      auto const arrival{now + m_travelTime(*pTrain)};
      auto pDeparting{station.dequeue(pTrain->id())};
      pDeparting->depart(arrival);
      if (pDeparting->type() > train_t::IC &&
          arrival - pDeparting->stops()[pDeparting->stopIndex()].arrival >
              m_priorityLossDelay) {
        pDeparting->setType(train_t::IC);
      }
      m_departures[stationIndex].emplace_back(*itStreet, std::move(pDeparting));
    }
    // The postponed trains, and the ones not due yet, are still on the board
    if (std::ranges::any_of(board, [&station](Train const* pTrain) {
          return pTrain->stationId() == station.id();
        })) {
      nextEvent = now + 1;
    }
  }

  void TrainDynamics::addTrain(std::string name,
                               train_t const type,
                               std::vector<TrainStop> stops) {
    auto pTrain{std::make_unique<Train>(
        m_nTrains, this->time_step(), std::move(name), type, std::move(stops))};
    auto const& trainStops{pTrain->stops()};
    if (trainStops.front().departure < this->time_step()) {
      throw std::invalid_argument(
          std::format("Train {} departs at time {}, before the current time {}",
                      pTrain->name(),
                      trainStops.front().departure,
                      this->time_step()));
    }
    for (std::size_t i{0}; i < trainStops.size(); ++i) {
      auto const stationId{trainStops[i].stationId};
      if (auto const index{m_stationIndex(stationId)};
          index == m_stations.size() || m_stations[index]->id() != stationId) {
        throw std::invalid_argument(
            std::format("Train {} stops at node {}, which is not a station",
                        pTrain->name(),
                        stationId));
      }
      if (i > 0 && m_graph->street(trainStops[i - 1].stationId, stationId) == nullptr) {
        throw std::invalid_argument(
            std::format("Train {} goes from station {} to station {}, but there is no "
                        "street between them",
                        pTrain->name(),
                        trainStops[i - 1].stationId,
                        stationId));
      }
    }
    pTrain->setQueueNumber(m_nQueueNumbers++);
    auto const stationIndex{m_stationIndex(trainStops.front().stationId)};
    auto& station{*m_stations[stationIndex]};
    m_nextEvents[stationIndex] = std::min(
        m_nextEvents[stationIndex], pTrain->departure() - station.managementTime() + 1);
    station.enqueue(std::move(pTrain));
    ++m_nTrains;
  }

  void TrainDynamics::importTrains(std::string const& fileName,
                                   std::unordered_map<std::string, train_t> const& types) {
    if (!std::filesystem::exists(fileName)) {
      throw std::invalid_argument(std::format("File {} does not exist", fileName));
    }
    std::unordered_map<std::string, Id> stationIds;
    for (auto const* pStation : m_stations) {
      stationIds.emplace(pStation->name(), pStation->id());
    }
    Id nextStreetId{0};
    for (auto const& [streetId, pStreet] : m_graph->edges()) {
      nextStreetId = std::max(nextStreetId, streetId + 1);
    }
    // The items of a list written as ['A', 'B'] or [1, 2]
    auto const parseList = [](std::string const& list) {
      std::vector<std::string> items;
      std::string item;
      for (auto const c : list) {
        if (c == ',' || c == ']') {
          items.push_back(std::move(item));
          item.clear();
        } else if (c != '[' && c != '\'' && c != ' ') {
          item.push_back(c);
        }
      }
      return items;
    };

    // The whole file is read before adding anything, so that a wrong row adds no train
    struct TrainRow {
      std::string name;
      train_t type;
      std::vector<TrainStop> stops;
    };
    std::vector<TrainRow> trainRows;
    csv::CSVFormat format;
    format.delimiter(',').quote('"').no_header();
    csv::CSVReader reader(fileName, format);
    for (auto const& row : reader) {
      auto const name{row[0].get<std::string>()};
      auto const trainClass{row[1].get<std::string>()};
      std::optional<train_t> type;
      if (types.empty()) {
        type = trainTypeFromString(trainClass);
      } else if (auto const it{types.find(trainClass)}; it != types.end()) {
        type = it->second;
      }
      if (!type.has_value()) {
        throw std::invalid_argument(
            std::format("Train {} has an unknown class: {}", name, trainClass));
      }
      auto const stationNames{parseList(row[2].get<std::string>())};
      auto const departures{parseList(row[3].get<std::string>())};
      auto const arrivals{parseList(row[4].get<std::string>())};
      if (departures.size() != stationNames.size() ||
          arrivals.size() != stationNames.size()) {
        throw std::invalid_argument(
            std::format("Train {} has {} stations, {} departures and {} arrivals",
                        name,
                        stationNames.size(),
                        departures.size(),
                        arrivals.size()));
      }
      std::vector<TrainStop> stops;
      stops.reserve(stationNames.size());
      for (std::size_t i{0}; i < stationNames.size(); ++i) {
        auto const it{stationIds.find(stationNames[i])};
        if (it == stationIds.end()) {
          throw std::invalid_argument(std::format(
              "Train {} stops at an unknown station: {}", name, stationNames[i]));
        }
        stops.push_back({.stationId = it->second,
                         .arrival = std::stol(arrivals[i]),
                         .departure = std::stol(departures[i])});
      }
      trainRows.push_back({name, *type, std::move(stops)});
    }
    for (auto& [name, type, stops] : trainRows) {
      for (std::size_t i{1}; i < stops.size(); ++i) {
        if (m_graph->street(stops[i - 1].stationId, stops[i].stationId) == nullptr) {
          m_graph->addStreet(nextStreetId++,
                             std::make_pair(stops[i - 1].stationId, stops[i].stationId));
        }
      }
      this->addTrain(std::move(name), type, std::move(stops));
    }
    spdlog::debug("Imported {} trains from {}", trainRows.size(), fileName);
  }

  void TrainDynamics::evolve() {
    auto const grainSize{
        std::max<std::size_t>(1, m_stations.size() / (this->concurrency() * 8))};
    m_taskArena.execute([this, grainSize] {
      tbb::parallel_for(tbb::blocked_range<std::size_t>(0, m_stations.size(), grainSize),
                        [this](tbb::blocked_range<std::size_t> const& range) {
                          for (auto i{range.begin()}; i != range.end(); ++i) {
                            m_evolveStation(i);
                          }
                        });
    });
    // The departed trains head for their next stations, taking their queue numbers in a
    // fixed order
    auto const now{this->time_step()};
    for (auto& departures : m_departures) {
      for (auto& [pStreet, pTrain] : departures) {
        pTrain->setQueueNumber(m_nQueueNumbers++);
        auto const stationIndex{m_stationIndex(pTrain->stationId())};
        m_nextEvents[stationIndex] = std::min(
            {m_nextEvents[stationIndex],
             pTrain->freeTime(),
             pTrain->departure() - m_stations[stationIndex]->managementTime() + 1});
        pTrain->setStreetId(pStreet->id());
        // Not through Street::addAgent, as any number of trains can travel a street
        pTrain->setStreetEntryTime(now);
        pStreet->movingAgents().push(std::move(pTrain));
      }
      departures.clear();
    }
    Dynamics<RoadNetwork>::m_evolve();
  }

  std::vector<Train const*> TrainDynamics::trains() const {
    std::vector<Train const*> trains;
    trains.reserve(m_nTrains);
    for (auto const* pStation : m_stations) {
      for (auto const& pTrain : pStation->trains()) {
        trains.push_back(pTrain.get());
      }
    }
    for (auto const& [streetId, pStreet] : m_graph->edges()) {
      for (auto const& pAgent : pStreet->movingAgents()) {
        trains.push_back(static_cast<Train const*>(pAgent.get()));
      }
    }
    for (auto const& pTrain : m_arrivedTrains) {
      trains.push_back(pTrain.get());
    }
    std::ranges::sort(trains, {}, &Train::id);
    return trains;
  }

  void TrainDynamics::saveResults(std::string_view const prefix) const {
    {
      auto stream{utility::openCSVFile(std::format("{}tr.txt", prefix), std::ios::trunc)};
      utility::CSVRowWriter writer{stream};
      writer.write_row("Train_id",
                       "Train_Priority",
                       "Duration",
                       "Train_avg_delay_a",
                       "Train_avg_delay_d",
                       "Train_congestion");
      for (auto const* pTrain : this->trains()) {
        writer.write_row(pTrain->name(),
                         static_cast<int>(pTrain->type()),
                         pTrain->duration(),
                         std::llround(pTrain->meanArrivalDelay()),
                         std::llround(pTrain->meanDepartureDelay()),
                         pTrain->congestion());
      }
    }
    auto stream{utility::openCSVFile(std::format("{}st.txt", prefix), std::ios::trunc)};
    utility::CSVRowWriter writer{stream};
    writer.write_row("Station_id", "Station_Congestion");
    for (auto const* pStation : m_stations) {
      writer.write_row(pStation->name(), pStation->congestion());
    }
  }
}  // namespace dsf::mobility
