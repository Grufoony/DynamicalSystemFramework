#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "dsf/mobility/RoadNetwork.hpp"
#include "dsf/mobility/Station.hpp"
#include "dsf/mobility/Train.hpp"
#include "dsf/mobility/TrainDynamics.hpp"

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

using namespace dsf;
using namespace dsf::mobility;

static const auto DATA_FOLDER =
    std::filesystem::path(__FILE__).parent_path().parent_path() / "data";

namespace {
  // Stations 0 - 1 - ... - (n - 1), named S0, S1, ..., joined by streets in both
  // directions: street 2i goes from station i to station i + 1, street 2i + 1 comes back
  RoadNetwork makeLine(std::size_t const nStations,
                       Delay const managementTime,
                       std::size_t const nTracks = 1) {
    RoadNetwork network;
    for (Id i{0}; i + 1 < nStations; ++i) {
      network.addStreet(2 * i, std::make_pair(i, i + 1), 1000.);
      network.addStreet(2 * i + 1, std::make_pair(i + 1, i), 1000.);
    }
    for (Id i{0}; i < nStations; ++i) {
      auto& station{network.makeStation(i, managementTime)};
      station.setCapacity(nTracks);
      station.setName(std::format("S{}", i));
    }
    return network;
  }
  // Make the trains take exactly their scheduled travel times
  void removeNoise(TrainDynamics& dynamics) {
    dynamics.setTravelTimeNoise(0., std::numeric_limits<double>::infinity(), 1.);
  }
  // Evolve the dynamics up to a time step, returning the departure times of each train
  std::vector<std::vector<std::time_t>> departureTimes(TrainDynamics& dynamics,
                                                       std::time_t const endTime) {
    auto const trains{dynamics.trains()};
    std::vector<std::size_t> stopIndices;
    for (auto const* pTrain : trains) {
      stopIndices.push_back(pTrain->stopIndex());
    }
    std::vector<std::vector<std::time_t>> departures(trains.size());
    while (dynamics.time_step() < endTime) {
      auto const now{dynamics.time_step()};
      dynamics.evolve();
      for (std::size_t i{0}; i < trains.size(); ++i) {
        if (trains[i]->stopIndex() > stopIndices[i]) {
          stopIndices[i] = trains[i]->stopIndex();
          departures[i].push_back(now);
        }
      }
    }
    return departures;
  }
  std::filesystem::path makeTemporaryPath(std::string const& name) {
    auto const stamp{std::chrono::steady_clock::now().time_since_epoch().count()};
    return std::filesystem::temp_directory_path() / std::format("dsf_{}_{}", stamp, name);
  }
}  // namespace

TEST_CASE("TrainDynamics") {
  SUBCASE("addTrain") {
    GIVEN("A line of three stations and a node which is not a station") {
      auto network{makeLine(3, 5)};
      network.addStreet(10, std::make_pair(2, 3), 1000.);
      TrainDynamics dynamics{std::move(network), 69};
      removeNoise(dynamics);
      THEN("Only the stations are kept, sorted by id") {
        auto const stations{dynamics.stations()};
        REQUIRE_EQ(stations.size(), 3);
        CHECK_EQ(stations[0]->id(), 0);
        CHECK_EQ(stations[2]->id(), 2);
      }
      WHEN("A train is added") {
        dynamics.addTrain("R1", train_t::R, {{0, 0, 10}, {1, 30, 32}, {2, 50, 0}});
        THEN("It waits at its first station") {
          CHECK_EQ(dynamics.nTrains(), 1);
          CHECK_EQ(dynamics.nArrivedTrains(), 0);
          auto const& trains{dynamics.stations()[0]->trains()};
          REQUIRE_EQ(trains.size(), 1);
          CHECK_EQ(trains.front()->name(), "R1");
          CHECK_EQ(dynamics.trains().front(), trains.front().get());
        }
      }
      THEN("A train needs a valid timetable") {
        // A single stop
        CHECK_THROWS_AS(dynamics.addTrain("R1", train_t::R, {{0, 0, 10}}),
                        std::invalid_argument);
        // Node 3 is not a station, node 7 does not exist
        CHECK_THROWS_AS(dynamics.addTrain("R1", train_t::R, {{2, 0, 10}, {3, 30, 0}}),
                        std::invalid_argument);
        CHECK_THROWS_AS(dynamics.addTrain("R1", train_t::R, {{2, 0, 10}, {7, 30, 0}}),
                        std::invalid_argument);
        // No street from station 0 to station 2
        CHECK_THROWS_AS(dynamics.addTrain("R1", train_t::R, {{0, 0, 10}, {2, 30, 0}}),
                        std::invalid_argument);
        CHECK_EQ(dynamics.nTrains(), 0);
      }
      THEN("A train cannot depart in the past") {
        dynamics.evolve();
        CHECK_THROWS_AS(dynamics.addTrain("R1", train_t::R, {{0, 0, 0}, {1, 30, 0}}),
                        std::invalid_argument);
      }
    }
  }
  SUBCASE("A train follows its timetable") {
    GIVEN("A train stopping at three stations") {
      TrainDynamics dynamics{makeLine(3, 5), 69};
      removeNoise(dynamics);
      dynamics.addTrain("R1", train_t::R, {{0, 0, 10}, {1, 30, 35}, {2, 55, 0}});
      auto const* pTrain{dynamics.trains().front()};
      WHEN("It is on time") {
        auto const departures{departureTimes(dynamics, 20)};
        THEN("It travels the street to its next station") {
          CHECK_EQ(departures.front(), std::vector<std::time_t>{10});
          CHECK(dynamics.stations()[0]->trains().empty());
          CHECK_EQ(dynamics.graph().edge(0).nAgents(), 1);
          CHECK_EQ(pTrain->streetId(), 0);
          CHECK_EQ(pTrain->freeTime(), 30);
        }
        AND_WHEN("It reaches the station") {
          departureTimes(dynamics, 31);
          THEN("It waits there for its departure") {
            CHECK_EQ(dynamics.graph().edge(0).nAgents(), 0);
            CHECK_EQ(dynamics.stations()[1]->trains().size(), 1);
            CHECK_EQ(pTrain->departure(), 35);
          }
        }
        AND_WHEN("It reaches its last station") {
          auto const lastDepartures{departureTimes(dynamics, 56)};
          THEN("It arrives without delays") {
            CHECK_EQ(lastDepartures.front(), std::vector<std::time_t>{35});
            CHECK_EQ(dynamics.nTrains(), 0);
            CHECK_EQ(dynamics.nArrivedTrains(), 1);
            CHECK_EQ(dynamics.trains().front(), pTrain);
            CHECK_EQ(pTrain->meanArrivalDelay(), 0.);
            CHECK_EQ(pTrain->meanDepartureDelay(), 0.);
            CHECK_EQ(pTrain->congestion(), 0);
          }
        }
      }
      WHEN("Its travel times are 50% longer than scheduled") {
        dynamics.setTravelTimeNoise(0.5, std::numeric_limits<double>::infinity(), 1.);
        auto const departures{departureTimes(dynamics, 72)};
        THEN("It leaves the second station one time step after reaching it") {
          // Arrivals at 40 instead of 30, and at 71 instead of 55
          CHECK_EQ(departures.front(), std::vector<std::time_t>{10, 41});
          CHECK_EQ(dynamics.nArrivedTrains(), 1);
          CHECK_EQ(pTrain->meanArrivalDelay(), doctest::Approx(13.));
          CHECK_EQ(pTrain->meanDepartureDelay(), doctest::Approx(3.));
        }
        THEN("The results are saved") {
          auto const prefix{makeTemporaryPath("results_").string()};
          dynamics.saveResults(prefix);
          std::string line;
          {
            std::ifstream file{prefix + "tr.txt"};
            REQUIRE(file.is_open());
            std::getline(file, line);
            CHECK_EQ(line,
                     "Train_id;Train_Priority;Duration;Train_avg_delay_a;"
                     "Train_avg_delay_d;Train_congestion");
            std::getline(file, line);
            CHECK_EQ(line, "R1;2;45;13;3;0");
          }
          {
            std::ifstream file{prefix + "st.txt"};
            REQUIRE(file.is_open());
            std::getline(file, line);
            CHECK_EQ(line, "Station_id;Station_Congestion");
            std::getline(file, line);
            CHECK_EQ(line, "S0;0");
          }
          std::filesystem::remove(prefix + "tr.txt");
          std::filesystem::remove(prefix + "st.txt");
          CHECK_THROWS_AS(dynamics.saveResults("/nonexistent_folder/results_"),
                          std::runtime_error);
        }
      }
      WHEN("Its travel time is shorter than a time step") {
        dynamics.setTravelTimeNoise(-0.99, std::numeric_limits<double>::infinity(), 1.);
        departureTimes(dynamics, 11);
        THEN("It still takes one time step") { CHECK_EQ(pTrain->freeTime(), 11); }
      }
    }
  }
  SUBCASE("Management time") {
    // Trains of the same type from station 0 to station 1, due at the given time steps
    auto const departures = [](std::size_t const nTracks,
                               std::vector<std::time_t> const& dueTimes) {
      TrainDynamics dynamics{makeLine(2, 5, nTracks), 69};
      removeNoise(dynamics);
      for (auto const dueTime : dueTimes) {
        dynamics.addTrain("R", train_t::R, {{0, 0, dueTime}, {1, dueTime + 30, 0}});
      }
      std::vector<std::time_t> result;
      for (auto const& trainDepartures : departureTimes(dynamics, 40)) {
        result.push_back(trainDepartures.front());
      }
      std::vector<std::size_t> congestions;
      for (auto const* pTrain : dynamics.trains()) {
        congestions.push_back(pTrain->congestion());
      }
      return std::make_tuple(result, congestions, dynamics.stations()[0]->congestion());
    };
    THEN("A track is busy for a management time after a departure") {
      auto const [times, congestions, stationCongestion] = departures(1, {10, 11});
      CHECK_EQ(times, std::vector<std::time_t>{10, 15});
      CHECK_EQ(congestions, std::vector<std::size_t>{0, 1});
      CHECK_EQ(stationCongestion, 1);
    }
    THEN("A station lets a train depart from each of its tracks") {
      auto const [times, congestions, stationCongestion] =
          departures(2, {10, 11, 12, 13});
      CHECK_EQ(times, std::vector<std::time_t>{10, 11, 15, 16});
      CHECK_EQ(congestions, std::vector<std::size_t>{0, 0, 1, 1});
      CHECK_EQ(stationCongestion, 2);
    }
    THEN("Trains far apart do not hinder each other") {
      auto const [times, congestions, stationCongestion] = departures(1, {10, 15, 20});
      CHECK_EQ(times, std::vector<std::time_t>{10, 15, 20});
      CHECK_EQ(stationCongestion, 0);
    }
  }
  SUBCASE("Priority") {
    GIVEN("A station with one track and a management time of 5") {
      TrainDynamics dynamics{makeLine(3, 5), 69};
      removeNoise(dynamics);
      WHEN("A regional train is due 3 time steps before a Frecciarossa") {
        dynamics.addTrain("R", train_t::R, {{1, 0, 20}, {2, 50, 0}});
        dynamics.addTrain("FR", train_t::FRECCIAROSSA, {{1, 0, 23}, {2, 50, 0}});
        auto const departures{departureTimes(dynamics, 40)};
        THEN("It waits for the Frecciarossa, then for the track") {
          CHECK_EQ(departures[0], std::vector<std::time_t>{28});
          CHECK_EQ(departures[1], std::vector<std::time_t>{23});
          CHECK_EQ(dynamics.trains()[0]->congestion(), 2);
          CHECK_EQ(dynamics.trains()[1]->congestion(), 0);
          CHECK_EQ(dynamics.stations()[1]->congestion(), 2);
        }
      }
      WHEN("The Frecciarossa is still travelling to the station") {
        dynamics.addTrain("R", train_t::R, {{1, 0, 20}, {2, 50, 0}});
        // It reaches station 1 at 22
        dynamics.addTrain(
            "FR", train_t::FRECCIAROSSA, {{0, 0, 2}, {1, 22, 23}, {2, 50, 0}});
        auto const departures{departureTimes(dynamics, 40)};
        THEN("The regional train waits for it as well") {
          CHECK_EQ(departures[0], std::vector<std::time_t>{28});
          CHECK_EQ(departures[1], std::vector<std::time_t>{2, 23});
        }
      }
      WHEN("Two trains of the same type are due 3 time steps apart") {
        dynamics.addTrain("R1", train_t::R, {{1, 0, 23}, {2, 50, 0}});
        dynamics.addTrain("R2", train_t::R, {{1, 0, 20}, {2, 50, 0}});
        auto const departures{departureTimes(dynamics, 40)};
        THEN("The first one in the queue goes first") {
          CHECK_EQ(departures[0], std::vector<std::time_t>{23});
          CHECK_EQ(departures[1], std::vector<std::time_t>{28});
        }
      }
      WHEN("A train is due between two trains before it in the queue") {
        dynamics.addTrain("R1", train_t::R, {{1, 0, 22}, {2, 50, 0}});
        dynamics.addTrain("R2", train_t::R, {{1, 0, 24}, {2, 50, 0}});
        dynamics.addTrain("R3", train_t::R, {{1, 0, 21}, {2, 50, 0}});
        dynamics.addTrain("R4", train_t::R, {{1, 0, 22}, {2, 50, 0}});
        auto const departures{departureTimes(dynamics, 50)};
        THEN("The trains after it are postponed with it") {
          // At 21, R3 and R4 are postponed to 23, after R1. At 23, R3 is postponed to 25,
          // after R2, and R4 with it. R1 leaves at 22, so R2 has to wait until 27
          CHECK_EQ(departures[0], std::vector<std::time_t>{22});
          CHECK_EQ(departures[1], std::vector<std::time_t>{27});
          CHECK_EQ(departures[2], std::vector<std::time_t>{32});
          CHECK_EQ(departures[3], std::vector<std::time_t>{37});
        }
      }
    }
  }
  SUBCASE("Priority loss") {
    // A train reaching its second station 40 time steps late
    auto const typeAfterDelay = [](train_t const type,
                                   std::time_t const priorityLossDelay) {
      TrainDynamics dynamics{makeLine(3, 5), 69};
      dynamics.setTravelTimeNoise(2., std::numeric_limits<double>::infinity(), 1.);
      if (priorityLossDelay > 0) {
        dynamics.setPriorityLossDelay(priorityLossDelay);
      }
      dynamics.addTrain("T", type, {{0, 0, 10}, {1, 30, 35}, {2, 55, 0}});
      departureTimes(dynamics, 11);
      return dynamics.trains().front()->type();
    };
    THEN("By default a late train keeps its type") {
      CHECK_EQ(typeAfterDelay(train_t::FRECCIAROSSA, 0), train_t::FRECCIAROSSA);
    }
    THEN("A train above IC becomes an IC when its delay exceeds the limit") {
      CHECK_EQ(typeAfterDelay(train_t::FRECCIAROSSA, 30), train_t::IC);
      CHECK_EQ(typeAfterDelay(train_t::FRECCIA, 39), train_t::IC);
      CHECK_EQ(typeAfterDelay(train_t::FRECCIA, 40), train_t::FRECCIA);
    }
    THEN("The other trains keep their type") {
      CHECK_EQ(typeAfterDelay(train_t::R, 30), train_t::R);
    }
  }
  SUBCASE("Travel time noise") {
    // The arrival delays of 1000 trains leaving together for a 1000 time steps travel
    auto const arrivalDelays = [](unsigned int const seed) {
      TrainDynamics dynamics{makeLine(2, 1, 1000), seed};
      for (auto i{0}; i < 1000; ++i) {
        dynamics.addTrain("R", train_t::R, {{0, 0, 0}, {1, 1000, 0}});
      }
      dynamics.evolve();
      std::vector<double> delays;
      for (auto const* pTrain : dynamics.trains()) {
        REQUIRE_EQ(pTrain->stopIndex(), 1);
        delays.push_back(pTrain->meanArrivalDelay());
      }
      return delays;
    };
    auto const delays{arrivalDelays(69)};
    THEN("The noise follows the default asymmetric Laplace distribution") {
      // Location 0.0291, rate 8.14, asymmetry 0.869: mean 0.0291 + (1 / 0.869 - 0.869) /
      // 8.14, and a fraction 0.869^2 / (1 + 0.869^2) of the draws is below the location
      double mean{0.};
      std::size_t nBelowLocation{0};
      for (auto const delay : delays) {
        mean += delay / 1000. / delays.size();
        nBelowLocation += (delay < 29.1);
      }
      CHECK_EQ(mean, doctest::Approx(0.0637).epsilon(0.2));
      CHECK_EQ(static_cast<double>(nBelowLocation) / delays.size(),
               doctest::Approx(0.430).epsilon(0.1));
    }
    THEN("It depends on the seed only") {
      CHECK_EQ(arrivalDelays(69), delays);
      CHECK_NE(arrivalDelays(70), delays);
    }
    THEN("Its rate and its asymmetry must be positive") {
      TrainDynamics dynamics{makeLine(2, 1), 69};
      CHECK_THROWS_AS(dynamics.setTravelTimeNoise(0., 0., 1.), std::invalid_argument);
      CHECK_THROWS_AS(dynamics.setTravelTimeNoise(0., 1., -1.), std::invalid_argument);
    }
  }
  SUBCASE("The results do not depend on the number of threads") {
    auto const run = [](std::size_t const concurrency) {
      TrainDynamics dynamics{makeLine(8, 5, 2), 69};
      dynamics.setConcurrency(concurrency);
      // 300 trains with 4 stops each, going up or down the line
      for (std::time_t i{0}; i < 300; ++i) {
        auto const type{i % 3 == 0 ? train_t::FRECCIAROSSA : train_t::R};
        Id const firstStation{static_cast<Id>(i % 5)};
        auto time{(i * 7) % 600};
        std::vector<TrainStop> stops;
        for (Id j{0}; j < 4; ++j) {
          auto const stationId{i % 2 == 0 ? firstStation + j : firstStation + 3 - j};
          stops.push_back({stationId, time, time + 2});
          time += 12 + (i + j) % 9;
        }
        dynamics.addTrain(std::format("T{}", i), type, std::move(stops));
      }
      for (auto i{0}; i < 3000 && dynamics.nTrains() > 0; ++i) {
        dynamics.evolve();
      }
      std::vector<std::array<double, 3>> results;
      for (auto const* pTrain : dynamics.trains()) {
        results.push_back({pTrain->meanArrivalDelay(),
                           pTrain->meanDepartureDelay(),
                           static_cast<double>(pTrain->congestion())});
      }
      std::size_t stationCongestion{0};
      for (auto const* pStation : dynamics.stations()) {
        stationCongestion += pStation->congestion();
      }
      return std::make_tuple(results, stationCongestion, dynamics.nArrivedTrains());
    };
    auto const [results, stationCongestion, nArrivedTrains] = run(1);
    // Make sure the trains hindered each other
    CHECK_GT(stationCongestion, 0);
    CHECK_EQ(nArrivedTrains, 300);
    auto const [parallelResults, parallelStationCongestion, nParallelArrivedTrains] =
        run(4);
    CHECK_EQ(parallelResults, results);
    CHECK_EQ(parallelStationCongestion, stationCongestion);
    CHECK_EQ(nParallelArrivedTrains, nArrivedTrains);
  }
  SUBCASE("importTrains") {
    auto const stationsPath{makeTemporaryPath("stations.txt")};
    auto const trainsPath{makeTemporaryPath("trains.csv")};
    {
      std::ofstream file{stationsPath};
      file << "A\t5\t2\nB\t5\t3\nC\t5\t1\n";
    }
    auto const writeTrains = [&trainsPath](std::string const& rows) {
      std::ofstream file{trainsPath};
      file << rows;
    };
    RoadNetwork network;
    network.importStations(stationsPath.string());
    TrainDynamics dynamics{std::move(network), 69};
    WHEN("Trains are imported") {
      writeTrains(
          "T1,Regionale,\"['A', 'B', 'C']\",\"[10, 30, 99]\",\"[0, 25, 50]\"\n"
          "T2,Frecciarossa,\"['C', 'B']\",\"[5, 99]\",\"[0, 20]\"\n");
      dynamics.importTrains(trainsPath.string());
      THEN("They follow the timetables of the file") {
        auto const trains{dynamics.trains()};
        REQUIRE_EQ(trains.size(), 2);
        CHECK_EQ(trains[0]->name(), "T1");
        CHECK_EQ(trains[0]->type(), train_t::R);
        REQUIRE_EQ(trains[0]->stops().size(), 3);
        CHECK_EQ(trains[0]->stops()[1].stationId, 1);
        CHECK_EQ(trains[0]->stops()[1].arrival, 25);
        CHECK_EQ(trains[0]->stops()[1].departure, 30);
        CHECK_EQ(trains[0]->departure(), 10);
        CHECK_EQ(trains[1]->name(), "T2");
        CHECK_EQ(trains[1]->type(), train_t::FRECCIAROSSA);
        CHECK_EQ(trains[1]->stationId(), 2);
        CHECK_EQ(trains[1]->duration(), 15);
      }
      THEN("The missing streets are added") {
        CHECK_EQ(dynamics.graph().nEdges(), 3);
        CHECK_NE(dynamics.graph().street(0, 1), nullptr);
        CHECK_NE(dynamics.graph().street(1, 2), nullptr);
        CHECK_NE(dynamics.graph().street(2, 1), nullptr);
      }
      AND_WHEN("They are imported again with other types") {
        dynamics.importTrains(
            trainsPath.string(),
            {{"Regionale", train_t::RV}, {"Frecciarossa", train_t::ES}});
        THEN("The given types are used, and no street is added") {
          auto const trains{dynamics.trains()};
          REQUIRE_EQ(trains.size(), 4);
          CHECK_EQ(trains[2]->type(), train_t::RV);
          CHECK_EQ(trains[3]->type(), train_t::ES);
          CHECK_EQ(dynamics.graph().nEdges(), 3);
        }
      }
    }
    THEN("A missing file, an unknown class or station, or uneven lists are refused") {
      CHECK_THROWS_AS(dynamics.importTrains("nonexistent_trains.csv"),
                      std::invalid_argument);
      writeTrains("T1,Shinkansen,\"['A', 'B']\",\"[10, 99]\",\"[0, 25]\"\n");
      CHECK_THROWS_AS(dynamics.importTrains(trainsPath.string()), std::invalid_argument);
      CHECK_THROWS_AS(
          dynamics.importTrains(trainsPath.string(), {{"Regionale", train_t::R}}),
          std::invalid_argument);
      writeTrains("T1,Regionale,\"['A', 'B']\",\"[10, 99]\",\"[0, 25, 30]\"\n");
      CHECK_THROWS_AS(dynamics.importTrains(trainsPath.string()), std::invalid_argument);
      // The rows before the wrong one are not imported either
      writeTrains(
          "T1,Regionale,\"['A', 'B']\",\"[10, 99]\",\"[0, 25]\"\n"
          "T2,Regionale,\"['A', 'D']\",\"[10, 99]\",\"[0, 25]\"\n");
      CHECK_THROWS_AS(dynamics.importTrains(trainsPath.string()), std::invalid_argument);
      CHECK_EQ(dynamics.nTrains(), 0);
      CHECK_EQ(dynamics.graph().nEdges(), 0);
    }
    std::filesystem::remove(stationsPath);
    std::filesystem::remove(trainsPath);
  }
}

// The simulations of https://github.com/AlphaKelpie/dynamictrains on a 12x12 grid: 1541
// stations with at most 4 tracks and a management time of 5, 9000 Frecciarossa (the trains
// named 1 to 9000) and 18000 regional trains, for 2880 time steps. The reference values
// are the averages over the 500 runs of that code, with and without priority to the
// Frecciarossa; a run stays within a few percent of them.
TEST_CASE("TrainDynamics on the grid of dynamictrains") {
  struct ClassStats {
    double arrivalDelay{0.};
    double departureDelay{0.};
    double congestion{0.};
  };
  // The statistics of the Frecciarossa and of the regional trains
  auto const run = [](bool const bPriority) {
    RoadNetwork network;
    network.importStations((DATA_FOLDER / "grid_stations.txt").string());
    for (auto const& [nodeId, pNode] : network.nodes()) {
      pNode->setCapacity(std::min<std::size_t>(pNode->capacity(), 4));
    }
    TrainDynamics dynamics{std::move(network), 69};
    // The results do not depend on the threads, which give no speed-up in a Debug build
    dynamics.setConcurrency(1);
    auto const trainsFile{(DATA_FOLDER / "grid_trains.csv").string()};
    if (bPriority) {
      dynamics.importTrains(trainsFile);
    } else {
      dynamics.importTrains(trainsFile,
                            {{"Frecciarossa", train_t::R}, {"Regionale", train_t::R}});
    }
    REQUIRE_EQ(dynamics.nTrains(), 27000);
    for (auto i{0}; i < 2880 && dynamics.nTrains() > 0; ++i) {
      dynamics.evolve();
    }
    REQUIRE_EQ(dynamics.nArrivedTrains(), 27000);
    std::array<ClassStats, 2> stats;
    for (auto const* pTrain : dynamics.trains()) {
      bool const bFrecciarossa{std::stoi(pTrain->name()) <= 9000};
      auto& classStats{stats[bFrecciarossa ? 0 : 1]};
      auto const nTrains{bFrecciarossa ? 9000. : 18000.};
      // Each train's delays are rounded, as in the reference results
      classStats.arrivalDelay += std::round(pTrain->meanArrivalDelay()) / nTrains;
      classStats.departureDelay += std::round(pTrain->meanDepartureDelay()) / nTrains;
      classStats.congestion += pTrain->congestion() / nTrains;
    }
    return stats;
  };
  auto const [frecciarossa, regional] = run(true);
  auto const [flatFrecciarossa, flatRegional] = run(false);
  // Frecciarossa before regional trains
  CHECK_EQ(frecciarossa.arrivalDelay, doctest::Approx(22.097).epsilon(0.05));
  CHECK_EQ(frecciarossa.departureDelay, doctest::Approx(17.537).epsilon(0.05));
  CHECK_EQ(frecciarossa.congestion, doctest::Approx(1.932).epsilon(0.1));
  CHECK_EQ(regional.arrivalDelay, doctest::Approx(11.838).epsilon(0.05));
  CHECK_EQ(regional.departureDelay, doctest::Approx(11.071).epsilon(0.05));
  CHECK_EQ(regional.congestion, doctest::Approx(8.002).epsilon(0.1));
  // All the trains with the same priority
  CHECK_EQ(flatFrecciarossa.arrivalDelay, doctest::Approx(22.933).epsilon(0.05));
  CHECK_EQ(flatFrecciarossa.departureDelay, doctest::Approx(18.375).epsilon(0.05));
  CHECK_EQ(flatFrecciarossa.congestion, doctest::Approx(3.030).epsilon(0.1));
  CHECK_EQ(flatRegional.arrivalDelay, doctest::Approx(10.117).epsilon(0.05));
  CHECK_EQ(flatRegional.departureDelay, doctest::Approx(9.349).epsilon(0.05));
  CHECK_EQ(flatRegional.congestion, doctest::Approx(6.684).epsilon(0.1));
  // The priority is paid by the regional trains
  CHECK_LT(frecciarossa.congestion, flatFrecciarossa.congestion);
  CHECK_GT(regional.congestion, flatRegional.congestion);
}
