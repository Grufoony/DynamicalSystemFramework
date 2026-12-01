// Scenarios on the Forlì network, shared by the timing (Bench_Dynamics) and memory
// (Bench_Memory) benchmarks
#pragma once

#include "dsf/mobility/FirstOrderDynamics.hpp"

#include <algorithm>
#include <filesystem>
#include <memory>
#include <unordered_map>
#include <vector>

#include <benchmark/benchmark.h>
#include <spdlog/spdlog.h>

inline const auto DATA_FOLDER =
    std::filesystem::path(__FILE__).parent_path().parent_path() / "test/data";

[[maybe_unused]] inline const bool SPDLOG_SILENCED = [] {
  spdlog::set_level(spdlog::level::off);
  return true;
}();

using dsf::mobility::AgentInsertionMethod;
using dsf::mobility::FirstOrderDynamics;
using dsf::mobility::RoadNetwork;

inline constexpr unsigned int SEED{42};
// Number of steps run before timing a loaded scenario, to reach a steady state
inline constexpr std::size_t WARMUP_STEPS{300};

inline RoadNetwork makeForliNetwork() {
  RoadNetwork network;
  network.importEdges((DATA_FOLDER / "forlì_edges.csv").string());
  network.importNodeProperties((DATA_FOLDER / "forlì_nodes.csv").string());
  return network;
}

inline std::unique_ptr<FirstOrderDynamics> makeForliDynamics() {
  auto pDynamics = std::make_unique<FirstOrderDynamics>(makeForliNetwork(), SEED);
  pDynamics->prepareNetwork();
  return pDynamics;
}

// Pick n street ids evenly spaced among the sorted ids, each with unit weight, so that
// the selection is deterministic regardless of the edges' container order
inline std::unordered_map<dsf::Id, double> evenlySpacedStreets(
    FirstOrderDynamics const& dynamics, std::size_t n, std::size_t offset = 0) {
  std::vector<dsf::Id> streetIds;
  streetIds.reserve(dynamics.graph().nEdges());
  for (auto const& [streetId, pStreet] : dynamics.graph().edges()) {
    streetIds.push_back(streetId);
  }
  std::sort(streetIds.begin(), streetIds.end());
  auto const step{std::max<std::size_t>(1, streetIds.size() / n)};
  std::unordered_map<dsf::Id, double> streets;
  for (std::size_t i = offset % step; i < streetIds.size() && streets.size() < n;
       i += step) {
    streets.emplace(streetIds[i], 1.);
  }
  return streets;
}

// Agents traveling between 5% of the streets (as origins) and 100 destinations
inline std::unique_ptr<FirstOrderDynamics> makeODDynamics() {
  auto pDynamics = makeForliDynamics();
  auto const nOrigins{pDynamics->graph().nEdges() / 20};
  pDynamics->setOrigins(evenlySpacedStreets(*pDynamics, nOrigins));
  pDynamics->setDestinations(evenlySpacedStreets(*pDynamics, 100, 1));
  return pDynamics;
}

// A dynamics whose agents are topped up at every step, like TrafficSimulator does, so
// that the load stays constant.
struct Scenario {
  std::unique_ptr<FirstOrderDynamics> pDynamics;
  std::size_t nAgents;
  AgentInsertionMethod insertionMethod;

  void step(dsf::mobility::StepDataRequest const& request = {}) {
    auto const nCurrentAgents{pDynamics->nAgents()};
    if (nCurrentAgents < nAgents) {
      pDynamics->addAgents(nAgents - nCurrentAgents, insertionMethod);
    }
    auto result = pDynamics->evolve(request);
    benchmark::DoNotOptimize(result);
  }
};

inline Scenario makeODScenario(std::size_t nAgents) {
  return Scenario{makeODDynamics(), nAgents, AgentInsertionMethod::RANDOM_ODS};
}

// Random agents (no destination), traveling for ~5 km on average
inline Scenario makeRandomScenario(std::size_t nAgents) {
  auto pDynamics = makeForliDynamics();
  pDynamics->setMeanTravelDistance(5000.);
  return Scenario{std::move(pDynamics), nAgents, AgentInsertionMethod::RANDOM};
}
