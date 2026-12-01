#include "ForliScenarios.hpp"

#include <map>
#include <unordered_map>

#include <benchmark/benchmark.h>

// Scenarios are expensive to build, while Google Benchmark calls each benchmark
// function several times (repetitions, iteration estimation). Build each scenario once,
// warm it up and keep evolving it: its load is stationary.
using ScenarioCache = std::map<std::int64_t, Scenario>;

template <typename TFactory>
static Scenario& cachedScenario(ScenarioCache& cache,
                                std::int64_t key,
                                TFactory&& factory) {
  auto it = cache.find(key);
  if (it == cache.end()) {
    it = cache.emplace(key, factory()).first;
    for (std::size_t i = 0; i < WARMUP_STEPS; ++i) {
      it->second.step();
    }
  }
  return it->second;
}

static void setAgentCounters(benchmark::State& state, Scenario const& scenario) {
  state.counters["agents"] = static_cast<double>(scenario.pDynamics->nAgents());
}

static void BM_FirstOrderDynamics_Empty_Evolve(benchmark::State& state) {
  dsf::mobility::RoadNetwork network;
  network.importEdges((DATA_FOLDER / "forlì_edges.csv").string());
  network.importNodeProperties((DATA_FOLDER / "forlì_nodes.csv").string());
  dsf::mobility::FirstOrderDynamics dynamics(std::move(network));
  for (auto _ : state) {
    dynamics.evolve();
  }
}

static void BM_FirstOrderDynamics_AddAgents_RandomODs(benchmark::State& state) {
  static auto pDynamics = [] {
    auto pDynamics = makeODDynamics();
    // Agents that are not inserted into the network are dropped at the next call, so
    // that agents do not pile up across iterations
    pDynamics->killStagnantAgents();
    return pDynamics;
  }();
  auto const nAgents{static_cast<std::size_t>(state.range(0))};
  for (auto _ : state) {
    pDynamics->addAgents(nAgents, AgentInsertionMethod::RANDOM_ODS);
  }
  state.SetItemsProcessed(state.iterations() * state.range(0));
}

static void BM_FirstOrderDynamics_Evolve_ODs(benchmark::State& state) {
  static ScenarioCache cache;
  auto& scenario = cachedScenario(cache, state.range(0), [&state] {
    return makeODScenario(static_cast<std::size_t>(state.range(0)));
  });
  for (auto _ : state) {
    scenario.step();
  }
  setAgentCounters(state, scenario);
}

// Same as Evolve_ODs, with the routes planned by Dijkstra's algorithm instead of A*
static void BM_FirstOrderDynamics_Evolve_ODs_Dijkstra(benchmark::State& state) {
  static ScenarioCache cache;
  auto& scenario = cachedScenario(cache, state.range(0), [&state] {
    auto scenario{makeODScenario(static_cast<std::size_t>(state.range(0)))};
    scenario.pDynamics->setRouteAlgorithm(dsf::mobility::RouteAlgorithm::DIJKSTRA);
    return scenario;
  });
  for (auto _ : state) {
    scenario.step();
  }
  setAgentCounters(state, scenario);
}

static void BM_FirstOrderDynamics_Evolve_Random(benchmark::State& state) {
  static ScenarioCache cache;
  auto& scenario = cachedScenario(cache, state.range(0), [&state] {
    return makeRandomScenario(static_cast<std::size_t>(state.range(0)));
  });
  for (auto _ : state) {
    scenario.step();
  }
  setAgentCounters(state, scenario);
}

static void BM_FirstOrderDynamics_Evolve_TransitionMatrix(benchmark::State& state) {
  static ScenarioCache cache;
  auto& scenario = cachedScenario(cache, state.range(0), [&state] {
    auto scenario = makeRandomScenario(static_cast<std::size_t>(state.range(0)));
    // Uniform transition matrix over each street's possible next streets, with a 10%
    // probability of ending the trip
    auto const& graph = scenario.pDynamics->graph();
    std::unordered_map<dsf::Id, std::unordered_map<dsf::Id, double>> transitionMatrix;
    for (auto const& [streetId, pStreet] : graph.edges()) {
      auto const nextStreets = pStreet->target()->outgoingEdges();
      if (nextStreets.empty()) {
        continue;
      }
      auto& row = transitionMatrix[streetId];
      for (auto const* pNextStreet : nextStreets) {
        row[pNextStreet->id()] = 0.9 / static_cast<double>(nextStreets.size());
      }
    }
    scenario.pDynamics->setTransitionMatrix(transitionMatrix);
    return scenario;
  });
  for (auto _ : state) {
    scenario.step();
  }
  setAgentCounters(state, scenario);
}

// Same as Evolve_ODs/5000, which uses the default LINEAR speed function
static void BM_FirstOrderDynamics_Evolve_ConstantSpeed(benchmark::State& state) {
  static ScenarioCache cache;
  auto& scenario = cachedScenario(cache, state.range(0), [&state] {
    auto scenario = makeODScenario(static_cast<std::size_t>(state.range(0)));
    scenario.pDynamics->setSpeedFunction(dsf::SpeedFunction::CONSTANT);
    return scenario;
  });
  for (auto _ : state) {
    scenario.step();
  }
  setAgentCounters(state, scenario);
}

// Same as Evolve_ODs/5000, collecting the step data. Agent data is left out, since
// Street::acquireAgentData() enables it globally, which would affect the other
// benchmarks of this executable.
static void BM_FirstOrderDynamics_Evolve_DataCollection(benchmark::State& state) {
  static ScenarioCache cache;
  auto& scenario = cachedScenario(cache, state.range(0), [&state] {
    return makeODScenario(static_cast<std::size_t>(state.range(0)));
  });
  dsf::mobility::StepDataRequest const request{
      .saveAverageStats = true, .saveStreetData = true, .saveTravelData = true};
  for (auto _ : state) {
    scenario.step(request);
  }
  setAgentCounters(state, scenario);
}

BENCHMARK(BM_FirstOrderDynamics_Empty_Evolve);
BENCHMARK(BM_FirstOrderDynamics_AddAgents_RandomODs)
    ->ArgName("agents")
    ->Arg(1000)
    ->Arg(10000)
    ->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_FirstOrderDynamics_Evolve_ODs)
    ->ArgName("agents")
    ->Arg(1000)
    ->Arg(5000)
    ->Arg(10000)
    ->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_FirstOrderDynamics_Evolve_ODs_Dijkstra)
    ->ArgName("agents")
    ->Arg(1000)
    ->Arg(5000)
    ->Arg(10000)
    ->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_FirstOrderDynamics_Evolve_Random)
    ->ArgName("agents")
    ->Arg(5000)
    ->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_FirstOrderDynamics_Evolve_TransitionMatrix)
    ->ArgName("agents")
    ->Arg(5000)
    ->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_FirstOrderDynamics_Evolve_ConstantSpeed)
    ->ArgName("agents")
    ->Arg(5000)
    ->Unit(benchmark::kMicrosecond);
BENCHMARK(BM_FirstOrderDynamics_Evolve_DataCollection)
    ->ArgName("agents")
    ->Arg(5000)
    ->Unit(benchmark::kMicrosecond);

BENCHMARK_MAIN();
