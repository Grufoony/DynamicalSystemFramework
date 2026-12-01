// Heap usage of the main objects, counted exactly by replacing the global operator new and
// operator delete. Everything runs on one thread, so the counts barely change from run to
// run (by under 0.01%) and each benchmark runs once. Memory allocated by TBB's own allocators (e.g.
// tbb::concurrent_vector) does not go through operator new, so it is not counted.
#include "ForliScenarios.hpp"

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <numeric>
#include <vector>

#if defined(__APPLE__)
#include <malloc/malloc.h>
#else
#include <malloc.h>
#endif

#include <benchmark/benchmark.h>
#include <tbb/global_control.h>

namespace {
  // Bytes currently allocated through operator new, and their maximum since the last reset
  std::atomic<std::int64_t> g_liveBytes{0};
  std::atomic<std::int64_t> g_peakBytes{0};

  // The size of the block actually reserved by malloc, which is what the process uses
  std::int64_t usableSize(void* ptr) noexcept {
#if defined(__APPLE__)
    return static_cast<std::int64_t>(malloc_size(ptr));
#else
    return static_cast<std::int64_t>(malloc_usable_size(ptr));
#endif
  }

  void* countedAlloc(std::size_t size, std::size_t alignment) {
    size = std::max<std::size_t>(size, 1);
    void* ptr{nullptr};
    if (alignment <= __STDCPP_DEFAULT_NEW_ALIGNMENT__) {
      ptr = std::malloc(size);
    } else {
      // aligned_alloc requires the size to be a multiple of the alignment
      ptr = std::aligned_alloc(alignment, (size + alignment - 1) / alignment * alignment);
    }
    if (ptr == nullptr) {
      throw std::bad_alloc();
    }
    auto const live{g_liveBytes.fetch_add(usableSize(ptr)) + usableSize(ptr)};
    auto peak{g_peakBytes.load()};
    while (live > peak && !g_peakBytes.compare_exchange_weak(peak, live)) {
    }
    return ptr;
  }

  void countedFree(void* ptr) noexcept {
    if (ptr != nullptr) {
      g_liveBytes.fetch_sub(usableSize(ptr));
      std::free(ptr);
    }
  }

  // Heap bytes allocated since construction, now and at their peak
  class HeapScope {
    std::int64_t m_start;

  public:
    HeapScope() : m_start{g_liveBytes.load()} { g_peakBytes.store(m_start); }
    double bytes() const { return static_cast<double>(g_liveBytes.load() - m_start); }
    double peakBytes() const { return static_cast<double>(g_peakBytes.load() - m_start); }
  };

  // One thread for the whole process: per-thread buffers (e.g. the router's) are then
  // allocated once, and the counts do not depend on the machine
  tbb::global_control const SINGLE_THREAD{tbb::global_control::max_allowed_parallelism,
                                          1};

  constexpr std::size_t N_AGENTS{10000};
}  // namespace

// The array and nothrow forms call these by default
void* operator new(std::size_t size) { return countedAlloc(size, 0); }
void* operator new(std::size_t size, std::align_val_t alignment) {
  return countedAlloc(size, static_cast<std::size_t>(alignment));
}
void operator delete(void* ptr) noexcept { countedFree(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { countedFree(ptr); }
void operator delete(void* ptr, std::align_val_t) noexcept { countedFree(ptr); }
void operator delete(void* ptr, std::size_t, std::align_val_t) noexcept {
  countedFree(ptr);
}

// Agents with a destination and a planned route of state.range(0) streets
static void BM_Memory_Agents(benchmark::State& state) {
  std::vector<dsf::Id> route(static_cast<std::size_t>(state.range(0)));
  std::iota(route.begin(), route.end(), dsf::Id{1});
  for (auto _ : state) {
    std::vector<std::unique_ptr<dsf::mobility::Agent>> agents;
    agents.reserve(N_AGENTS);
    HeapScope scope;
    for (std::size_t i = 0; i < N_AGENTS; ++i) {
      auto pAgent = std::make_unique<dsf::mobility::Agent>(i, 0, dsf::Id{0}, dsf::Id{0});
      pAgent->setPath(route);
      agents.push_back(std::move(pAgent));
    }
    state.counters["heap_bytes"] = scope.bytes();
    state.counters["heap_bytes_per_agent"] = scope.bytes() / N_AGENTS;
  }
}

static void BM_Memory_RoadNetwork_Forli(benchmark::State& state) {
  for (auto _ : state) {
    HeapScope scope;
    auto network = makeForliNetwork();
    state.counters["heap_bytes"] = scope.bytes();
    state.counters["peak_heap_bytes"] = scope.peakBytes();
    state.counters["heap_bytes_per_street"] =
        scope.bytes() / static_cast<double>(network.nEdges());
  }
}

// The dynamics without agents, after one step (which builds the router)
static void BM_Memory_Dynamics_Empty(benchmark::State& state) {
  for (auto _ : state) {
    HeapScope scope;
    auto pDynamics = makeForliDynamics();
    pDynamics->evolve();
    state.counters["heap_bytes"] = scope.bytes();
    state.counters["peak_heap_bytes"] = scope.peakBytes();
  }
}

// A scenario of Bench_Dynamics, loaded and warmed up the same way
template <typename TFactory>
static void measureScenario(benchmark::State& state, TFactory&& makeScenario) {
  for (auto _ : state) {
    HeapScope scope;
    Scenario scenario{makeScenario(static_cast<std::size_t>(state.range(0)))};
    scenario.pDynamics->evolve();
    auto const emptyBytes{scope.bytes()};
    for (std::size_t i = 1; i < WARMUP_STEPS; ++i) {
      scenario.step();
    }
    // Requesting any data empties the streets' speed samples, which pile up otherwise
    scenario.step({.saveAverageStats = true});
    auto const nAgents{static_cast<double>(scenario.pDynamics->nAgents())};
    state.counters["agents"] = nAgents;
    state.counters["heap_bytes"] = scope.bytes();
    state.counters["peak_heap_bytes"] = scope.peakBytes();
    state.counters["heap_bytes_per_agent"] = (scope.bytes() - emptyBytes) / nAgents;
  }
}

static void BM_Memory_Dynamics_ODs(benchmark::State& state) {
  measureScenario(state, makeODScenario);
}

static void BM_Memory_Dynamics_Random(benchmark::State& state) {
  measureScenario(state, makeRandomScenario);
}

BENCHMARK(BM_Memory_Agents)->ArgName("route")->Arg(50)->Iterations(1)->Repetitions(1);
BENCHMARK(BM_Memory_RoadNetwork_Forli)
    ->Unit(benchmark::kMillisecond)
    ->Iterations(1)
    ->Repetitions(1);
BENCHMARK(BM_Memory_Dynamics_Empty)
    ->Unit(benchmark::kMillisecond)
    ->Iterations(1)
    ->Repetitions(1);
BENCHMARK(BM_Memory_Dynamics_ODs)
    ->ArgName("agents")
    ->Arg(N_AGENTS)
    ->Unit(benchmark::kMillisecond)
    ->Iterations(1)
    ->Repetitions(1);
BENCHMARK(BM_Memory_Dynamics_Random)
    ->ArgName("agents")
    ->Arg(N_AGENTS)
    ->Unit(benchmark::kMillisecond)
    ->Iterations(1)
    ->Repetitions(1);

BENCHMARK_MAIN();
