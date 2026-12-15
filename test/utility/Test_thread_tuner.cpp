#include "dsf/utility/ThreadTuner.hpp"

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <random>
#include <stdexcept>
#include <vector>

using dsf::ThreadTuner;

namespace {
  using Cost = std::function<double(std::size_t)>;

  // Runs nWindows windows: each costs cost(threads), times a noise uniform in
  // [1 - noise, 1 + noise]. Returns the thread count of each window.
  std::vector<std::size_t> run(ThreadTuner& tuner,
                               Cost const& cost,
                               std::size_t const nWindows,
                               double const noise = 0.,
                               unsigned const seed = 69) {
    std::mt19937 generator{seed};
    std::uniform_real_distribution<double> factor{1. - noise, 1. + noise};
    std::vector<std::size_t> used;
    for (std::size_t i{0}; i < nWindows; ++i) {
      auto const threads{tuner.threads()};
      used.push_back(threads);
      auto const next{tuner.update(cost(threads) * factor(generator))};
      CHECK_EQ(next, tuner.threads());
    }
    return used;
  }
  // The lowest cost over the counts the tuner can choose
  double bestCost(ThreadTuner const& tuner, Cost const& cost) {
    auto best{cost(tuner.ladder().front())};
    for (auto const threads : tuner.ladder()) {
      best = std::min(best, cost(threads));
    }
    return best;
  }
  // A serial part, a part that scales, and a price per thread: lowest near sqrt(1 / price)
  Cost uShaped(double const price) {
    return [price](std::size_t const threads) {
      return 0.1 + 1. / static_cast<double>(threads) +
             price * static_cast<double>(threads);
    };
  }
}  // namespace

TEST_CASE("ThreadTuner ladder") {
  SUBCASE("One thread") {
    ThreadTuner tuner;
    CHECK_EQ(tuner.ladder(), std::vector<std::size_t>{1});
    CHECK_EQ(tuner.threads(), 1UL);
    // Nothing to choose: the count never changes
    for (auto const threads : run(tuner, uShaped(0.01), 100)) {
      CHECK_EQ(threads, 1UL);
    }
  }
  SUBCASE("The most threads close the ladder") {
    CHECK_EQ(ThreadTuner(5, 1).ladder(), std::vector<std::size_t>{1, 2, 3, 4, 5});
    CHECK_EQ(ThreadTuner(8, 1).ladder(), std::vector<std::size_t>{1, 2, 3, 4, 6, 8});
    CHECK_EQ(ThreadTuner(112, 1).ladder(),
             std::vector<std::size_t>{1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 112});
    CHECK_EQ(ThreadTuner(0, 0).ladder(), std::vector<std::size_t>{1});
  }
  SUBCASE("The start is moved onto the ladder") {
    CHECK_EQ(ThreadTuner(112, 5).threads(), 4UL);
    CHECK_EQ(ThreadTuner(112, 0).threads(), 1UL);
    CHECK_EQ(ThreadTuner(112, 12).threads(), 12UL);
    CHECK_EQ(ThreadTuner(112, 1000).threads(), 112UL);
  }
}

TEST_CASE("ThreadTuner finds the cheapest count") {
  // Lowest at 8 threads; 6 threads cost 0.4 % more, 4 and 12 threads 10 % or more
  auto const cost{uShaped(0.02)};
  SUBCASE("From below, from above and from the best count") {
    for (std::size_t const start : {1, 8, 112}) {
      CAPTURE(start);
      ThreadTuner tuner{112, start};
      run(tuner, cost, 200);
      CHECK_LE(cost(tuner.baseThreads()), 1.03 * bestCost(tuner, cost));
      // Once there, it stays
      auto const settled{tuner.baseThreads()};
      run(tuner, cost, 200);
      CHECK_EQ(tuner.baseThreads(), settled);
    }
  }
  SUBCASE("With noise on the cost") {
    for (std::size_t const start : {1, 8, 112}) {
      for (unsigned const seed : {1u, 2u, 3u, 4u, 5u}) {
        CAPTURE(start);
        CAPTURE(seed);
        ThreadTuner tuner{112, start};
        run(tuner, cost, 300, 0.01, seed);
        // The windows after it settled cost little more than the best count would
        auto total{0.};
        auto const used{run(tuner, cost, 300, 0.01, seed + 100)};
        for (auto const threads : used) {
          total += cost(threads);
        }
        CHECK_LE(total / static_cast<double>(used.size()), 1.05 * bestCost(tuner, cost));
      }
    }
  }
  SUBCASE("Trials are rare once it settled") {
    ThreadTuner tuner{112, 8};
    run(tuner, cost, 200);
    auto const used{run(tuner, cost, 1000)};
    auto const nTrials{std::ranges::count_if(used, [&tuner](std::size_t const threads) {
      return threads != tuner.baseThreads();
    })};
    // One trial every MAX_PAUSE windows at the base count, and the window after it
    CHECK_LE(nTrials, 1000 / (tuner.parameters().maxPause + 1) + 1);
    CHECK_GT(nTrials, 0);
  }
}

TEST_CASE("ThreadTuner parameters") {
  SUBCASE("Defaults") {
    ThreadTuner const tuner{112, 8};
    CHECK_EQ(tuner.parameters().upMargin, 0.03);
    CHECK_EQ(tuner.parameters().downMargin, 0.);
    CHECK_EQ(tuner.parameters().loadChange, 0.25);
    CHECK_EQ(tuner.parameters().maxPause, 16U);
  }
  SUBCASE("They are stored, and kept by a reset") {
    ThreadTuner tuner{112, 8};
    tuner.setParameters(
        {.upMargin = 0.1, .downMargin = 0.02, .loadChange = 0.5, .maxPause = 4});
    tuner.reset(16, 4);
    CHECK_EQ(tuner.parameters().upMargin, 0.1);
    CHECK_EQ(tuner.parameters().downMargin, 0.02);
    CHECK_EQ(tuner.parameters().loadChange, 0.5);
    CHECK_EQ(tuner.parameters().maxPause, 4U);
    CHECK_EQ(tuner.threads(), 4UL);
  }
  SUBCASE("Invalid ones throw and change nothing") {
    ThreadTuner tuner{112, 8};
    auto const nan{std::nan("")};
    for (auto const& parameters : {ThreadTuner::Parameters{.upMargin = -0.01},
                                   ThreadTuner::Parameters{.upMargin = 1.},
                                   ThreadTuner::Parameters{.upMargin = nan},
                                   ThreadTuner::Parameters{.downMargin = -0.01},
                                   ThreadTuner::Parameters{.downMargin = 1.},
                                   ThreadTuner::Parameters{.loadChange = 0.},
                                   ThreadTuner::Parameters{.loadChange = nan},
                                   ThreadTuner::Parameters{.maxPause = 0}}) {
      CHECK_THROWS_AS(tuner.setParameters(parameters), std::invalid_argument);
    }
    CHECK_EQ(tuner.parameters().upMargin, 0.03);
    CHECK_EQ(tuner.parameters().downMargin, 0.);
    CHECK_EQ(tuner.parameters().loadChange, 0.25);
    CHECK_EQ(tuner.parameters().maxPause, 16U);
  }
  SUBCASE("A lower margin lets a small gain move the count up") {
    // Each step of the ladder is 2 % cheaper than the one below: under the default margin
    // (see "A gain under the margin"), over a margin of 1 %
    ThreadTuner tuner{112, 1};
    tuner.setParameters({.upMargin = 0.01});
    auto const cost{[&tuner](std::size_t const threads) {
      auto const& ladder{tuner.ladder()};
      auto const step{std::ranges::find(ladder, threads) - ladder.begin()};
      return std::pow(0.98, static_cast<double>(step));
    }};
    run(tuner, cost, 300);
    CHECK_EQ(tuner.baseThreads(), 112UL);
  }
  SUBCASE("A margin on the way down keeps the count on equal cost with noise") {
    for (unsigned const seed : {1u, 2u, 3u}) {
      ThreadTuner tuner{112, 4};
      tuner.setParameters({.downMargin = 0.05});
      run(tuner, [](std::size_t) { return 2.5; }, 300, 0.01, seed);
      CHECK_EQ(tuner.baseThreads(), 4UL);
    }
  }
  SUBCASE("A shorter pause makes the trials more frequent") {
    auto const cost{uShaped(0.02)};
    auto const countTrials{[&cost](std::uint32_t const maxPause) {
      ThreadTuner tuner{112, 8};
      tuner.setParameters({.maxPause = maxPause});
      run(tuner, cost, 200);
      auto const used{run(tuner, cost, 1000)};
      return std::ranges::count_if(used, [&tuner](std::size_t const threads) {
        return threads != tuner.baseThreads();
      });
    }};
    auto const nFrequent{countTrials(2)};
    CHECK_GT(nFrequent, countTrials(16));
    // One trial every two windows at the base count, and the window after it
    CHECK_LE(nFrequent, 1000 / 3 + 1);
  }
  SUBCASE("A pause in progress is cut to the new most windows") {
    ThreadTuner tuner{112, 8};
    auto const flat{[](std::size_t) { return 2.5; }};
    // Every trial fails: the pause grows to its default limit
    run(tuner, flat, 300);
    tuner.setParameters({.maxPause = 1});
    auto const used{run(tuner, flat, 30)};
    auto const nTrials{std::ranges::count_if(
        used, [](std::size_t const threads) { return threads != 8UL; })};
    // A trial every third window (the trial, the window after it and one more at the base
    // count), where the default gives one or two in thirty
    CHECK_GE(nTrials, 9);
  }
}

TEST_CASE("ThreadTuner follows a change of the load") {
  ThreadTuner tuner{112, 4};
  // A light load, cheapest on 2 threads, then a heavy one, cheapest on 16
  auto const light{[](std::size_t const threads) {
    return 0.001 *
           (1. + 1. / static_cast<double>(threads) + 0.25 * static_cast<double>(threads));
  }};
  auto const heavy{[](std::size_t const threads) {
    return 1. + 16. / static_cast<double>(threads) +
           0.0625 * static_cast<double>(threads);
  }};
  run(tuner, light, 200);
  CHECK_EQ(tuner.baseThreads(), 2UL);
  // Not more windows than a few trials need: the change of cost makes the trials frequent
  run(tuner, heavy, 40);
  CHECK_LE(heavy(tuner.baseThreads()), 1.03 * bestCost(tuner, heavy));
  run(tuner, light, 40);
  CHECK_LE(light(tuner.baseThreads()), 1.03 * bestCost(tuner, light));
}

TEST_CASE("ThreadTuner follows a load that changes fast") {
  SUBCASE("After a move the next count is tried at once") {
    ThreadTuner tuner{112, 1};
    // The more threads the cheaper: every trial wins
    auto const used{run(
        tuner,
        [](std::size_t const threads) { return 1. / static_cast<double>(threads); },
        9)};
    // A window on 1, the trial of 2 and the window after it; then two windows per move:
    // the next trial, and a window at the new base count
    CHECK_EQ(used, std::vector<std::size_t>{1, 2, 1, 3, 2, 4, 3, 6, 4});
    CHECK_EQ(tuner.baseThreads(), 6UL);
  }
  SUBCASE("A load that rises steadily does not hide a better count") {
    ThreadTuner tuner{112, 16};
    // Each step down the ladder is 13 to 29 % cheaper, while the load rises by 20 % per
    // window: a trial costs more than the window before it, and still wins against the
    // mean of the windows around it
    auto load{1.};
    auto const cost{[&load](std::size_t const threads) {
      load *= 1.2;
      return load * std::sqrt(static_cast<double>(threads));
    }};
    run(tuner, cost, 20);
    CHECK_EQ(tuner.baseThreads(), 1UL);
  }
}

TEST_CASE("ThreadTuner does not add threads without a clear gain") {
  SUBCASE("Equal cost on every count") {
    ThreadTuner tuner{112, 4};
    auto const flat{[](std::size_t) { return 2.5; }};
    for (auto const threads : run(tuner, flat, 300)) {
      // Trials of 3 and 6 threads, never a move
      CHECK_GE(threads, 3UL);
      CHECK_LE(threads, 6UL);
    }
    CHECK_EQ(tuner.baseThreads(), 4UL);
  }
  SUBCASE("Equal cost with noise: fewer threads may win, more never do") {
    for (unsigned const seed : {1u, 2u, 3u}) {
      ThreadTuner tuner{112, 4};
      run(tuner, [](std::size_t) { return 2.5; }, 300, 0.01, seed);
      CHECK_LE(tuner.baseThreads(), 4UL);
    }
  }
  SUBCASE("A gain under the margin") {
    // Each step of the ladder is 2 % cheaper than the one below: not enough to move up
    ThreadTuner tuner{112, 1};
    auto const cost{[&tuner](std::size_t const threads) {
      auto const& ladder{tuner.ladder()};
      auto const step{std::ranges::find(ladder, threads) - ladder.begin()};
      return std::pow(0.98, static_cast<double>(step));
    }};
    run(tuner, cost, 300);
    CHECK_EQ(tuner.baseThreads(), 1UL);
  }
}

TEST_CASE("ThreadTuner ignores a cost that is not positive") {
  ThreadTuner tuner{112, 8};
  for (auto const cost : {0., -1.}) {
    for (auto i{0}; i < 50; ++i) {
      CHECK_EQ(tuner.update(cost), 8UL);
    }
  }
  CHECK_EQ(tuner.baseThreads(), 8UL);
}
