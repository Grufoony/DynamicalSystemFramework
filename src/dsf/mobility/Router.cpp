#include "Router.hpp"

#include "RoadNetwork.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <variant>

#include <spdlog/spdlog.h>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_reduce.h>

namespace dsf::mobility {
  namespace {
    constexpr std::uint32_t NO_STREET{std::numeric_limits<std::uint32_t>::max()};
    // Relative margin on the heuristic factor, so that rounding never makes the heuristic
    // exceed the cost of the street it was calibrated on
    constexpr double HEURISTIC_MARGIN{1e-12};
    // The standard normal variable of the path noise is clamped to [-bound, bound]
    constexpr double NOISE_Z_BOUND{3.};

    // Pops the entry with the lowest f first; on ties, the deepest one (highest g), which
    // is closer to the goal, then the lowest street index, for reproducibility
    struct HeapOrder {
      template <typename TEntry>
      bool operator()(TEntry const& lhs, TEntry const& rhs) const noexcept {
        if (lhs.f != rhs.f) {
          return lhs.f > rhs.f;
        }
        if (lhs.g != rhs.g) {
          return lhs.g < rhs.g;
        }
        return lhs.street > rhs.street;
      }
    };
  }  // namespace

  void Router::SearchBuffers::prepare(std::size_t const nStreets) {
    if (stamp.size() != nStreets) {
      cost.assign(nStreets, 0.);
      parent.assign(nStreets, NO_STREET);
      stamp.assign(nStreets, 0);
      generation = 0;
    }
    if (++generation == 0) {
      std::ranges::fill(stamp, 0);
      generation = 1;
    }
    heap.clear();
  }

  namespace {
    // The estimated travel time of a street plus the time needed to clear its exit queues
    double travelTime(Street const& street) {
      // Each lane releases at most one agent per time step, with probability equal to the
      // transport capacity: the mean lane queue takes queue / min(1, tc) steps to clear.
      auto const queueTime{street.nExitingAgents(Direction::ANY, true) /
                           std::min(1., street.transportCapacity())};
      return street.estimatedTravelTime() + queueTime;
    }
  }  // namespace

  Router::EdgeWeight Router::edgeWeightFunction(std::string_view const name,
                                                double const distanceCost) {
    if (name == "traveltime") {
      return travelTime;
    }
    if (name == "datt") {
      return [distanceCost](Street const& street) {
        return travelTime(street) + distanceCost * street.length();
      };
    }
    if (name == "length") {
      return [](Street const& street) { return street.length(); };
    }
    if (name == "uniform") {
      return []([[maybe_unused]] Street const& street) { return 1.0; };
    }
    // Custom attribute. Own the name: the caller's buffer (e.g. the JSON config parser) may
    // not outlive the function
    return [attribute = std::string{name}](Street const& street) {
      auto it = street.attributes().find(attribute);
      if (it == street.attributes().end()) {
        throw std::runtime_error(
            std::format("Attribute {} not found in street {}", attribute, street.id()));
      }
      return std::visit(
          [](auto&& value) -> double {
            using T = std::decay_t<decltype(value)>;
            if constexpr (std::is_arithmetic_v<T>) {
              return static_cast<double>(value);
            } else {
              throw std::runtime_error("Custom weight attribute is not a numeric type.");
            }
          },
          it->second);
    };
  }
  void Router::setEdgeWeight(std::string_view const name, double const distanceCost) {
    if (distanceCost < 0.) {
      throw std::invalid_argument(
          std::format("The distance cost ({}) must not be negative", distanceCost));
    }
    m_bAttributeWeight =
        name != "traveltime" && name != "datt" && name != "length" && name != "uniform";
    if (name == "datt") {
      // The distance cost is added to each street in the search, free-flow routes included
      m_edgeWeight = edgeWeightFunction("traveltime");
      m_distanceCost = distanceCost;
      return;
    }
    m_edgeWeight = edgeWeightFunction(name);
    m_distanceCost = 0.;
  }
  void Router::setPathRandomness(double const sigma) {
    if (sigma < 0.) {
      throw std::invalid_argument(
          std::format("The path randomness ({}) must not be negative", sigma));
    }
    m_sigma = sigma;
  }
  void Router::setMinStreetGrain(std::size_t const grain) {
    if (grain == 0) {
      throw std::invalid_argument("The fewest streets in a task must be positive");
    }
    m_minStreetGrain = grain;
  }
  double Router::noise(std::uint64_t const agentKey,
                       Id const streetId,
                       double const sigma) {
    if (sigma == 0.) {
      return 1.;
    }
    // SplitMix64 of the agent key and the street: the same noise at every call and on every
    // platform, with no shared engine
    auto state{agentKey ^
               (0x9E3779B97F4A7C15ULL * (static_cast<std::uint64_t>(streetId) + 1))};
    auto const next = [&state]() {
      state += 0x9E3779B97F4A7C15ULL;
      auto z{state};
      z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
      z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
      return z ^ (z >> 31);
    };
    // Two uniforms, in (0, 1] and [0, 1), from the top 53 bits
    auto const u1{(static_cast<double>(next() >> 11) + 1.) * 0x1.0p-53};
    auto const u2{static_cast<double>(next() >> 11) * 0x1.0p-53};
    // Box-Muller, clamped so that the noise is bounded below (see m_search)
    auto const z{
        std::clamp(std::sqrt(-2. * std::log(u1)) * std::cos(2. * std::numbers::pi * u2),
                   -NOISE_Z_BOUND,
                   NOISE_Z_BOUND)};
    return std::exp(sigma * z - sigma * sigma / 2.);
  }

  void Router::build(RoadNetwork const& network) {
    // Nodes and streets are indexed by ascending id, so that ties are broken the same way
    // whatever the iteration order of the network's containers
    std::vector<Id> nodeIds;
    nodeIds.reserve(network.nNodes());
    for (auto const& [nodeId, pNode] : network.nodes()) {
      nodeIds.push_back(nodeId);
    }
    std::ranges::sort(nodeIds);
    m_nodeIndices.clear();
    m_nodeIndices.reserve(nodeIds.size());
    for (std::uint32_t i{0}; i < nodeIds.size(); ++i) {
      m_nodeIndices.emplace(nodeIds[i], i);
    }

    m_streetIds.clear();
    m_streetIds.reserve(network.nEdges());
    for (auto const& [streetId, pStreet] : network.edges()) {
      m_streetIds.push_back(streetId);
    }
    std::ranges::sort(m_streetIds);
    auto const nStreets{m_streetIds.size()};
    m_streetIndices.clear();
    m_streetIndices.reserve(nStreets);
    m_streets.resize(nStreets);
    m_streetSources.resize(nStreets);
    m_streetTargets.resize(nStreets);
    for (std::uint32_t i{0}; i < nStreets; ++i) {
      auto const& street{network.edge(m_streetIds[i])};
      m_streetIndices.emplace(m_streetIds[i], i);
      m_streets[i] = &street;
      m_streetSources[i] = m_nodeIndices.at(street.source()->id());
      m_streetTargets[i] = m_nodeIndices.at(street.target()->id());
    }

    // Allowed turns: into an open street, following the network's turn rules
    m_turnOffsets.assign(nStreets + 1, 0);
    m_turns.clear();
    for (std::uint32_t i{0}; i < nStreets; ++i) {
      auto const& street{*m_streets[i]};
      for (auto const* pNext : street.target()->outgoingEdges()) {
        if (pNext->isActive() && RoadNetwork::isTurnAllowed(street, *pNext)) {
          m_turns.push_back(m_streetIndices.at(pNext->id()));
        }
      }
      m_turnOffsets[i + 1] = static_cast<std::uint32_t>(m_turns.size());
    }
    // Open outgoing streets of each node, for the routes starting from a node
    m_nodeOutOffsets.assign(nodeIds.size() + 1, 0);
    m_nodeOut.clear();
    for (std::uint32_t i{0}; i < nodeIds.size(); ++i) {
      for (auto const* pStreet : network.node(nodeIds[i]).outgoingEdges()) {
        if (pStreet->isActive()) {
          m_nodeOut.push_back(m_streetIndices.at(pStreet->id()));
        }
      }
      m_nodeOutOffsets[i + 1] = static_cast<std::uint32_t>(m_nodeOut.size());
    }

    m_buildHeuristic(network, nodeIds);

    m_freeFlow.weights.resize(nStreets);
    m_streetLengths.resize(nStreets);
    for (std::size_t i{0}; i < nStreets; ++i) {
      m_streetLengths[i] = m_streets[i]->length();
      m_freeFlow.weights[i] = m_streets[i]->length() / m_streets[i]->maxSpeed();
    }
    m_freeFlow.heuristicFactor = m_heuristicFactor(m_freeFlow.weights);
    m_lengthHeuristicFactor = m_heuristicFactor(m_streetLengths);

    updateCurrentWeights();
    spdlog::debug("Built the routing graph: {} streets, {} turns, heuristic {}",
                  nStreets,
                  m_turns.size(),
                  m_bHeuristic ? "available" : "unavailable");
  }

  void Router::m_buildHeuristic(RoadNetwork const& network, std::span<Id const> nodeIds) {
    m_bHeuristic = false;
    m_nodeX.clear();
    m_nodeY.clear();
    m_streetDistances.clear();
    // Only the nodes touching a street can be on a route
    std::vector<bool> bTouched(nodeIds.size(), false);
    for (std::size_t i{0}; i < m_streetIds.size(); ++i) {
      bTouched[m_streetSources[i]] = true;
      bTouched[m_streetTargets[i]] = true;
    }
    bool bLonLat{true};
    double sumY{0.};
    std::size_t nTouched{0};
    for (std::size_t i{0}; i < nodeIds.size(); ++i) {
      if (!bTouched[i]) {
        continue;
      }
      auto const& optGeometry{network.node(nodeIds[i]).geometry()};
      if (!optGeometry.has_value()) {
        spdlog::debug("Node {} has no coordinates: routes are planned without heuristic.",
                      nodeIds[i]);
        return;
      }
      bLonLat = bLonLat && std::abs(optGeometry->x()) <= 180. &&
                std::abs(optGeometry->y()) <= 90.;
      sumY += optGeometry->y();
      ++nTouched;
    }
    if (nTouched == 0) {
      return;
    }
    // Longitude degrees shrink with the latitude: rescale them to keep distances isotropic.
    // Any metric keeps the heuristic admissible, as its scale is calibrated on the streets.
    auto const xScale{
        bLonLat ? std::cos(sumY / static_cast<double>(nTouched) * std::numbers::pi / 180.)
                : 1.};
    m_nodeX.assign(nodeIds.size(), 0.);
    m_nodeY.assign(nodeIds.size(), 0.);
    for (std::size_t i{0}; i < nodeIds.size(); ++i) {
      if (bTouched[i]) {
        auto const& point{*network.node(nodeIds[i]).geometry()};
        m_nodeX[i] = point.x() * xScale;
        m_nodeY[i] = point.y();
      }
    }
    m_streetDistances.resize(m_streetIds.size());
    for (std::size_t i{0}; i < m_streetIds.size(); ++i) {
      m_streetDistances[i] =
          std::hypot(m_nodeX[m_streetTargets[i]] - m_nodeX[m_streetSources[i]],
                     m_nodeY[m_streetTargets[i]] - m_nodeY[m_streetSources[i]]);
    }
    m_bHeuristic = true;
  }

  double Router::m_heuristicFactor(std::span<double const> weights) const {
    if (!m_bHeuristic) {
      return 0.;
    }
    auto factor{std::numeric_limits<double>::infinity()};
    for (std::size_t i{0}; i < weights.size(); ++i) {
      if (m_streetDistances[i] > 0.) {
        factor = std::min(factor, weights[i] / m_streetDistances[i]);
      }
    }
    // No street with a positive length, or a non-positive cost: no usable heuristic
    if (!std::isfinite(factor) || !(factor > 0.)) {
      return 0.;
    }
    return factor * (1. - HEURISTIC_MARGIN);
  }

  void Router::updateCurrentWeights() {
    auto const nStreets{m_streetIds.size()};
    m_current.weights.resize(nStreets);
    if (!m_bHeuristic) {
      tbb::parallel_for(tbb::blocked_range<std::size_t>(0, nStreets, m_minStreetGrain),
                        [&](tbb::blocked_range<std::size_t> const& range) {
                          for (auto i{range.begin()}; i != range.end(); ++i) {
                            m_current.weights[i] = m_edgeWeight(*m_streets[i]);
                          }
                        });
      m_current.heuristicFactor = 0.;
      return;
    }
    // Take the snapshot and calibrate the heuristic in the same pass
    m_setCurrentMinRatio(tbb::parallel_reduce(
        tbb::blocked_range<std::size_t>(0, nStreets, m_minStreetGrain),
        std::numeric_limits<double>::infinity(),
        [&](tbb::blocked_range<std::size_t> const& range, double minFactor) {
          for (auto i{range.begin()}; i != range.end(); ++i) {
            auto const weight{m_edgeWeight(*m_streets[i])};
            m_current.weights[i] = weight;
            if (m_streetDistances[i] > 0.) {
              minFactor = std::min(minFactor, weight / m_streetDistances[i]);
            }
          }
          return minFactor;
        },
        [](double const lhs, double const rhs) { return std::min(lhs, rhs); }));
  }
  void Router::updateCurrentWeights(std::span<Id const> const streetIds) {
    if (m_bAttributeWeight) {
      updateCurrentWeights();
      return;
    }
    if (m_refreshStamps.size() != m_streetIds.size()) {
      m_refreshStamps.assign(m_streetIds.size(), 0);
      m_refreshGeneration = 0;
    }
    if (++m_refreshGeneration == 0) {
      std::ranges::fill(m_refreshStamps, 0);
      m_refreshGeneration = 1;
    }
    m_refreshIndices.clear();
    for (auto const streetId : streetIds) {
      auto const index{m_streetIndex(streetId)};
      if (m_refreshStamps[index] != m_refreshGeneration) {
        m_refreshStamps[index] = m_refreshGeneration;
        m_refreshIndices.push_back(index);
      }
    }
    struct Refresh {
      double minRatio{std::numeric_limits<double>::infinity()};
      // Whether a street which had the lowest ratio of all now has a higher one
      bool bLostMin{false};
    };
    auto const refresh{tbb::parallel_reduce(
        tbb::blocked_range<std::size_t>(0, m_refreshIndices.size(), m_minStreetGrain),
        Refresh{},
        [&](tbb::blocked_range<std::size_t> const& range, Refresh result) {
          for (auto k{range.begin()}; k != range.end(); ++k) {
            auto const i{m_refreshIndices[k]};
            auto const weight{m_edgeWeight(*m_streets[i])};
            if (m_bHeuristic && m_streetDistances[i] > 0.) {
              auto const ratio{weight / m_streetDistances[i]};
              result.bLostMin =
                  result.bLostMin ||
                  (ratio > m_currentMinRatio &&
                   m_current.weights[i] / m_streetDistances[i] == m_currentMinRatio);
              result.minRatio = std::min(result.minRatio, ratio);
            }
            m_current.weights[i] = weight;
          }
          return result;
        },
        [](Refresh const& lhs, Refresh const& rhs) {
          return Refresh{std::min(lhs.minRatio, rhs.minRatio),
                         lhs.bLostMin || rhs.bLostMin};
        })};
    if (!m_bHeuristic) {
      return;
    }
    if (!refresh.bLostMin) {
      m_setCurrentMinRatio(std::min(m_currentMinRatio, refresh.minRatio));
      return;
    }
    // The lowest ratio is to be found again, among the weights of all the streets
    m_setCurrentMinRatio(tbb::parallel_reduce(
        tbb::blocked_range<std::size_t>(0, m_streetIds.size(), m_minStreetGrain),
        std::numeric_limits<double>::infinity(),
        [&](tbb::blocked_range<std::size_t> const& range, double minRatio) {
          for (auto i{range.begin()}; i != range.end(); ++i) {
            if (m_streetDistances[i] > 0.) {
              minRatio = std::min(minRatio, m_current.weights[i] / m_streetDistances[i]);
            }
          }
          return minRatio;
        },
        [](double const lhs, double const rhs) { return std::min(lhs, rhs); }));
  }
  void Router::m_setCurrentMinRatio(double const minRatio) {
    m_currentMinRatio = minRatio;
    m_current.heuristicFactor = (std::isfinite(minRatio) && minRatio > 0.)
                                    ? minRatio * (1. - HEURISTIC_MARGIN)
                                    : 0.;
  }

  std::uint32_t Router::m_streetIndex(Id const streetId) const {
    auto const it{m_streetIndices.find(streetId)};
    if (it == m_streetIndices.cend()) {
      throw std::out_of_range(std::format(
          "Street {} is not in the routing graph: rebuild it after changing the network.",
          streetId));
    }
    return it->second;
  }
  std::uint32_t Router::m_nodeIndex(Id const nodeId) const {
    auto const it{m_nodeIndices.find(nodeId)};
    if (it == m_nodeIndices.cend()) {
      throw std::out_of_range(std::format(
          "Node {} is not in the routing graph: rebuild it after changing the network.",
          nodeId));
    }
    return it->second;
  }
  Router::WeightSet const& Router::m_weightSet(RouteWeights const weights) const noexcept {
    return weights == RouteWeights::CURRENT ? m_current : m_freeFlow;
  }

  std::vector<Id> Router::route(Id const fromStreetId,
                                Id const goalStreetId,
                                RouteWeights const weights,
                                std::uint64_t const agentKey) const {
    auto const start{m_streetIndex(fromStreetId)};
    return m_search(std::span{&start, 1},
                    false,
                    m_streetIndex(goalStreetId),
                    m_weightSet(weights),
                    agentKey);
  }

  std::vector<Id> Router::routeFromNode(Id const fromNodeId,
                                        Id const goalStreetId,
                                        RouteWeights const weights,
                                        std::uint64_t const agentKey) const {
    auto const node{m_nodeIndex(fromNodeId)};
    auto const goal{m_streetIndex(goalStreetId)};
    return m_search(
        std::span{m_nodeOut}.subspan(m_nodeOutOffsets[node],
                                     m_nodeOutOffsets[node + 1] - m_nodeOutOffsets[node]),
        true,
        goal,
        m_weightSet(weights),
        agentKey);
  }

  std::vector<Id> Router::routeFromStreets(std::span<Id const> fromStreetIds,
                                           Id const goalStreetId,
                                           RouteWeights const weights,
                                           std::uint64_t const agentKey) const {
    std::vector<std::uint32_t> starts;
    starts.reserve(fromStreetIds.size());
    for (auto const streetId : fromStreetIds) {
      starts.push_back(m_streetIndex(streetId));
    }
    return m_search(
        starts, true, m_streetIndex(goalStreetId), m_weightSet(weights), agentKey);
  }

  double Router::routeCost(std::span<Id const> route,
                           RouteWeights const weights,
                           std::uint64_t const agentKey) const {
    auto const& weightSet{m_weightSet(weights)};
    double cost{0.};
    for (std::size_t i{1}; i < route.size(); ++i) {
      auto const street{m_streetIndex(route[i])};
      cost += noise(agentKey, route[i], m_sigma) *
              (weightSet.weights[street] + m_distanceCost * m_streetLengths[street]);
    }
    return cost;
  }

  bool Router::isTurnAllowed(Id const fromStreetId, Id const toStreetId) const {
    auto const itFrom{m_streetIndices.find(fromStreetId)};
    auto const itTo{m_streetIndices.find(toStreetId)};
    if (itFrom == m_streetIndices.cend() || itTo == m_streetIndices.cend()) {
      return false;
    }
    auto const turns{std::span{m_turns}.subspan(
        m_turnOffsets[itFrom->second],
        m_turnOffsets[itFrom->second + 1] - m_turnOffsets[itFrom->second])};
    return std::ranges::find(turns, itTo->second) != turns.end();
  }

  std::vector<Id> Router::m_search(std::span<std::uint32_t const> starts,
                                   bool const bCountStartCost,
                                   std::uint32_t const goalStreet,
                                   WeightSet const& weightSet,
                                   std::uint64_t const agentKey) const {
    assert(weightSet.weights.size() == m_streetIds.size());
    auto& buffers{m_buffers.local()};
    buffers.prepare(m_streetIds.size());
    auto const generation{buffers.generation};
    auto& cost{buffers.cost};
    auto& parent{buffers.parent};
    auto& stamp{buffers.stamp};
    auto& heap{buffers.heap};

    // Dijkstra's algorithm is A* without heuristic. With a distance cost, each term of the
    // cost is bounded by its own factor, so their sum bounds the cost. With path randomness,
    // each street cost is multiplied by a noise of at least minNoise, which scales the bound
    auto const minNoise{
        m_sigma > 0. ? std::exp(-m_sigma * NOISE_Z_BOUND - m_sigma * m_sigma / 2.) : 1.};
    auto const factor{m_algorithm == RouteAlgorithm::ASTAR
                          ? minNoise * (weightSet.heuristicFactor +
                                        m_distanceCost * m_lengthHeuristicFactor)
                          : 0.};
    auto const goalNode{m_streetTargets[goalStreet]};
    auto const goalX{factor > 0. ? m_nodeX[goalNode] : 0.};
    auto const goalY{factor > 0. ? m_nodeY[goalNode] : 0.};
    auto const heuristic = [&](std::uint32_t const street) {
      if (factor == 0.) {
        return 0.;
      }
      auto const node{m_streetTargets[street]};
      return factor * std::hypot(m_nodeX[node] - goalX, m_nodeY[node] - goalY);
    };
    auto const streetCost = [&](std::uint32_t const street) {
      auto const cost{weightSet.weights[street] +
                      m_distanceCost * m_streetLengths[street]};
      return m_sigma > 0. ? noise(agentKey, m_streetIds[street], m_sigma) * cost : cost;
    };
    // Record a cheaper way to reach a street, and queue it
    auto const relax =
        [&](std::uint32_t const street, double const g, std::uint32_t const from) {
          if (stamp[street] == generation && cost[street] <= g) {
            return;
          }
          stamp[street] = generation;
          cost[street] = g;
          parent[street] = from;
          heap.push_back({g + heuristic(street), g, street});
          std::ranges::push_heap(heap, HeapOrder{});
        };

    for (auto const street : starts) {
      relax(street, bCountStartCost ? streetCost(street) : 0., NO_STREET);
    }
    while (!heap.empty()) {
      std::ranges::pop_heap(heap, HeapOrder{});
      auto const g{heap.back().g};
      auto const street{heap.back().street};
      heap.pop_back();
      if (g > cost[street]) {
        continue;  // A cheaper way to this street was found after queueing this one
      }
      if (street == goalStreet) {
        std::vector<Id> route;
        for (auto current{street}; current != NO_STREET; current = parent[current]) {
          route.push_back(m_streetIds[current]);
        }
        std::ranges::reverse(route);
        return route;
      }
      for (auto i{m_turnOffsets[street]}; i < m_turnOffsets[street + 1]; ++i) {
        auto const next{m_turns[i]};
        relax(next, g + streetCost(next), street);
      }
    }
    return {};
  }
}  // namespace dsf::mobility
