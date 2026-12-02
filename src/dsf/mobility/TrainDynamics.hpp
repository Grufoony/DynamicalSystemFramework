/// @file       /src/dsf/mobility/TrainDynamics.hpp
/// @brief      Defines the TrainDynamics class.
///
/// @details    This file contains the definition of the TrainDynamics class.
///             The TrainDynamics class evolves trains following a timetable on a network
///             of stations, where each station lets a limited number of trains depart.

#pragma once

#include "RoadNetwork.hpp"
#include "Station.hpp"
#include "Train.hpp"
#include "../base/Dynamics.hpp"

#include <ctime>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <tbb/concurrent_vector.h>

namespace dsf::mobility {
  /// @brief The TrainDynamics class represents the dynamics of trains on a network of stations.
  /// @details Each train follows its timetable: it waits in a Station until its departure,
  ///   then travels the Street to its next stop. A time step is a unit of the timetables
  ///   (e.g. a minute). The model is the one of https://github.com/AlphaKelpie/dynamictrains:
  ///   - a station has as many tracks as its capacity, and a departure keeps a track busy for
  ///     the station's management time; arrivals are never limited;
  ///   - a train never departs before its scheduled time; if no track is free it is postponed
  ///     to the first time step with a free one;
  ///   - trains are served in order of priority: the highest type first and, among trains of
  ///     the same type, the one that headed for the station first. A train does not depart if
  ///     that leaves no free track to a train before it in this order which departs within a
  ///     management time: it is postponed to the time step after that departure, together
  ///     with the trains after it;
  ///   - the travel time between two stops is the scheduled one multiplied by 1 + x, with x
  ///     drawn from an asymmetric Laplace distribution (see setTravelTimeNoise), and takes
  ///     at least one time step. A train reaching a stop after its scheduled departure leaves
  ///     one time step after its arrival, at the earliest.
  ///
  ///   At each time step every station decides its departures, in parallel, knowing the
  ///   trains that headed for it up to the previous time step. The travel time noise is a
  ///   function of the seed, the train and the stop, so the results depend neither on the
  ///   number of threads nor on the order of the stations.
  class TrainDynamics : public Dynamics<RoadNetwork> {
  private:
    std::vector<Station*> m_stations;  // Sorted by id
    // For each station, the trains leaving it in the current time step, with their street
    std::vector<std::vector<std::pair<Street*, std::unique_ptr<Train>>>> m_departures;
    // For each station, a time step before which nothing happens there: no train reaches
    // it, nor departs within a management time. Idle stations are skipped
    std::vector<std::time_t> m_nextEvents;
    tbb::concurrent_vector<std::unique_ptr<Train>> m_arrivedTrains;
    std::size_t m_nTrains{0};        // Trains added so far
    std::size_t m_nQueueNumbers{0};  // Queue numbers given so far
    double m_noiseLocation{0.0291};
    double m_noiseScale{1. / 8.14};
    double m_noiseAsymmetry{0.869};
    std::time_t m_priorityLossDelay{std::numeric_limits<std::time_t>::max()};

    /// @brief Get the index in m_stations of a station
    std::size_t m_stationIndex(Id const stationId) const;
    /// @brief Get the time a train takes to reach its next stop, if it leaves now
    std::time_t m_travelTime(Train const& train) const;
    /// @brief Let the trains reach a station and decide which ones depart from it
    void m_evolveStation(std::size_t const stationIndex);

  public:
    /// @brief Construct a new TrainDynamics object
    /// @param graph The network: trains stop at its Station nodes, which must not be added
    ///   nor replaced afterwards
    /// @param seed The seed of the travel time noise (default is std::nullopt)
    explicit TrainDynamics(RoadNetwork&& graph,
                           std::optional<unsigned int> seed = std::nullopt);

    /// @brief Set the distribution of the travel time noise
    /// @param location The location m of the asymmetric Laplace distribution
    /// @param rate The rate λ of the distribution: an infinite rate gives no fluctuation
    /// @param asymmetry The asymmetry κ of the distribution
    /// @details A travel time is the scheduled one multiplied by 1 + x, where x has density
    ///   \f$\frac{\lambda}{\kappa + 1/\kappa} e^{-\lambda\kappa(x - m)}\f$ for \f$x \geq m\f$
    ///   and \f$\frac{\lambda}{\kappa + 1/\kappa} e^{\lambda(x - m)/\kappa}\f$ otherwise.
    ///   The defaults are m = 0.0291, λ = 8.14 and κ = 0.869.
    /// @throws std::invalid_argument if the rate or the asymmetry is not positive
    void setTravelTimeNoise(double const location,
                            double const rate,
                            double const asymmetry);
    /// @brief Make the fastest trains lose their priority when they are late
    /// @param delay The arrival delay at a stop above which a train of a type above
    ///   train_t::IC becomes a train_t::IC
    /// @details By default no train loses its priority.
    void setPriorityLossDelay(std::time_t const delay) noexcept {
      m_priorityLossDelay = delay;
    }

    /// @brief Add a train, waiting at its first stop
    /// @param name The train's name
    /// @param type The train's type
    /// @param stops The train's timetable, in travel order
    /// @throws std::invalid_argument if the timetable has less than two stops, a stop is not
    ///   a station, there is no street between two consecutive stops, or the first departure
    ///   is in the past
    void addTrain(std::string name, train_t const type, std::vector<TrainStop> stops);
    /// @brief Import the trains from a CSV file
    /// @param fileName The path to the file, with no header and one train per row:
    ///   name, class, list of the names of the stations, list of the departure times, list
    ///   of the arrival times, e.g. `1,Regionale,"['A', 'B']","[10, 99]","[0, 30]"`. The first
    ///   arrival and the last departure are not used
    /// @param types The type of each train class (by default see trainTypeFromString)
    /// @details Stations are matched by name. As the file has no tracks, a street is added
    ///   between two consecutive stops when there is none.
    /// @throws std::invalid_argument if the file does not exist, or it has an unknown
    ///   station or train class: no train is added then
    void importTrains(std::string const& fileName,
                      std::unordered_map<std::string, train_t> const& types = {});

    /// @brief Evolve the dynamics by one time step
    void evolve();

    /// @brief Get the number of trains which have not reached their last stop yet
    /// @return std::size_t The number of trains in the network
    inline std::size_t nTrains() const noexcept {
      return m_nTrains - m_arrivedTrains.size();
    }
    /// @brief Get the number of trains which have reached their last stop
    /// @return std::size_t The number of arrived trains
    inline std::size_t nArrivedTrains() const noexcept { return m_arrivedTrains.size(); }
    /// @brief Get all the trains, including the arrived ones
    /// @return std::vector<Train const*> The trains, sorted by id (the order they were added)
    std::vector<Train const*> trains() const;
    /// @brief Get the network's stations
    /// @return std::vector<Station const*> The stations, sorted by id
    inline std::vector<Station const*> stations() const {
      return {m_stations.begin(), m_stations.end()};
    }
    /// @brief Save the results of the trains and of the stations in two CSV files
    /// @param prefix The files are `<prefix>tr.txt` and `<prefix>st.txt`
    /// @details The files have the format of https://github.com/AlphaKelpie/dynamictrains,
    ///   with ';' as separator. For each train: Train_id (its name), Train_Priority (its
    ///   type), Duration (the scheduled one), Train_avg_delay_a and Train_avg_delay_d (the
    ///   mean arrival and departure delays, rounded), Train_congestion. For each station:
    ///   Station_id (its name) and Station_Congestion.
    /// @throws std::runtime_error if a file cannot be opened
    void saveResults(std::string_view const prefix) const;
  };
}  // namespace dsf::mobility
