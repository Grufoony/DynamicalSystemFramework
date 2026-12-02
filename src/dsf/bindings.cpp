#include "dsf.hpp"

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/string_view.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/unordered_set.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/spdlog.h>

namespace nb = nanobind;

NB_MODULE(dsf_cpp, m) {
  m.doc() = "Python bindings for the DSF library";
  m.attr("__version__") = dsf::version();

  // Create mobility submodule
  auto mobility = m.def_submodule("mobility",
                                  "Bindings for mobility-related classes and functions, "
                                  "under the dsf::mobility C++ namespace.");
  mobility.attr("DB_SCHEMA_VERSION") = dsf::mobility::DB_SCHEMA_VERSION;
  auto mdt = m.def_submodule("mdt",
                             "Bindings for movement data tools (MDT) related classes and "
                             "functions, under the dsf::mdt C++ namespace.");

  auto logging =
      m.def_submodule("logging",
                      "Bindings for logging-related classes and functions, under the "
                      "spdlog C++ namespace.");

  // Bind AgentInsertionMethod enum
  nb::enum_<dsf::mobility::AgentInsertionMethod>(mobility, "AgentInsertionMethod")
      .value("ODS", dsf::mobility::AgentInsertionMethod::ODS)
      .value("RANDOM", dsf::mobility::AgentInsertionMethod::RANDOM)
      .value("RANDOM_WEIGHTED_ORIGIN",
             dsf::mobility::AgentInsertionMethod::RANDOM_WEIGHTED_ORIGIN)
      .value("RANDOM_ODS", dsf::mobility::AgentInsertionMethod::RANDOM_ODS)
      .value("CONDITIONAL_RANDOM_ODS",
             dsf::mobility::AgentInsertionMethod::CONDITIONAL_RANDOM_ODS)
      .value("UNIFORM", dsf::mobility::AgentInsertionMethod::UNIFORM)
      .export_values();

  // Bind DynamicsMode enum
  nb::enum_<dsf::mobility::DynamicsMode>(mobility, "DynamicsMode")
      .value("EDGES", dsf::mobility::DynamicsMode::EDGES)
      .value("NODES", dsf::mobility::DynamicsMode::NODES)
      .export_values();

  nb::enum_<dsf::mobility::RouteAlgorithm>(mobility, "RouteAlgorithm")
      .value("ASTAR", dsf::mobility::RouteAlgorithm::ASTAR)
      .value("DIJKSTRA", dsf::mobility::RouteAlgorithm::DIJKSTRA)
      .export_values();

  nb::enum_<dsf::mobility::RouteWeights>(mobility, "RouteWeights")
      .value("FREE_FLOW", dsf::mobility::RouteWeights::FREE_FLOW)
      .value("CURRENT", dsf::mobility::RouteWeights::CURRENT)
      .export_values();

  // Bind TrafficLightOptimization enum
  nb::enum_<dsf::TrafficLightOptimization>(mobility, "TrafficLightOptimization")
      .value("SINGLE_TAIL", dsf::TrafficLightOptimization::SINGLE_TAIL)
      .value("DOUBLE_TAIL", dsf::TrafficLightOptimization::DOUBLE_TAIL)
      .export_values();

  // Bind SpeedFunction enum
  nb::enum_<dsf::SpeedFunction>(mobility, "SpeedFunction")
      .value("CUSTOM", dsf::SpeedFunction::CUSTOM)
      .value("LINEAR", dsf::SpeedFunction::LINEAR)
      .value("CONSTANT", dsf::SpeedFunction::CONSTANT)
      .export_values();

  // Bind Direction enum
  nb::enum_<dsf::Direction>(mobility, "Direction")
      .value("RIGHT", dsf::Direction::RIGHT)
      .value("STRAIGHT", dsf::Direction::STRAIGHT)
      .value("LEFT", dsf::Direction::LEFT)
      .value("UTURN", dsf::Direction::UTURN)
      .value("RIGHTANDSTRAIGHT", dsf::Direction::RIGHTANDSTRAIGHT)
      .value("LEFTANDSTRAIGHT", dsf::Direction::LEFTANDSTRAIGHT)
      .value("ANY", dsf::Direction::ANY)
      .export_values();

  // Bind RoadStatus enum
  nb::enum_<dsf::mobility::RoadStatus>(mobility, "RoadStatus")
      .value("OPEN", dsf::mobility::RoadStatus::OPEN)
      .value("CLOSED", dsf::mobility::RoadStatus::CLOSED)
      .export_values();

  // Bind train_t enum
  nb::enum_<dsf::train_t>(mobility, "TrainType")
      .value("BUS", dsf::train_t::BUS)
      .value("SFM", dsf::train_t::SFM)
      .value("R", dsf::train_t::R)
      .value("RV", dsf::train_t::RV)
      .value("IC", dsf::train_t::IC)
      .value("FRECCIA", dsf::train_t::FRECCIA)
      .value("FRECCIAROSSA", dsf::train_t::FRECCIAROSSA)
      .value("ES", dsf::train_t::ES);

  // Bind spdlog log level enum
  nb::enum_<spdlog::level::level_enum>(logging, "LogLevel")
      .value("TRACE", spdlog::level::trace)
      .value("DEBUG", spdlog::level::debug)
      .value("INFO", spdlog::level::info)
      .value("WARN", spdlog::level::warn)
      .value("ERROR", spdlog::level::err)
      .value("CRITICAL", spdlog::level::critical)
      .value("OFF", spdlog::level::off)
      .export_values();

  logging.def(
      "set_level",
      [](spdlog::level::level_enum level) { spdlog::set_level(level); },
      nb::arg("level"),
      "Set the global log level");

  logging.def(
      "to_file",
      [](std::string const& fileName) {
        try {
          auto file_logger = spdlog::basic_logger_mt("dsf_file_logger", fileName);
          spdlog::set_default_logger(file_logger);
          spdlog::info("Logging to file: {}", fileName);
        } catch (const spdlog::spdlog_ex& ex) {
          spdlog::error("Log initialization failed: {}", ex.what());
        }
      },
      nb::arg("fileName"),
      "Configure the global logger to write to a file");

  logging.def(
      "info",
      [](std::string const& message) { spdlog::info("{}", message); },
      nb::arg("message"),
      "Log an info message");

  logging.def(
      "warn",
      [](std::string const& message) { spdlog::warn("{}", message); },
      nb::arg("message"),
      "Log a warning message");

  logging.def(
      "error",
      [](std::string const& message) { spdlog::error("{}", message); },
      nb::arg("message"),
      "Log an error message");

  logging.def(
      "debug",
      [](std::string const& message) { spdlog::debug("{}", message); },
      nb::arg("message"),
      "Log a debug message");

  // Bind Street class to mobility submodule
  auto street =
      nb::class_<dsf::mobility::Street>(mobility, "Street")
          .def(
              "__repr__",
              [](const dsf::mobility::Street& s) { return std::format("{}", s); },
              R"doc(Return a string representation of the Street object.)doc")
          .def("id",
               &dsf::mobility::Street::id,
               R"doc(Return the unique identifier of this street.

    Returns:
      int: The street id.)doc")
          .def(
              "source",
              [](dsf::mobility::Street const& self) { return self.source()->id(); },
              R"doc(Get the source node id of this street.

    Returns:
        int: Source node id.)doc")
          .def(
              "target",
              [](dsf::mobility::Street const& self) { return self.target()->id(); },
              R"doc(Get the target node id of this street.

    Returns:
        int: Target node id.)doc")
          .def(
              "reverse",
              [](dsf::mobility::Street const& self) -> std::optional<dsf::Id> {
                if (auto const* pReverse{self.reverse()}) {
                  return pReverse->id();
                }
                return std::nullopt;
              },
              R"doc(Get the id of the reverse street, i.e. the one going from this street's target to its source.

    Returns:
        int | None: Reverse street id, or None if there is no reverse street.)doc")
          .def("geometry",
               &dsf::mobility::Street::geometry,
               R"doc(Get the geometry object for this street.

    Returns:
        object: Geometry representation (library-specific).)doc")
          .def("name",
               &dsf::mobility::Street::name,
               R"doc(Get the name of the street.

    Returns:
        str: The street's name (empty if unnamed).)doc")
          .def("length",
               &dsf::mobility::Street::length,
               R"doc(Get the length of the street.

    Returns:
        float: Length in metres.)doc")
          .def("nLanes",
               &dsf::mobility::Street::nLanes,
               R"doc(Get the number of lanes on this street.

    Returns:
        int: Number of lanes.)doc")
          .def("maxSpeed",
               &dsf::mobility::Street::maxSpeed,
               R"doc(Get the maximum permitted speed on this street.

    Returns:
        float: Maximum speed in m/s.)doc")
          .def("capacity",
               &dsf::mobility::Street::capacity,
               R"doc(Get the capacity of this street.

    Returns:
        int: Capacity as the number of vehicles.)doc")
          .def("transportCapacity",
               &dsf::mobility::Street::transportCapacity,
               R"doc(Get the transport capacity of this street.

    Each lane releases at most this many agents per time step: a lone agent
    leaves at once, a queue at this rate.

    Returns:
        float: Transport capacity, in agents per lane and time step.)doc")
          .def("roadStatus",
               &dsf::mobility::Street::roadStatus,
               R"doc(Get the current status of the road.

    Returns:
        RoadStatus: Enum value indicating OPEN or CLOSED.)doc")
          .def("nExitingAgents",
               &dsf::mobility::Street::nExitingAgents,
               nb::arg("direction") = dsf::Direction::ANY,
               nb::arg("normalizeOnNLanes") = false,
               R"doc(Get the number of agents exiting this street in the current step.
    Args:
        direction (Direction, optional): Filter exiting agents by direction. Default is ANY.
        normalizeOnNLanes (bool, optional): If true, normalize the count by the number

    Returns:
        int: Number of exiting agents.)doc")
          .def(
              "density",
              [&](dsf::mobility::Street const& self, bool normalized) {
                if (normalized) {
                  return self.density<true>();
                }
                return self.density<false>();
              },
              nb::arg("normalized") = false,
              R"doc(Get the current density of agents on this street.
    Args:
        normalized (bool, optional): If true, return density normalized by capacity.

    Returns:
        float: Density value.)doc")
          .def(
              "movingDensity",
              [&](dsf::mobility::Street const& self, bool normalized) {
                if (normalized) {
                  return self.movingDensity<true>();
                }
                return self.movingDensity<false>();
              },
              nb::arg("normalized") = false,
              R"doc(Get the current density of the agents travelling this street, excluding the queued ones.
    Args:
        normalized (bool, optional): If true, return density normalized by capacity.

    Returns:
        float: Density value.)doc")
          .def("estimatedTravelTime",
               &dsf::mobility::Street::estimatedTravelTime,
               "Get estimated travel time for this street using the active estimator.")
          .def("attributes",
               &dsf::mobility::Street::attributes,
               R"doc(Get the attribute dictionary for this street.

    Returns:
        dict: Mapping of attribute names to values.)doc");

  // Expose coil counter helpers and road-level static setter
  street
      .def_static("setMeanVehicleLength",
                  &dsf::mobility::Road::setMeanVehicleLength,
                  nb::arg("meanVehicleLength"),
                  R"doc(Set the global mean vehicle length in metres.)doc")
      .def("counts",
           &dsf::mobility::Street::counts,
           R"doc(Get the counts of the coil (if enabled).

    Returns:
        int: Number of counts recorded by the coil, or 0 if none.)doc")
      .def("resetCounter",
           &dsf::mobility::Street::resetCounter,
           R"doc(Reset the coil counter on this street.)doc");

  // Bind RoadJunction class to mobility submodule
  nb::class_<dsf::mobility::RoadJunction>(mobility, "RoadJunction")
      .def("id",
           &dsf::mobility::RoadJunction::id,
           R"doc(Return the unique identifier for this junction.

    Returns:
        int: Junction id.)doc")
      .def("geometry",
           &dsf::mobility::RoadJunction::geometry,
           R"doc(Get the geometry of the junction.

    Returns:
        object: Geometry representation.)doc")
      .def("capacity",
           &dsf::mobility::RoadJunction::capacity,
           R"doc(Get the capacity of the junction.

    Returns:
        int: Capacity value.)doc")
      .def("transportCapacity",
           &dsf::mobility::RoadJunction::transportCapacity,
           R"doc(Get the transport capacity of the junction.

    The junction releases at most this many agents per time step: a lone agent
    leaves at once, a queue at this rate.

    Returns:
        float: Transport capacity, in agents per time step.)doc")
      .def("attributes",
           &dsf::mobility::RoadJunction::attributes,
           R"doc(Get the attribute dictionary for this junction.

    Returns:
        dict: Mapping of attribute names to values.)doc");

  // Bind TrafficLightPhase and TrafficLight classes.
  nb::class_<dsf::mobility::TrafficLightPhase>(mobility, "TrafficLightPhase")
      .def(nb::init<dsf::Delay>(),
           nb::arg("duration"),
           R"doc(Create a TrafficLightPhase(duration).)doc")
      .def(nb::init<dsf::Delay,
                    std::unordered_map<dsf::Id, std::unordered_set<dsf::Direction>>>(),
           nb::arg("duration"),
           nb::arg("greenSet"),
           R"doc(Create a TrafficLightPhase(duration, greenSet).)doc")
      .def(
          "__repr__",
          [](const dsf::mobility::TrafficLightPhase& p) { return std::format("{}", p); },
          R"doc(Return a string representation of the TrafficLightPhase object.)doc")
      .def("addGreen",
           nb::overload_cast<dsf::Id, dsf::Direction>(
               &dsf::mobility::TrafficLightPhase::addGreen),
           nb::arg("streetId"),
           nb::arg("direction"))
      .def("addGreen",
           nb::overload_cast<dsf::Id>(&dsf::mobility::TrafficLightPhase::addGreen),
           nb::arg("streetId"),
           R"doc(Add a street to the phase's green set.

        Args:
          streetId (int): Identifier of the street to grant green.

        Returns:
          None)doc")
      .def("containsStreet",
           &dsf::mobility::TrafficLightPhase::containsStreet,
           R"doc(Check whether the phase controls the given street.

        Args:
          streetId (int): Street identifier to query.

        Returns:
          bool: True if the street is part of the phase's green set.)doc")
      .def("containsGreen",
           &dsf::mobility::TrafficLightPhase::containsGreen,
           R"doc(Check whether the phase grants green for a given direction on a street.

        Args:
          streetId (int): Street identifier.
          direction (Direction): Direction to query.

        Returns:
          bool: True if the direction on the street is green in this phase.)doc")
      .def("duration",
           &dsf::mobility::TrafficLightPhase::duration,
           R"doc(Get the duration of this traffic light phase.

        Returns:
          Delay: Phase duration in simulation time units.)doc")
      .def("setDuration",
           &dsf::mobility::TrafficLightPhase::setDuration,
           R"doc(Set the duration of this traffic light phase.

        Args:
          duration (Delay): New phase duration.

        Returns:
          None)doc")
      .def("greenSet",
           &dsf::mobility::TrafficLightPhase::greenSet,
           nb::rv_policy::reference_internal,
           R"doc(Return the internal green set for this phase.

        Returns:
          Mapping[int, set[Direction]]: Internal mapping of street id to allowed directions (reference).)doc");

  nb::class_<dsf::mobility::Intersection, dsf::mobility::RoadJunction>(mobility,
                                                                       "Intersection")
      .def(nb::init<dsf::Id>(), nb::arg("id"))
      .def(nb::init<dsf::Id, dsf::geometry::Point>(), nb::arg("id"), nb::arg("point"))
      .def(
          "__repr__",
          [](const dsf::mobility::Intersection& i) { return std::format("{}", i); },
          R"doc(Return a string representation of the Intersection object.)doc");

  nb::class_<dsf::mobility::TrafficLight, dsf::mobility::RoadJunction>(mobility,
                                                                       "TrafficLight")
      .def(nb::init<dsf::Id>(), nb::arg("id"))
      .def(nb::init<dsf::Id, dsf::geometry::Point>(), nb::arg("id"), nb::arg("point"))
      .def(nb::init<dsf::mobility::RoadJunction const&>(), nb::arg("node"))
      .def(
          "__repr__",
          [](const dsf::mobility::TrafficLight& tl) { return std::format("{}", tl); },
          R"doc(Return a string representation of the TrafficLight object.)doc")
      .def("setAllowFreeTurns",
           &dsf::mobility::TrafficLight::setAllowFreeTurns,
           nb::arg("allow"),
           R"doc(Enable or disable free (uncontrolled) turning movements at this junction.

      Args:
          allow (bool): True to allow free turns, False to enforce phases.

      Returns:
          None)doc")
      .def("addPhase",
           &dsf::mobility::TrafficLight::addPhase,
           nb::arg("phase"),
           R"doc(Add a traffic light phase to the end of the phase list.

      Args:
          phase (TrafficLightPhase): Phase to append.

      Returns:
          None)doc")
      .def("setPhases",
           &dsf::mobility::TrafficLight::setPhases,
           nb::arg("phases"),
           R"doc(Replace the current phases with the provided sequence.

      Args:
          phases (Sequence[TrafficLightPhase]): New ordered list of phases.

      Returns:
          None)doc")
      .def(
          "clearPhases",
          &dsf::mobility::TrafficLight::clearPhases,
          R"doc(Remove all configured phases, leaving the traffic light with no phases.)doc")
      .def("snapshot",
           &dsf::mobility::TrafficLight::snapshot,
           R"doc(Capture the current traffic light state for later restoration.)doc")
      .def(
          "restore",
          &dsf::mobility::TrafficLight::restore,
          R"doc(Restore the traffic light state previously captured by `snapshot()`.)doc")
      .def("reset",
           &dsf::mobility::TrafficLight::reset,
           R"doc(Reset the traffic light to its default configuration and timing.)doc")
      .def("isGreen",
           &dsf::mobility::TrafficLight::isGreen,
           nb::arg("streetId"),
           nb::arg("direction"),
           R"doc(Check whether a given street and direction currently has green.

      Args:
          streetId (int): Street identifier.
          direction (Direction): Direction to query.

      Returns:
          bool: True if green, False otherwise.)doc")
      .def(
          "cycleTime",
          &dsf::mobility::TrafficLight::cycleTime,
          R"doc(Get the total cycle time of the traffic light (sum of all phase durations).

      Returns:
          Delay: Cycle time in simulation units.)doc")
      .def("meanGreenTime",
           &dsf::mobility::TrafficLight::meanGreenTime,
           nb::arg("priorityStreets"),
           R"doc(Compute mean green time for a set of priority streets.

      Args:
          priorityStreets (Sequence[int]): Streets to consider as priority.

      Returns:
          double: Mean green duration for the provided streets.)doc")
      .def("isDefault",
           &dsf::mobility::TrafficLight::isDefault,
           R"doc(Check whether the traffic light is currently using its default phases.

      Returns:
          bool: True if default phases are active.)doc")
      .def("advanceBy",
           &dsf::mobility::TrafficLight::advanceBy,
           nb::arg("offset"),
           R"doc(Advance the internal phase clock by the given offset.

      Args:
          offset (Delay): Amount to advance the clock by.

      Returns:
          None)doc")
      .def("counter",
           &dsf::mobility::TrafficLight::counter,
           R"doc(Get the internal event counter used for optimizations or statistics.

      Returns:
          size_t: Counter value.)doc")
      .def("currentPhaseIndex",
           &dsf::mobility::TrafficLight::currentPhaseIndex,
           R"doc(Get the index of the currently active phase.

      Returns:
          int: Current phase index (0-based).)doc")
      .def("phases",
           &dsf::mobility::TrafficLight::phases,
           nb::rv_policy::reference_internal,
           R"doc(Return the list of configured phases (reference).

      Returns:
          Sequence[TrafficLightPhase]: Reference to phase list.)doc")
      .def(
          "defaultPhases",
          &dsf::mobility::TrafficLight::defaultPhases,
          nb::rv_policy::reference_internal,
          R"doc(Return the default phase configuration for this traffic light (reference).

      Returns:
          Sequence[TrafficLightPhase]: Reference to default phase list.)doc")
      .def("phase",
           &dsf::mobility::TrafficLight::phase,
           nb::arg("index"),
           nb::rv_policy::reference_internal,
           R"doc(Get a reference to the phase at the given index.

      Args:
          index (int): Index of the phase to retrieve.

      Returns:
          TrafficLightPhase: Reference to the requested phase.)doc");

  // Bind Measurement to main module
  // Bind Station class: stations are made by RoadNetwork.makeStation or importStations
  nb::class_<dsf::mobility::Station, dsf::mobility::RoadJunction>(mobility, "Station")
      .def(
          "name",
          [](dsf::mobility::Station const& self) { return self.name(); },
          R"doc(Get the name of the station.

    Returns:
        str: The name.)doc")
      .def("setCapacity",
           &dsf::mobility::Station::setCapacity,
           nb::arg("capacity"),
           R"doc(Set the capacity of the station, i.e. its number of tracks.

    Args:
        capacity (int): The number of tracks. New tracks are free.)doc")
      .def("managementTime",
           &dsf::mobility::Station::managementTime,
           R"doc(Get the time a track is busy after a departure.

    Returns:
        int: The management time, in time steps.)doc")
      .def(
          "nTrains",
          [](dsf::mobility::Station const& self) { return self.trains().size(); },
          R"doc(Get the number of trains waiting in the station.

    Returns:
        int: The number of trains.)doc")
      .def("nFreeTracks",
           &dsf::mobility::Station::nFreeTracks,
           nb::arg("time"),
           R"doc(Get the number of tracks which are free at a given time.

    Args:
        time (int): The time step.

    Returns:
        int: The number of tracks no departure keeps busy at that time.)doc")
      .def("nextFreeTime",
           &dsf::mobility::Station::nextFreeTime,
           R"doc(Get the first time step at which a track is free.

    Returns:
        int: The time step.)doc")
      .def("congestion",
           &dsf::mobility::Station::congestion,
           R"doc(Get the number of times a train could not depart at its planned time.

    Returns:
        int: The number of postponed departures.)doc");

  // Bind Train class: trains are made by TrainDynamics.addTrain or importTrains
  nb::class_<dsf::mobility::Train>(mobility, "Train")
      .def("id",
           &dsf::mobility::Train::id,
           R"doc(Get the id of the train.

    Returns:
        int: The id, i.e. the number of trains added before it.)doc")
      .def(
          "name",
          [](dsf::mobility::Train const& self) { return self.name(); },
          R"doc(Get the name of the train.

    Returns:
        str: The name.)doc")
      .def("type",
           &dsf::mobility::Train::type,
           R"doc(Get the type of the train, which gives its priority.

    Returns:
        TrainType: The type.)doc")
      .def(
          "stops",
          [](dsf::mobility::Train const& self) {
            std::vector<std::tuple<dsf::Id, std::time_t, std::time_t>> stops;
            for (auto const& stop : self.stops()) {
              stops.emplace_back(stop.stationId, stop.arrival, stop.departure);
            }
            return stops;
          },
          R"doc(Get the timetable of the train.

    Returns:
        list[tuple[int, int, int]]: For each stop, the id of the station and the
          scheduled arrival and departure time steps.)doc")
      .def("stopIndex",
           &dsf::mobility::Train::stopIndex,
           R"doc(Get the index of the stop the train departs next from.

    Returns:
        int: The index of the stop the train waits at or travels to.)doc")
      .def("stationId",
           &dsf::mobility::Train::stationId,
           R"doc(Get the station the train departs next from.

    Returns:
        int: The id of the station the train waits at or travels to.)doc")
      .def("isAtLastStop",
           &dsf::mobility::Train::isAtLastStop,
           R"doc(Check if the train has no more departures.

    Returns:
        bool: True if the train waits at, or travels to, its last stop.)doc")
      .def("departure",
           &dsf::mobility::Train::departure,
           R"doc(Get the planned departure from the station the train departs next from.

    Returns:
        int: The time step, or the largest integer at the last stop.)doc")
      .def(
          "freeTime",
          [](dsf::mobility::Train const& self) { return self.freeTime(); },
          R"doc(Get the time step at which the train reached, or reaches, its current stop.

    Returns:
        int: The time step, 0 at the first stop.)doc")
      .def("duration",
           &dsf::mobility::Train::duration,
           R"doc(Get the scheduled duration of the whole trip.

    Returns:
        int: The time between the first departure and the last arrival.)doc")
      .def("meanArrivalDelay",
           &dsf::mobility::Train::meanArrivalDelay,
           R"doc(Get the mean arrival delay over the stops reached so far.

    Returns:
        float: The mean difference between actual and scheduled arrival.)doc")
      .def("meanDepartureDelay",
           &dsf::mobility::Train::meanDepartureDelay,
           R"doc(Get the mean departure delay over the stops left so far.

    Returns:
        float: The mean difference between actual and scheduled departure.)doc")
      .def("congestion",
           &dsf::mobility::Train::congestion,
           R"doc(Get the number of times the departure of the train has been postponed.

    Returns:
        int: The number of postponements.)doc");

  nb::class_<dsf::Measurement<double>>(m, "Measurement")
      .def(nb::init<double, double, std::size_t>(),
           nb::arg("mean"),
           nb::arg("std"),
           nb::arg("n"),
           R"doc(Create a Measurement object.

    Args:
      mean (float): Sample mean.
      std (float): Sample standard deviation.
      n (int): Number of samples.

    Returns:
      Measurement: Initialized measurement instance.)doc")
      .def_rw("mean",
              &dsf::Measurement<double>::mean,
              R"doc(Mean value of the measurement.

                Type:
                  float)doc")
      .def_rw("std",
              &dsf::Measurement<double>::std,
              R"doc(Standard deviation of the measurement.

          Type:
            float)doc")
      .def_rw("n",
              &dsf::Measurement<double>::n,
              R"doc(Number of samples used to compute the measurement.

          Type:
            int)doc")
      .def_rw("is_valid",
              &dsf::Measurement<double>::is_valid,
              R"doc(Flag indicating whether the measurement is valid.

          Type:
            bool)doc");

  // Bind mobility-related classes to mobility submodule
  nb::class_<dsf::mobility::RoadNetwork>(mobility, "RoadNetwork")
      .def(nb::init<>(),
           R"doc(Create an empty RoadNetwork instance.

      Returns:
          RoadNetwork: New network object.)doc")
      .def("nNodes",
           &dsf::mobility::RoadNetwork::nNodes,
           R"doc(Get the number of nodes in the network.

      Returns:
        int: Count of nodes.)doc")
      .def("nEdges",
           &dsf::mobility::RoadNetwork::nEdges,
           R"doc(Get the number of edges in the network.

      Returns:
        int: Count of edges.)doc")
      .def("nCoils",
           &dsf::mobility::RoadNetwork::nCoils,
           R"doc(Get the number of coils in the network.

      Returns:
        int: Count of coils.)doc")
      .def("nIntersections",
           &dsf::mobility::RoadNetwork::nIntersections,
           R"doc(Get the number of intersections in the network.

      Returns:
        int: Count of intersections.)doc")
      .def("nRoundabouts",
           &dsf::mobility::RoadNetwork::nRoundabouts,
           R"doc(Get the number of roundabouts in the network.

      Returns:
        int: Count of roundabouts.)doc")
      .def("nTrafficLights",
           &dsf::mobility::RoadNetwork::nTrafficLights,
           R"doc(Get the number of traffic lights in the network.

      Returns:
        int: Count of traffic lights.)doc")
      .def(
          "addNode",
          [](dsf::mobility::RoadNetwork& self, dsf::Id id) {
            self.addNode(dsf::mobility::RoadJunction(id));
          },
          nb::arg("id"),
          R"doc(Add a node with the given id to the network.)doc")
      .def(
          "addStreet",
          [](dsf::mobility::RoadNetwork& self,
             dsf::Id id,
             dsf::Id source,
             dsf::Id target,
             double length,
             double maxSpeed,
             int nLanes,
             std::string name) {
            self.addStreet(
                id, std::make_pair(source, target), length, maxSpeed, nLanes, name);
          },
          nb::arg("id"),
          nb::arg("source"),
          nb::arg("target"),
          nb::arg("length"),
          nb::arg("maxSpeed"),
          nb::arg("nLanes") = 1,
          nb::arg("name") = std::string(),
          R"doc(Add a street to the network using simple parameters.
       
       Args:
         id (int): Street identifier.
         source (int): Source node identifier.
         target (int): Target node identifier.
         length (float): Street length.
         maxSpeed (float): Maximum speed on the street.
         nLanes (int): Number of lanes.
         name (str): Street name.

       Returns:
         None)doc")
      .def(
          "node",
          [](dsf::mobility::RoadNetwork& self, dsf::Id nodeId)
              -> dsf::mobility::RoadJunction& { return self.node(nodeId); },
          nb::arg("nodeId"),
          nb::rv_policy::reference_internal,
          R"doc(Get a reference to the node with the given id.

      Args:
        nodeId (int): Node identifier.

      Returns:
        RoadJunction: Reference to the requested junction.)doc")
      .def(
          "edge",
          [](dsf::mobility::RoadNetwork& self, dsf::Id edgeId) -> dsf::mobility::Street& {
            return self.edge(edgeId);
          },
          nb::arg("edgeId"),
          nb::rv_policy::reference_internal,
          R"doc(Get a reference to the edge with the given id.

      Args:
        edgeId (int): Edge identifier.

      Returns:
        Street: Reference to the requested street.)doc")
      .def("capacity",
           &dsf::mobility::RoadNetwork::capacity,
           R"doc(Get the capacity value for the network or a specific resource.

      Returns:
        int: Capacity.)doc")
      .def("adjustNodeCapacities",
           &dsf::mobility::RoadNetwork::adjustNodeCapacities,
           R"doc(Adjust the nodes' capacities to the streets' transport capacities.

      Each street contributes its number of lanes times its transport capacity.
      The node capacity is the sum over the incoming streets (the outgoing ones
      for nodes without incoming streets), rounded up and at least 1. The node
      transport capacity is the sum over the outgoing streets, or 1 if there
      are none.

      Returns:
        None)doc")
      .def("autoInitTrafficLights",
           &dsf::mobility::RoadNetwork::autoInitTrafficLights,
           nb::arg("mainRoadPercentage") = 0.6,
           nb::arg("defaultCycleDuration") = 90,
           R"doc(Auto-initialize traffic lights based on network heuristics.

      Args:
        mainRoadPercentage (float, optional): Fraction used to identify main roads. Default 0.6
        defaultCycleDuration (int, optional): Default cycle duration in ticks. Default 90)doc")
      .def(
          "autoMapStreetLanes",
          &dsf::mobility::RoadNetwork::autoMapStreetLanes,
          R"doc(Auto-map lanes for streets using heuristics based on geometry and attributes.)doc")
      .def(
          "describe",
          [](dsf::mobility::RoadNetwork& self) {
            self.describe();  // Uses default std::cout
          },
          R"doc(Write a textual description of the network to stdout.

      Returns:
        None)doc")
      .def("autoAssignRoadPriorities",
           &dsf::mobility::RoadNetwork::autoAssignRoadPriorities,
           R"doc(Auto-assign priorities to roads based on topology and attributes.)doc")
      .def(
          "importEdges",
          [](dsf::mobility::RoadNetwork& self, const std::string& fileName) {
            self.importEdges(fileName);
          },
          nb::arg("fileName"),
          R"doc(Import edges from a CSV file.

      Args:
        fileName (str): Path to the CSV file.)doc")
      .def(
          "importEdges",
          [](dsf::mobility::RoadNetwork& self,
             std::string const& fileName,
             char const separator) { self.importEdges(fileName, separator); },
          nb::arg("fileName"),
          nb::arg("separator"),
          R"doc(Import edges from a CSV file with a custom separator.

      Args:
        fileName (str): Path to the CSV file.
        separator (str): Field separator character.)doc")
      .def(
          "importEdges",
          [](dsf::mobility::RoadNetwork& self,
             std::string const& fileName,
             bool const bCreateInverse) { self.importEdges(fileName, bCreateInverse); },
          nb::arg("fileName"),
          nb::arg("bCreateInverse"),
          R"doc(Import edges from a CSV file and optionally create inverse edges.

      Args:
        fileName (str): Path to the CSV file.
        bCreateInverse (bool): Create inverse edges when true.)doc")
      .def(
          "importNodeProperties",
          [](dsf::mobility::RoadNetwork& self,
             std::string const& fileName,
             char const separator) { self.importNodeProperties(fileName, separator); },
          nb::arg("fileName"),
          nb::arg("separator") = ';',
          R"doc(Import node properties from a CSV file.

      Args:
        fileName (str): Path to the CSV file.
        separator (str): Field separator character.)doc")
      .def("importTrafficLights",
           &dsf::mobility::RoadNetwork::importTrafficLights,
           nb::arg("fileName"),
           R"doc(Import traffic light configurations from a file.

      Args:
        fileName (str): Path to the configuration file.)doc")
      .def("exportTrafficLights",
           &dsf::mobility::RoadNetwork::exportTrafficLights,
           nb::arg("fileName"),
           R"doc(Export traffic light configurations to a file.

      Args:
        fileName (str): Path to the configuration file.)doc")
      .def(
          "makeRoundabout",
          [](dsf::mobility::RoadNetwork& self, dsf::Id id) -> void {
            self.makeRoundabout(id);
          },
          nb::arg("id"),
          R"doc(Convert the node with the given id into a roundabout.

      Args:
        id (int): Node id to convert.)doc")
      .def(
          "makeTrafficLight",
          [](dsf::mobility::RoadNetwork& self, dsf::Id id) -> void {
            self.makeTrafficLight(id);
          },
          nb::arg("id"),
          R"doc(Create a traffic light at the given node id.

      Args:
        id (int): Node id.)doc")
      .def(
          "makeStation",
          [](dsf::mobility::RoadNetwork& self, dsf::Id id, unsigned int managementTime)
              -> dsf::mobility::Station& { return self.makeStation(id, managementTime); },
          nb::arg("id"),
          nb::arg("managementTime"),
          nb::rv_policy::reference_internal,
          R"doc(Convert the node with the given id into a station.

      Args:
        id (int): Node id to convert.
        managementTime (int): The time a track is busy after a departure.

      Returns:
        Station: Reference to the station, with a track per unit of capacity.)doc")
      .def("importStations",
           &dsf::mobility::RoadNetwork::importStations,
           nb::arg("fileName"),
           nb::arg("separator") = '\t',
           R"doc(Add the stations listed in a file.

      The file has no header and one station per row: name, management time,
      number of tracks. Each station takes the first free id, counting from the
      number of nodes.

      Args:
        fileName (str): Path to the file.
        separator (str, optional): The separator of the file (default is a tab).)doc")
      .def("setStreetStatusById",
           nb::overload_cast<dsf::Id const, dsf::mobility::RoadStatus const>(
               &dsf::mobility::RoadNetwork::setStreetStatusById),
           nb::arg("streetId"),
           nb::arg("status"),
           R"doc(Set the status of a street by id.

      It can be called during a run: agents plan again, from the street they are on, when
      they find their next street closed (also when already queued at its end).

      Args:
        streetId (int): Street identifier.
        status (RoadStatus): New status to set.)doc")
      .def(
          "setStreetStatusById",
          [](dsf::mobility::RoadNetwork& self,
             std::vector<dsf::Id> const& streetIds,
             dsf::mobility::RoadStatus const status) {
            self.setStreetStatusById(std::span<dsf::Id const>{streetIds}, status);
          },
          nb::arg("streetIds"),
          nb::arg("status"),
          R"doc(Set the status of several streets by id.

      It can be called during a run: agents plan again, from the street they are on, when
      they find their next street closed (also when already queued at its end).

      Args:
        streetIds (list[int]): Street identifiers. If one is unknown, no status is changed.
        status (RoadStatus): New status to set.

      Raises:
        IndexError: If a street identifier is not found.)doc")
      .def("setStreetStatusByName",
           &dsf::mobility::RoadNetwork::setStreetStatusByName,
           nb::arg("name"),
           nb::arg("status"),
           R"doc(Set the status of a street by name.

      Args:
        name (str): Street name.
        status (RoadStatus): New status to set.)doc")
      .def("changeStreetNLanesById",
           &dsf::mobility::RoadNetwork::changeStreetNLanesById,
           nb::arg("streetId"),
           nb::arg("nLanes"),
           nb::arg("speedFactor") = std::nullopt,
           R"doc(Change the number of lanes for a street by id.

      Args:
        streetId (int): Street identifier.
        nLanes (int): New number of lanes.
        speedFactor (float | None): Optional speed factor.)doc")
      .def("changeStreetNLanesByName",
           &dsf::mobility::RoadNetwork::changeStreetNLanesByName,
           nb::arg("name"),
           nb::arg("nLanes"),
           nb::arg("speedFactor") = std::nullopt,
           R"doc(Change the number of lanes for a street by name.

      Args:
        name (str): Street name.
        nLanes (int): New number of lanes.
        speedFactor (float | None): Optional speed factor.)doc")
      .def("changeStreetCapacityById",
           &dsf::mobility::RoadNetwork::changeStreetCapacityById,
           nb::arg("streetId"),
           nb::arg("factor"),
           R"doc(Change street capacity by id.

      Args:
        streetId (int): Street identifier.
        factor (float): Multiplicative capacity factor.)doc")
      .def("changeStreetCapacityByName",
           &dsf::mobility::RoadNetwork::changeStreetCapacityByName,
           nb::arg("name"),
           nb::arg("factor"),
           R"doc(Change street capacity by name.

      Args:
        name (str): Street name.
        factor (float): Multiplicative capacity factor.)doc")
      .def("addCoil",
           &dsf::mobility::RoadNetwork::addCoil,
           nb::arg("streetId"),
           nb::arg("name") = std::string(),
           R"doc(Add a coil sensor to a street.

      Args:
        streetId (int): Street identifier.
        name (str): Optional name for the coil.)doc")
      .def(
          "computeBetweennessCentralities",
          [](dsf::mobility::RoadNetwork& self, std::string_view weight) {
            self.computeBetweennessCentralities(
                dsf::mobility::Router::edgeWeightFunction(weight));
          },
          nb::arg("weight") = "traveltime",
          R"doc(Compute betweenness centralities for nodes in the network.

      Args:
        weight (str): The edge cost: 'traveltime' (default), 'length', 'uniform',
          'datt' (detour-avoiding travel time: traveltime + 0.1 s/m * length) or the name of a numeric custom
          attribute.)doc")
      .def(
          "computeEdgeBetweennessCentralities",
          [](dsf::mobility::RoadNetwork& self, std::string_view weight) {
            self.computeEdgeBetweennessCentralities(
                dsf::mobility::Router::edgeWeightFunction(weight));
          },
          nb::arg("weight") = "traveltime",
          R"doc(Compute betweenness centralities for edges in the network.

      Args:
        weight (str): The edge cost (see computeBetweennessCentralities).)doc")
      .def(
          "computeEdgeKBetweennessCentralities",
          [](dsf::mobility::RoadNetwork& self, std::size_t k, std::string_view weight) {
            self.computeEdgeKBetweennessCentralities(
                dsf::mobility::Router::edgeWeightFunction(weight), k);
          },
          nb::arg("k"),
          nb::arg("weight") = "traveltime",
          R"doc(Compute k-edge betweenness centralities.

      Args:
        k (int): Parameter controlling the computation.
        weight (str): The edge cost (see computeBetweennessCentralities).)doc")
      .def(
          "nodeBetweennessCentralities",
          [](const dsf::mobility::RoadNetwork& self) {
            std::unordered_map<dsf::Id, std::optional<double>> result;
            for (auto const& [nodeId, pNode] : self.nodes()) {
              result[nodeId] =
                  pNode->template getAttribute<double>("betweennessCentrality");
            }
            return result;
          },
          "Get the betweenness centrality values for all nodes.\n\n"
          "Returns:\n"
          "    dict[int, float | None]: A dictionary mapping node id to its "
          "betweenness centrality value (None if not computed).")
      .def(
          "edgeBetweennessCentralities",
          [](const dsf::mobility::RoadNetwork& self) {
            std::unordered_map<dsf::Id, std::optional<double>> result;
            for (auto const& [edgeId, pEdge] : self.edges()) {
              result[edgeId] =
                  pEdge->template getAttribute<double>("betweennessCentrality");
            }
            return result;
          },
          "Get the betweenness centrality values for all edges.\n\n"
          "Returns:\n"
          "    dict[int, float | None]: A dictionary mapping edge id to its "
          "betweenness centrality value (None if not computed).")
      .def(
          "exportCSV",
          [](const dsf::mobility::RoadNetwork& self, const std::string& outputDir) {
            self.exportCSV(outputDir);
          },
          nb::arg("outputDir"),
          R"doc(Export network data to CSV files in the given directory.

      Args:
        outputDir (str): Destination directory path.)doc");

  nb::class_<dsf::mobility::Router>(
      mobility,
      "Router",
      R"doc(Plans the agents' routes, with A* or Dijkstra on the streets (the dual graph).

    It cannot be created from Python: get the router of a dynamics with Dynamics.router().
    It is a read-only view, valid as long as the dynamics: configure it through the
    dynamics (setEdgeWeight, setPathRandomness, setRouteAlgorithm), which rebuilds it
    whenever the network changes.

    Agent keys identify the noise of an agent on the street costs (see
    Dynamics.setPathRandomness): any integer is a valid key, and different keys behave as
    different agents.)doc")
      .def("route",
           &dsf::mobility::Router::route,
           nb::arg("fromStreetId"),
           nb::arg("goalStreetId"),
           nb::arg("weights") = dsf::mobility::RouteWeights::FREE_FLOW,
           nb::arg("agentKey") = 0,
           R"doc(Plan a route from a street to the end of a street.

    Args:
      fromStreetId (int): The street the route starts with: its own cost is not counted.
      goalStreetId (int): The street to reach and travel: its cost is counted.
      weights (RouteWeights): FREE_FLOW (default) plans on the free-flow travel times, as
        non-intelligent agents do; CURRENT on the weight of setEdgeWeight, as of the last
        snapshot, as intelligent agents do.
      agentKey (int): The key of the agent, for its noise (default 0).

    Returns:
      list[int]: The street ids, from fromStreetId to goalStreetId, empty if goalStreetId
        cannot be reached, [fromStreetId] if the two are the same.

    Raises:
      IndexError: If a street is not in the routing graph.)doc")
      .def("routeFromNode",
           &dsf::mobility::Router::routeFromNode,
           nb::arg("fromNodeId"),
           nb::arg("goalStreetId"),
           nb::arg("weights") = dsf::mobility::RouteWeights::FREE_FLOW,
           nb::arg("agentKey") = 0,
           R"doc(Plan a route from a node to the end of a street.

    Args:
      fromNodeId (int): The node the route starts from: the cost of the first street counts.
      goalStreetId (int): The street to reach and travel: its cost is counted.
      weights (RouteWeights): The street costs to plan on (see route).
      agentKey (int): The key of the agent, for its noise (default 0).

    Returns:
      list[int]: The street ids, from an outgoing street of fromNodeId to goalStreetId,
        empty if goalStreetId cannot be reached.

    Raises:
      IndexError: If the node or the street is not in the routing graph.)doc")
      .def(
          "routeCost",
          [](dsf::mobility::Router const& self,
             std::vector<dsf::Id> const& route,
             dsf::mobility::RouteWeights weights,
             std::uint64_t agentKey) { return self.routeCost(route, weights, agentKey); },
          nb::arg("route"),
          nb::arg("weights") = dsf::mobility::RouteWeights::FREE_FLOW,
          nb::arg("agentKey") = 0,
          R"doc(Get the cost of a route, as the agent perceives it.

    Args:
      route (list[int]): The street ids of the route.
      weights (RouteWeights): The street costs to use (see route).
      agentKey (int): The key of the agent, for its noise (default 0). Set the path
        randomness to 0 to get the true cost.

    Returns:
      float: The sum of the costs of the streets of the route, but the first.

    Raises:
      IndexError: If a street is not in the routing graph.)doc")
      .def("isTurnAllowed",
           &dsf::mobility::Router::isTurnAllowed,
           nb::arg("fromStreetId"),
           nb::arg("toStreetId"),
           R"doc(Check whether the routing graph allows a turn.

    Args:
      fromStreetId (int): The street the agent is on.
      toStreetId (int): The street the agent would take next.

    Returns:
      bool: True if toStreetId is open and the turn is allowed, False otherwise or if a
        street is unknown.)doc")
      .def_static("noise",
                  &dsf::mobility::Router::noise,
                  nb::arg("agentKey"),
                  nb::arg("streetId"),
                  nb::arg("sigma"),
                  R"doc(Get the noise an agent perceives on a street cost.

    Args:
      agentKey (int): The key of the agent.
      streetId (int): The street id.
      sigma (float): The spread of the noise.

    Returns:
      float: exp(sigma * Z - sigma^2 / 2), with Z standard normal hashed from the key and
        the street (so the same at every call) and clamped to [-3, 3]; 1 if sigma is 0.)doc")
      .def("pathRandomness",
           &dsf::mobility::Router::pathRandomness,
           R"doc(Get the path randomness, i.e. the sigma of the noise.

    Returns:
      float: The sigma (see Dynamics.setPathRandomness).)doc")
      .def("distanceCost",
           &dsf::mobility::Router::distanceCost,
           R"doc(Get the cost of a metre of the 'datt' weight.

    Returns:
      float: The distance cost, in s/m (see Dynamics.setEdgeWeight).)doc")
      .def(
          "algorithm",
          [](dsf::mobility::Router const& self) { return self.algorithm(); },
          R"doc(Get the search algorithm.

    Returns:
      RouteAlgorithm: ASTAR or DIJKSTRA.)doc")
      .def("hasHeuristic",
           &dsf::mobility::Router::hasHeuristic,
           R"doc(Check whether A* has a heuristic, i.e. every node has coordinates.

    Returns:
      bool: True if A* uses the straight-line distance, False if it is Dijkstra's.)doc")
      .def("isBuilt",
           &dsf::mobility::Router::isBuilt,
           R"doc(Check whether the router has been built.

    Returns:
      bool: True if it has.)doc")
      .def("nEdges",
           &dsf::mobility::Router::nEdges,
           R"doc(Get the number of streets of the routing graph.

    Returns:
      int: The number of streets.)doc");

  nb::class_<dsf::mobility::FirstOrderDynamics>(mobility, "Dynamics")
      .def(nb::init<dsf::mobility::RoadNetwork&&,
                    std::optional<unsigned int>,
                    dsf::mobility::DynamicsMode>(),
           nb::arg("graph"),
           nb::arg("seed") = std::nullopt,
           nb::arg("mode") = dsf::mobility::DynamicsMode::EDGES,
           R"doc(Create a FirstOrderDynamics instance.

    Args:
      graph (RoadNetwork): The road network.
      seed (int, optional): Seed of the random number generator.
      mode (DynamicsMode, optional): How origin, destination and OD ids are
        interpreted: EDGES (street ids, default) or NODES (node ids).)doc")
      .def("setMode",
           &dsf::mobility::FirstOrderDynamics::setMode,
           nb::arg("mode"),
           R"doc(Set how origin, destination and OD ids are interpreted.

    In EDGES mode an agent starts from the source node of its origin street and
    travels it; it also travels its destination street, and arrives, and is
    removed, at its end, without queueing there.

    In NODES mode each node id is spread over the node's outgoing streets for an
    origin, and over its ingoing streets for a destination, with its weight split
    evenly among them: agents start from the node and arrive when they reach it.
    Nodes without such streets are skipped.

    Args:
      mode (DynamicsMode): EDGES (street ids) or NODES (node ids).

    Raises:
      RuntimeError: If origins, destinations or OD pairs are already set.

    Returns:
      None)doc")
      .def("mode",
           &dsf::mobility::FirstOrderDynamics::mode,
           R"doc(Get how origin, destination and OD ids are interpreted.

    Returns:
      DynamicsMode: The mode.)doc")
      .def("setSeed",
           &dsf::mobility::FirstOrderDynamics::setSeed,
           nb::arg("seed"),
           R"doc(Set the seed value for the random number generator.

      Args:
          seed (int): The seed value for the random number generator.

      Returns:
          None)doc")
      .def(
          "setSpeedFunction",
          [](dsf::mobility::FirstOrderDynamics& self,
             dsf::SpeedFunction speedFunction,
             nb::object arg) {
            switch (speedFunction) {
              case dsf::SpeedFunction::LINEAR:
                self.setSpeedFunction(dsf::SpeedFunction::LINEAR, nb::cast<double>(arg));
                break;
              case dsf::SpeedFunction::CONSTANT:
                if (!arg.is_none()) {
                  throw std::invalid_argument(
                      "Constant speed function requires no arguments");
                }
                self.setSpeedFunction(dsf::SpeedFunction::CONSTANT);
                break;
              case dsf::SpeedFunction::CUSTOM: {
                auto* func_ptr = reinterpret_cast<double (*)(double, double)>(
                    nb::cast<uintptr_t>(arg));
                self.setSpeedFunction(
                    dsf::SpeedFunction::CUSTOM,
                    [func_ptr](dsf::mobility::Street const& street) -> double {
                      return func_ptr(street.maxSpeed(), street.movingDensity<true>());
                    });
                break;
              }
              default:
                throw std::invalid_argument("Invalid speed function type");
            }
          },
          nb::arg("speedFunction"),
          nb::arg("arg") = nb::none(),
          R"doc(Set the speed function for agents.

      Args:
          speedFunction (SpeedFunction): The speed function type (LINEAR, CONSTANT or CUSTOM)
          arg: For LINEAR, a float alpha in [0., 1.): speed = max_speed * (1 - alpha * moving density). For CUSTOM, an integer address (uintptr_t) of a C function with signature double(double max_speed, double density), called with the moving density. For CONSTANT, it must be omitted. The moving density is the number of agents travelling the street, excluding the queued ones, over its capacity.)doc")
      .def("setConcurrency",
           &dsf::mobility::FirstOrderDynamics::setConcurrency,
           nb::arg("concurrency"),
           R"doc(Set the concurrency level used by the simulation.

      Args:
        concurrency (int): Number of concurrent workers or threads.

      Returns:
        None)doc")
      .def("setForcePriorities",
           &dsf::mobility::FirstOrderDynamics::setForcePriorities,
           nb::arg("forcePriorities"),
           R"doc(Enable or disable force-based route priorities.

      Args:
        forcePriorities (bool): Whether to force priority handling.

      Returns:
        None)doc")
      .def("setAllowRandomUTurns",
           &dsf::mobility::FirstOrderDynamics::setAllowRandomUTurns,
           nb::arg("allow"),
           R"doc(Let random agents take the U-turns of their transition-matrix row.

      Set it before the transition matrix: by default, U-turn entries are kept as normal entries;
      with False, they are redistributed over the row like forbidden turns. Streets without a
      matrix row keep the uniform behaviour, which never takes a U-turn. In a JSON config:
      dynamics.allow_uturns.

      Args:
        allow (bool): Whether random agents follow the matrix's U-turn entries (default True).

      Returns:
        None)doc")
      .def("allowRandomUTurns",
           &dsf::mobility::FirstOrderDynamics::allowRandomUTurns,
           R"doc(Whether random agents take the U-turns of their transition-matrix row.

      Returns:
        bool)doc")
      .def(
          "setDataUpdatePeriod",
          [](dsf::mobility::FirstOrderDynamics& self, int dataUpdatePeriod) {
            self.setDataUpdatePeriod(static_cast<dsf::Delay>(dataUpdatePeriod));
          },
          nb::arg("dataUpdatePeriod"),
          R"doc(Set the interval between data updates.

      Args:
          dataUpdatePeriod (int): Update period in simulation time units.

      Returns:
          None)doc")
      .def("setMeanTravelDistance",
           &dsf::mobility::FirstOrderDynamics::setMeanTravelDistance,
           nb::arg("meanDistance"),
           R"doc(Set the target mean travel distance.

      Args:
          meanDistance (float): Mean travel distance.

      Returns:
          None)doc")
      .def(
          "setMeanTravelTime",
          [](dsf::mobility::FirstOrderDynamics& self, uint64_t meanTravelTime) {
            self.setMeanTravelTime(static_cast<std::time_t>(meanTravelTime));
          },
          nb::arg("meanTravelTime"),
          R"doc(Set the target mean travel time.

      Args:
          meanTravelTime (int): Mean travel time in seconds.

      Returns:
          None)doc")
      .def("setIntelligentAgentsFraction",
           &dsf::mobility::FirstOrderDynamics::setIntelligentAgentsFraction,
           nb::arg("intelligentFraction"),
           R"doc(Set the fraction of intelligent agents. Default is 0.

      Every agent plans its route when it departs (see setRouteAlgorithm): intelligent
      agents on the current traffic, i.e. the street costs of setEdgeWeight, the
      others on the free-flow travel times. Routes are planned again only when an agent
      meets a closed street.

      Args:
        intelligentFraction (float): Fraction in the range [0, 1].

      Returns:
        None)doc")
      .def(
          "intelligentAgentsFraction",
          &dsf::mobility::FirstOrderDynamics::intelligentAgentsFraction,
          R"doc(Get the fraction of intelligent agents, i.e. planning on the current traffic.

      Returns:
        float: The fraction in the range [0, 1].)doc")
      .def("killStagnantAgents",
           &dsf::mobility::FirstOrderDynamics::killStagnantAgents,
           nb::arg("timeToleranceFactor") = 3.,
           R"doc(Enable or configure removal of stagnant agents.

    Args:
      timeToleranceFactor (float, optional): Multiplier used to detect stagnation.

    Returns:
      None)doc")
      .def(
          "setDestinations",
          [](dsf::mobility::FirstOrderDynamics& self,
             const std::vector<dsf::Id>& destinations) {
            self.setDestinations(destinations);
          },
          nb::arg("destinations"),
          R"doc(Set the destinations using a list of ids, with uniform weights.

Args:
    destinations (Sequence[int]): Destination ids, interpreted according to mode().

Returns:
    None)doc")
      .def(
          "setOrigins",
          [](dsf::mobility::FirstOrderDynamics& self,
             const std::unordered_map<dsf::Id, double>& origins) {
            self.setOrigins(origins);
          },
          nb::arg("origins") = std::unordered_map<dsf::Id, double>(),
          R"doc(Set weighted origins from a mapping of ids to weights.

Args:
    origins (Mapping[int, float], optional): Origins and weights, ids being
        interpreted according to mode(). If empty, all streets are used.

Returns:
    None)doc")
      .def(
          "setOrigins",
          [](dsf::mobility::FirstOrderDynamics& self, nb::ndarray<dsf::Id> origins) {
            auto* ptr = static_cast<dsf::Id*>(origins.data());
            std::unordered_map<dsf::Id, double> weights;
            for (size_t i = 0; i < origins.size(); ++i) {
              weights[ptr[i]] = 1.0;
            }
            self.setOrigins(weights);
          },
          nb::arg("origins"),
          R"doc(Set origins from a numpy array of ids, with uniform weights.

Args:
    origins (array[int]): Ids to use as origins, interpreted according to mode().

Returns:
    None)doc")
      .def(
          "setDestinations",
          [](dsf::mobility::FirstOrderDynamics& self, nb::ndarray<dsf::Id> destinations) {
            auto* ptr = static_cast<dsf::Id*>(destinations.data());
            std::vector<dsf::Id> ids(ptr, ptr + destinations.size());
            self.setDestinations(ids);
          },
          nb::arg("destinations"),
          R"doc(Set destinations from a numpy array of ids, with uniform weights.

Args:
    destinations (array[int]): Ids to use as destinations, interpreted according
        to mode().

Returns:
    None)doc")
      .def(
          "setDestinations",
          [](dsf::mobility::FirstOrderDynamics& self,
             const std::unordered_map<dsf::Id, double>& destinations) {
            self.setDestinations(destinations);
          },
          nb::arg("destinations"),
          R"doc(Set weighted destination from a mapping of ids to weights.

      Args:
        destinations (Mapping[int, float]): Destinations and weights, ids being
          interpreted according to mode().

      Returns:
        None)doc")
      .def(
          "setODs",
          [](dsf::mobility::FirstOrderDynamics& self,
             std::vector<std::tuple<dsf::Id, dsf::Id, double>> const& ods) {
            std::vector<dsf::mobility::ODEntry> entries;
            entries.reserve(ods.size());
            for (auto const& [origin, destination, weight] : ods) {
              entries.push_back({origin, destination, weight});
            }
            self.setODs(entries);
          },
          nb::arg("ods"),
          R"doc(Set origin-destination pairs for the simulation.

    Args:
      ods (Sequence[tuple[int, int, float]]): (origin id, destination id, weight)
        triples, ids being interpreted according to mode().

    Returns:
      None)doc")
      .def(
          "importODsFromCSV",
          [](dsf::mobility::FirstOrderDynamics& self,
             const std::string& fileName,
             const char separator = ';') { self.importODsFromCSV(fileName, separator); },
          nb::arg("fileName"),
          nb::arg("separator") = ';',
          R"doc(Import origin-destination pairs from a CSV file.

Supported CSV formats:
1. RANDOM_ODS: columns (id, type, weight) where type is 'O' (origin) or 'D'
   (destination), or (id, o_prob, d_prob)
2. ODS: columns (origin_id, destination_id, weight) for explicit OD pairs
3. CONDITIONAL_RANDOM_ODS: columns (origin_id, weight, destinations) where
   destinations is a comma-separated list of destination_id:weight pairs

Ids are interpreted according to mode().

Args:
    fileName (str): Path to the CSV file.
    separator (str): CSV delimiter character (default is ';').

Returns:
    None)doc")
      .def(
          "setTransitionMatrix",
          [](dsf::mobility::FirstOrderDynamics& self,
             std::unordered_map<dsf::Id, std::unordered_map<dsf::Id, double>> const&
                 transitionMatrix) { self.setTransitionMatrix(transitionMatrix); },
          nb::arg("transitionMatrix"),
          R"doc(Set the transition matrix used to route random agents.

The outer key is the current street id, the inner keys are the candidate next street
ids and the values are the corresponding probabilities. The probabilities of each row
must sum up to at most 1: the missing mass is the probability that the agent ends its
trip at that junction. Streets which are not a key of the matrix keep the default
uniform behaviour.

Args:
    transitionMatrix (Mapping[int, Mapping[int, float]]): The transition matrix.

Raises:
    ValueError: If a probability is negative or if a row sums up to more than 1.

Returns:
    None)doc")
      .def(
          "importTransitionMatrixFromJSON",
          [](dsf::mobility::FirstOrderDynamics& self, const std::string& fileName) {
            self.importTransitionMatrixFromJSON(fileName);
          },
          nb::arg("fileName"),
          R"doc(Import the transition matrix used to route random agents from a JSON file.

The file must contain an object whose keys are the current street ids and whose values
are objects mapping the candidate next street ids to their probabilities, e.g.
``{"1042": {"1043": 0.6, "1055": 0.2 }}``. Rows are not required to sum to 1: the probability of ending the trip is always inferred as
one minus the sum of the other probabilities.

Args:
    fileName (str): Path to the JSON file.

Raises:
    RuntimeError: If the file cannot be parsed or has an invalid structure.
    ValueError: If a key is not a valid street id, if a probability is negative or if a
        row sums up to more than 1.

Returns:
    None)doc")
      .def(
          "transitionMatrix",
          [](dsf::mobility::FirstOrderDynamics const& self) {
            return self.transitionMatrix();
          },
          R"doc(Get the transition matrix used to route random agents.

Returns:
    Mapping[int, Mapping[int, float]]: The transition matrix, empty if none was set.)doc")
      .def("initTurnCounts",
           &dsf::mobility::FirstOrderDynamics::initTurnCounts,
           R"doc(Initialize turn count tracking data structures.

    Returns:
      None)doc")
      .def(
          "destinationStreets",
          [](const dsf::mobility::FirstOrderDynamics& self) {
            return self.destinationStreets();
          },
          R"doc(Get the destination streets of the origins, destinations and OD pairs.

    Returns:
      set[int]: The destination street ids (whatever mode()).)doc")
      .def("setEdgeWeight",
           &dsf::mobility::FirstOrderDynamics::setEdgeWeight,
           nb::arg("weight"),
           nb::arg("distanceCost") = 0.1,
           R"doc(Set the street costs intelligent agents plan their routes on.

    Args:
      weight (str): 'traveltime' (default) is the estimated travel time plus the time
        needed to clear the exit queues (mean lane queue / min(1, transport capacity)),
        'length' the street length, 'uniform' 1 for every street; 'datt' (detour-avoiding
        travel time) is 'traveltime' plus k * length, with k = distanceCost, for every
        agent, free-flow ones included; any other value is the name of a numeric custom
        attribute.
      distanceCost (float): The k of 'datt', in s/m. 0.1 makes a metre cost as much as
        driving it at 36 km/h; values between 0.05 and 0.2 are sensible in a city.

    Returns:
      None)doc")
      .def("setPathRandomness",
           &dsf::mobility::FirstOrderDynamics::setPathRandomness,
           nb::arg("sigma"),
           R"doc(Set the path randomness.

    Each agent perceives each street cost multiplied by its own log-normal noise of mean 1,
    exp(sigma * Z - sigma^2 / 2) with Z standard normal (clamped to [-3, 3]), as in
    MATSim's routing randomness. The noise depends only on the agent and the street, so it
    is the same at every re-plan: agents with the same trip spread over more routes,
    whatever the weight (see setEdgeWeight).

    Args:
      sigma (float): The spread of the noise, 0 (default) to plan without noise. Values
        between 0.1 and 0.5 are sensible.

    Returns:
      None)doc")
      .def("setRouteAlgorithm",
           &dsf::mobility::FirstOrderDynamics::setRouteAlgorithm,
           nb::arg("algorithm"),
           R"doc(Set the algorithm the routes are planned with.

    Args:
      algorithm (RouteAlgorithm): ASTAR (default) or DIJKSTRA.

    Returns:
      None)doc")
      .def("addAgentsUniformly",
           &dsf::mobility::FirstOrderDynamics::addAgentsUniformly,
           nb::arg("nAgents"),
           nb::arg("destinationId") = std::nullopt,
           R"doc(Add agents uniformly on the streets of the network.

    Args:
      nAgents (int): Number of agents to add.
      destinationId (int | None, optional): The agents' destination street. If None,
        each agent gets a random one of destinationStreets().

    Returns:
      None)doc")
      .def(
          "addAgents",
          [](dsf::mobility::FirstOrderDynamics& self,
             std::size_t nAgents,
             dsf::mobility::AgentInsertionMethod insertionMethod) {
            self.addAgents(nAgents, insertionMethod);
          },
          nb::arg("nAgents"),
          nb::arg("insertionMethod"),
          R"doc(Add agents using the requested insertion method.

      Args:
        nAgents (int): Number of agents to add.
        insertionMethod (AgentInsertionMethod): Insertion policy.

      Returns:
        None)doc")
      .def(
          "evolve",
          [](dsf::mobility::FirstOrderDynamics& self) { self.evolve(); },
          R"doc(Advance the simulation by one time step.

      Returns:
        None)doc")
      .def("optimizeTrafficLights",
           &dsf::mobility::FirstOrderDynamics::optimizeTrafficLights,
           nb::arg("optimizationType") = dsf::TrafficLightOptimization::DOUBLE_TAIL,
           nb::arg("logFile") = "",
           nb::arg("threshold") = 0.,
           nb::arg("ratio") = 1.3,
           R"doc(Optimize traffic light timing for the current network.

Args:
    optimizationType (TrafficLightOptimization, optional): Optimization mode.
    logFile (str, optional): Optional log file path.
    threshold (float, optional): Threshold used by the optimizer.
    ratio (float, optional): Optimization ratio parameter.

Returns:
    None)doc")
      .def(
          "graph",
          [](dsf::mobility::FirstOrderDynamics& self) -> dsf::mobility::RoadNetwork& {
            return self.graph();
          },
          nb::rv_policy::reference_internal,
          R"doc(Get the underlying road network.

      Returns:
        RoadNetwork: Reference to the simulation graph.)doc")
      .def(
          "router",
          [](dsf::mobility::FirstOrderDynamics& self) -> dsf::mobility::Router const& {
            return self.router();
          },
          nb::rv_policy::reference_internal,
          R"doc(Get the router which plans the agents' routes.

      It is first rebuilt if the network has changed. The returned router stays valid as
      long as the dynamics and follows its later settings.

      Returns:
        Router: Reference to the router of the dynamics.)doc")
      .def("nAgents",
           &dsf::mobility::FirstOrderDynamics::nAgents,
           R"doc(Get the current number of agents in the simulation.

    Returns:
      int: Number of active agents.)doc")
      .def("meanTravelTime",
           &dsf::mobility::FirstOrderDynamics::meanTravelTime,
           nb::arg("clearData") = false,
           R"doc(Compute the mean travel time of agents.

        Args:
            clearData (bool, optional): Clear accumulated statistics after reading.

        Returns:
            float: Mean travel time.)doc")
      .def("meanTravelDistance",
           &dsf::mobility::FirstOrderDynamics::meanTravelDistance,
           nb::arg("clearData") = false,
           R"doc(Compute the mean travel distance of agents.

        Args:
            clearData (bool, optional): Clear accumulated statistics after reading.

        Returns:
            float: Mean travel distance.)doc")
      .def("meanTravelSpeed",
           &dsf::mobility::FirstOrderDynamics::meanTravelSpeed,
           nb::arg("clearData") = false,
           R"doc(Compute the mean travel speed of agents.

        Args:
            clearData (bool, optional): Clear accumulated statistics after reading.

        Returns:
            float: Mean travel speed.)doc")
      .def(
          "turnCounts",
          [](const dsf::mobility::FirstOrderDynamics& self) {
            nb::dict py_result;
            for (const auto& [from_id, inner_map] : self.turnCounts()) {
              nb::dict py_inner;
              for (const auto& [to_id, count] : inner_map) {
                py_inner[nb::cast(to_id)] = nb::cast(count);
              }
              py_result[nb::cast(from_id)] = py_inner;
            }
            return py_result;
          },
          R"doc(Get the turn counts grouped by origin and destination.

      Returns:
        dict[int, dict[int, int]]: Nested mapping of turn counts.)doc")
      .def(
          "normalizedTurnCounts",
          [](const dsf::mobility::FirstOrderDynamics& self) {
            nb::dict py_result;
            for (const auto& [from_id, inner_map] : self.normalizedTurnCounts()) {
              nb::dict py_inner;
              for (const auto& [to_id, count] : inner_map) {
                py_inner[nb::cast(to_id)] = nb::cast(count);
              }
              py_result[nb::cast(from_id)] = py_inner;
            }
            return py_result;
          },
          R"doc(Get normalized turn counts grouped by origin and destination.

      Returns:
          dict[int, dict[int, float]]: Nested mapping of normalized counts.)doc")
      .def(
          "originCounts",
          [](dsf::mobility::FirstOrderDynamics& self, bool reset) {
            nb::dict py_result;
            for (const auto& [id, count] : self.originCounts(reset)) {
              py_result[nb::cast(id)] = nb::cast(count);
            }
            return py_result;
          },
          nb::arg("reset") = true,
          R"doc(Get the number of origin events per origin.

      Args:
        reset (bool, optional): Reset counters after reading.

      Returns:
        dict[int, int]: Mapping of origin id (street id in EDGES mode, node id in
          NODES mode) to origin count.)doc")
      .def(
          "destinationCounts",
          [](dsf::mobility::FirstOrderDynamics& self, bool reset) {
            nb::dict py_result;
            for (const auto& [id, count] : self.destinationCounts(reset)) {
              py_result[nb::cast(id)] = nb::cast(count);
            }
            return py_result;
          },
          nb::arg("reset") = true,
          R"doc(Get the number of destination events per destination.

      Args:
          reset (bool, optional): Reset counters after reading.

      Returns:
          dict[int, int]: Mapping of destination id (street id in EDGES mode, node id
            in NODES mode) to destination count.)doc")
      .def(
          "summary",
          [](dsf::mobility::FirstOrderDynamics& self) {
            self.summary();  // Uses default std::cout
          },
          R"doc(Print a summary of the current simulation state.

      Returns:
        None)doc");

  // Bind TrainDynamics class to mobility submodule
  nb::class_<dsf::mobility::TrainDynamics>(mobility, "TrainDynamics")
      .def(nb::init<dsf::mobility::RoadNetwork&&, std::optional<unsigned int>>(),
           nb::arg("graph"),
           nb::arg("seed") = std::nullopt,
           R"doc(Create a TrainDynamics instance.

    Trains follow their timetables between the stations of the network. A station
    has as many tracks as its capacity, and a departure keeps a track busy for the
    station's management time. Trains depart in order of priority: the highest
    type first, then the one that headed for the station first.

    Args:
      graph (RoadNetwork): The network. Trains stop at its stations, which must
        not be added nor replaced afterwards.
      seed (int, optional): Seed of the travel time noise.)doc")
      .def("setConcurrency",
           &dsf::mobility::TrainDynamics::setConcurrency,
           nb::arg("concurrency"),
           R"doc(Set the number of threads used by the simulation.

      The results do not depend on it.

      Args:
        concurrency (int): Number of threads.)doc")
      .def("setTravelTimeNoise",
           &dsf::mobility::TrainDynamics::setTravelTimeNoise,
           nb::arg("location"),
           nb::arg("rate"),
           nb::arg("asymmetry"),
           R"doc(Set the distribution of the travel time noise.

      A travel time is the scheduled one multiplied by 1 + x, with x drawn from an
      asymmetric Laplace distribution. The defaults are location 0.0291, rate 8.14
      and asymmetry 0.869.

      Args:
        location (float): The location of the distribution.
        rate (float): The rate of the distribution. An infinite rate gives no
          fluctuation.
        asymmetry (float): The asymmetry of the distribution.

      Raises:
        ValueError: If the rate or the asymmetry is not positive.)doc")
      .def("setPriorityLossDelay",
           &dsf::mobility::TrainDynamics::setPriorityLossDelay,
           nb::arg("delay"),
           R"doc(Make the fastest trains lose their priority when they are late.

      By default no train loses its priority.

      Args:
        delay (int): The arrival delay at a stop above which a train of a type
          above TrainType.IC becomes a TrainType.IC.)doc")
      .def(
          "addTrain",
          [](dsf::mobility::TrainDynamics& self,
             std::string name,
             dsf::train_t type,
             std::vector<std::tuple<dsf::Id, std::time_t, std::time_t>> const& stops) {
            std::vector<dsf::mobility::TrainStop> trainStops;
            trainStops.reserve(stops.size());
            for (auto const& [stationId, arrival, departure] : stops) {
              trainStops.push_back({stationId, arrival, departure});
            }
            self.addTrain(std::move(name), type, std::move(trainStops));
          },
          nb::arg("name"),
          nb::arg("type"),
          nb::arg("stops"),
          R"doc(Add a train, waiting at its first stop.

      Args:
        name (str): The name of the train.
        type (TrainType): The type of the train.
        stops (list[tuple[int, int, int]]): The timetable, in travel order: for
          each stop, the id of the station and the scheduled arrival and
          departure time steps. The first arrival and the last departure are
          not used.

      Raises:
        ValueError: If the timetable has less than two stops, a stop is not a
          station, there is no street between two consecutive stops, or the
          first departure is in the past.)doc")
      .def("importTrains",
           &dsf::mobility::TrainDynamics::importTrains,
           nb::arg("fileName"),
           nb::arg("types") = std::unordered_map<std::string, dsf::train_t>{},
           R"doc(Import the trains from a CSV file.

      The file has no header and one train per row: name, class, list of the names
      of the stations, list of the departure times, list of the arrival times, e.g.
      ``1,Regionale,"['A', 'B']","[10, 99]","[0, 30]"``. Stations are matched by
      name, and a street is added between two consecutive stops when there is none.

      Args:
        fileName (str): Path to the file.
        types (dict[str, TrainType], optional): The type of each train class. By
          default Autobus, SFM, Regionale, RV, IC, ICN, Frecciabianca,
          Frecciaargento, Frecciarossa, EC and ES are known.

      Raises:
        ValueError: If the file does not exist, or it has an unknown station or
          train class.)doc")
      .def("evolve",
           &dsf::mobility::TrainDynamics::evolve,
           R"doc(Advance the simulation by one time step.)doc")
      .def(
          "time_step",
          [](dsf::mobility::TrainDynamics const& self) { return self.time_step(); },
          R"doc(Get the current time step.

      Returns:
        int: The number of time steps evolved so far.)doc")
      .def("nTrains",
           &dsf::mobility::TrainDynamics::nTrains,
           R"doc(Get the number of trains which have not reached their last stop yet.

      Returns:
        int: The number of trains in the network.)doc")
      .def("nArrivedTrains",
           &dsf::mobility::TrainDynamics::nArrivedTrains,
           R"doc(Get the number of trains which have reached their last stop.

      Returns:
        int: The number of arrived trains.)doc")
      .def("trains",
           &dsf::mobility::TrainDynamics::trains,
           nb::rv_policy::reference_internal,
           R"doc(Get all the trains, including the arrived ones.

      Returns:
        list[Train]: The trains, sorted by id (the order they were added).)doc")
      .def("stations",
           &dsf::mobility::TrainDynamics::stations,
           nb::rv_policy::reference_internal,
           R"doc(Get the stations of the network.

      Returns:
        list[Station]: The stations, sorted by id.)doc")
      .def(
          "graph",
          [](dsf::mobility::TrainDynamics& self) -> dsf::mobility::RoadNetwork& {
            return self.graph();
          },
          nb::rv_policy::reference_internal,
          R"doc(Get the underlying network.

      Returns:
        RoadNetwork: Reference to the network.)doc")
      .def("saveResults",
           &dsf::mobility::TrainDynamics::saveResults,
           nb::arg("prefix"),
           R"doc(Save the results of the trains and of the stations in two CSV files.

      The files are ``<prefix>tr.txt`` and ``<prefix>st.txt``, with ';' as
      separator. For each train: Train_id (its name), Train_Priority (its type),
      Duration (the scheduled one), Train_avg_delay_a and Train_avg_delay_d (the
      mean arrival and departure delays, rounded), Train_congestion. For each
      station: Station_id (its name) and Station_Congestion.

      Args:
        prefix (str): The prefix of the paths of the two files.)doc");

  // Bind TrafficSimulator class to mobility submodule
  nb::class_<dsf::mobility::TrafficSimulator>(mobility, "TrafficSimulator")
      .def(nb::init<>())
      .def(nb::init<std::string const&>(),
           nb::arg("jsonConfigFile"),
           R"doc(Create a TrafficSimulator instance from a JSON configuration file.
      Args:
          jsonConfigFile (str): Path to the JSON configuration file.

      Returns:
          TrafficSimulator: A new instance of the traffic simulator initialized with the provided configuration.)doc")
      .def(
          "connectDataBase",
          nb::overload_cast<std::string_view, std::string_view>(
              &dsf::mobility::TrafficSimulator::connectDataBase),
          nb::arg("dbPath"),
          nb::arg("queries") =
              "PRAGMA busy_timeout = 5000;PRAGMA journal_mode = WAL;PRAGMA "
              "synchronous=NORMAL;PRAGMA temp_store=MEMORY;PRAGMA cache_size=-20000;",
          R"doc(Connect the simulator to a SQLite database and configure connection pragmas.

    The database layout version is stored as ``PRAGMA user_version``
    (``dsf.mobility.DB_SCHEMA_VERSION``). A database with an older layout is migrated.
    Per-step tables store ``time_step`` only: the ``*_view`` views (e.g. ``road_data_view``)
    add the ``datetime`` column, and ``road_data_view`` adds the ``coil`` column too.

    Args:
      dbPath (str): Path to the SQLite database file.
      queries (str, optional): Initialization PRAGMA statements to run on connect.

    Raises:
      RuntimeError: If the database layout is newer than this dsf version supports.

    Returns:
      None)doc")
      .def("setOutputPrefix",
           &dsf::mobility::TrafficSimulator::setOutputPrefix,
           nb::arg("prefix"),
           R"doc(Set the output prefix for saved data files.

      Args:
        prefix (str): The prefix for the output files.

      Returns:
        None)doc")
      .def(
          "importRoadNetwork",
          [](dsf::mobility::TrafficSimulator& self,
             const std::string& edgesFile,
             const std::string& nodePropertiesFile) {
            self.importRoadNetwork(edgesFile, nodePropertiesFile);
          },
          nb::arg("edgesFile"),
          nb::arg("nodePropertiesFile") = std::string(),
          R"doc(Import the road network from edge and optional node property files.

      Args:
        edgesFile (str): Path to CSV file containing edges definitions.
        nodePropertiesFile (str, optional): Path to CSV file with node attributes.

      Returns:
        None)doc")
      .def("saveData",
           &dsf::mobility::TrafficSimulator::saveData,
           nb::arg("savingInterval"),
           nb::arg("saveAverageStats") = false,
           nb::arg("saveStreetData") = false,
           nb::arg("saveTravelData") = false,
           nb::arg("saveAgentData") = false,
           nb::arg("saveTurnCountsData") = false,
           R"doc(Save simulation data according to the requested options.

    Args:
      savingInterval (int): Interval (seconds) at which to save data.
      saveAverageStats (bool): Save aggregated statistics when True.
      saveStreetData (bool): Save per-street data when True.
      saveTravelData (bool): Save travel statistics when True.
      saveAgentData (bool): Save per-agent traces when True.
      saveTurnCountsData (bool): Save turn counts when True.

    Returns:
      None)doc")
      .def("setName",
           &dsf::mobility::TrafficSimulator::setName,
           nb::arg("name"),
           R"doc(Set a name for the traffic simulation instance.)

      Args:
        name (str): New name for the traffic simulation instance.

      Returns:
        None)doc")
      .def("setId",
           &dsf::mobility::TrafficSimulator::setId,
           nb::arg("id"),
           R"doc(Set the simulator instance identifier.

      The default id is the creation time (YYYYMMDDHHMMSS), so simulators created in the
      same second share it. Give each one its own id, before running, when several
      simulations write to the same database: their rows are told apart by simulation_id.

      Args:
        id (int): New identifier, at most 2**63 - 1.

      Returns:
        None)doc")
      .def(
          "setTimeFrame",
          [](dsf::mobility::TrafficSimulator& self,
             std::uint64_t initTime,
             nb::object endTime) {
            if (endTime.is_none()) {
              self.setTimeFrame(static_cast<std::time_t>(initTime));
            } else {
              auto end = static_cast<std::time_t>(nb::cast<std::uint64_t>(endTime));
              self.setTimeFrame(static_cast<std::time_t>(initTime),
                                std::optional<std::time_t>(end));
            }
          },
          nb::arg("initTime"),
          nb::arg("endTime") = nb::none(),
          R"doc(Set the simulation time frame.

      Args:
        initTime (int): Start time in epoch seconds.
        endTime (int | None): Optional end time in epoch seconds.

      Returns:
        None)doc")
      .def(
          "scheduleStreetStatusById",
          [](dsf::mobility::TrafficSimulator& self,
             std::uint64_t time,
             std::vector<dsf::Id> streetIds,
             dsf::mobility::RoadStatus status) {
            self.scheduleStreetStatusById(
                static_cast<std::time_t>(time), std::move(streetIds), status);
          },
          nb::arg("time"),
          nb::arg("streetIds"),
          nb::arg("status"),
          R"doc(Schedule a change of the status of some streets during the runs.

      Args:
        time (int): Time step of the run, counted from its start, at which the change is made.
          Changes not made when a run ends are kept for the next run, whose time steps
          count from its own start.
        streetIds (list[int]): Street identifiers, checked when a run starts (IndexError).
        status (RoadStatus): New status to set.

      Returns:
        None)doc")
      .def(
          "scheduleStreetStatusByName",
          [](dsf::mobility::TrafficSimulator& self,
             std::uint64_t time,
             std::string streetName,
             dsf::mobility::RoadStatus status) {
            self.scheduleStreetStatusByName(
                static_cast<std::time_t>(time), std::move(streetName), status);
          },
          nb::arg("time"),
          nb::arg("streetName"),
          nb::arg("status"),
          R"doc(Schedule a change of the status of the streets whose name contains the given one.

      Args:
        time (int): Time step of the run, counted from its start, at which the change is made.
          Changes not made when a run ends are kept for the next run, whose time steps
          count from its own start.
        streetName (str): Name to match (a warning is logged when a run starts if no
          street matches).
        status (RoadStatus): New status to set.

      Returns:
        None)doc")
      .def("setAgentInsertionMethod",
           &dsf::mobility::TrafficSimulator::setAgentInsertionMethod,
           nb::arg("insertionMethod"),
           R"doc(Set how new agents are inserted into the simulation.

    Args:
      insertionMethod (AgentInsertionMethod): Policy controlling agent insertion.

    Returns:
      None)doc")
      .def(
          "run",
          [](dsf::mobility::TrafficSimulator& self,
             std::vector<std::size_t> nAgentsPerTimeStep,
             std::optional<std::time_t> deltaT) { self.run(nAgentsPerTimeStep, deltaT); },
          nb::arg("nAgentsPerTimeStep"),
          nb::arg("deltaT") = std::nullopt,
          R"doc(Run the simulation in default mode.

      Args:
          nAgentsPerTimeStep: Number of agents to insert at each scheduled insertion step.
          deltaT: Optional interval in seconds between agent insertions. If omitted,
                  the interval is inferred from the configured start/end times and the
                  length of nAgentsPerTimeStep.
      )doc")
      .def(
          "run",
          [](dsf::mobility::TrafficSimulator& self,
             std::size_t nInitialAgents,
             std::time_t agentInsertionDeltaT,
             std::time_t checkDeltaT,
             std::size_t agentIncrement) {
            self.run(nInitialAgents, agentInsertionDeltaT, checkDeltaT, agentIncrement);
          },
          nb::arg("nInitialAgents"),
          nb::arg("agentInsertionDeltaT"),
          nb::arg("checkDeltaT"),
          nb::arg("agentIncrement") = 1,
          R"doc(Run the simulation in slow-charge mode.

        Gradually ramps up the agent population: every checkDeltaT seconds the current
        agent count is compared against the target; if it has fallen below, the target
        is raised by agentIncrement and a fresh batch is injected every
        agentInsertionDeltaT seconds.

        Args:
          nInitialAgents:        Starting target number of agents in the network.
          agentInsertionDeltaT:  Interval in seconds between agent insertion attempts.
          checkDeltaT:           Interval in seconds between occupancy checks.
          agentIncrement:        How many agents to add to the target at each check (default 1).
        )doc")
      .def(
          "database",
          [](dsf::mobility::TrafficSimulator& self) { return self.database(); },
          nb::rv_policy::reference,
          R"doc(Get a reference to the simulator's connected database object.

    Returns:
      Database: Reference to the database connection object.)doc")
      .def(
          "dynamics",
          [](dsf::mobility::TrafficSimulator& self) { return self.dynamics(); },
          nb::rv_policy::reference,
          R"doc(Get a reference to the simulator's dynamics engine.

    Returns:
      Dynamics: Reference to the configured dynamics instance.)doc")
      .def("id",
           &dsf::mobility::TrafficSimulator::id,
           R"doc(Get the simulator instance identifier.

Returns:
    int: Simulator id.)doc")
      .def("networkId",
           &dsf::mobility::TrafficSimulator::networkId,
           R"doc(Get the id of the current road network, as stored in the database.

It is a hash of the rows of the edges and nodes tables, so equal networks have equal
ids, in any database. Join the data tables with the network through simulation_info:
``road_data.simulation_id = simulation_info.id`` and
``edges.network_id = simulation_info.network_id``.

Returns:
    int: Network id (non-negative).

Raises:
    RuntimeError: If no road network is imported.)doc")
      .def("initTime",
           &dsf::mobility::TrafficSimulator::initTime,
           R"doc(Get the configured simulation start time as epoch seconds.

Returns:
    int: Start time in epoch seconds.)doc")
      .def("strInitTime",
           &dsf::mobility::TrafficSimulator::strInitTime,
           R"doc(Get the configured simulation start time as a human-readable string.

Returns:
    str: Formatted start time.)doc")
      .def("endTime",
           &dsf::mobility::TrafficSimulator::endTime,
           R"doc(Get the configured simulation end time as epoch seconds.

Returns:
    int: End time in epoch seconds.)doc")
      .def("strEndTime",
           &dsf::mobility::TrafficSimulator::strEndTime,
           R"doc(Get the configured simulation end time as a human-readable string.

Returns:
    str: Formatted end time.)doc")
      .def("name",
           &dsf::mobility::TrafficSimulator::name,
           R"doc(Get the user-provided name for this simulation instance.

Returns:
    str: Simulation name.)doc")
      .def("safeName",
           &dsf::mobility::TrafficSimulator::safeName,
           R"doc(Get a filesystem-safe version of the simulation name.

Returns:
    str: Safe name suitable for file prefixes.)doc");

  // Bind TrajectoryCollection class to mdt submodule
  nb::class_<dsf::mdt::TrajectoryCollection>(mdt, "TrajectoryCollection")
      .def(nb::init<std::string const&,
                    std::unordered_map<std::string, std::string> const&,
                    char const,
                    std::array<double, 4> const&>(),
           nb::arg("fileName"),
           nb::arg("column_mapping") = std::unordered_map<std::string, std::string>{},
           nb::arg("separator") = ';',
           nb::arg("bbox") = std::array<double, 4>{},
           R"doc(Create a trajectory collection from a file.

      Args:
        fileName (str): Input file path.
        column_mapping (dict[str, str], optional): Column name mapping.
        separator (str, optional): CSV delimiter.
        bbox (Sequence[float], optional): Bounding box coordinates.

      Returns:
        TrajectoryCollection: Loaded trajectory collection.)doc")
      .def(
          "__init__",
          [](dsf::mdt::TrajectoryCollection* self, nb::object df) {
            nb::object columns = df.attr("columns");
            nb::object arr_obj = df.attr("to_numpy")();

            nb::ndarray<nb::ro> arr = nb::cast<nb::ndarray<nb::ro>>(arr_obj);
            if (arr.ndim() != 2) {
              throw std::runtime_error(
                  "TrajectoryCollection constructor expects a 2D numpy array from "
                  "df.to_numpy()");
            }
            std::size_t n_rows = arr.shape(0);
            std::size_t n_cols = arr.shape(1);

            // Collect column names
            std::vector<std::string> colnames;
            for (auto item : columns) {
              colnames.push_back(nb::cast<std::string>(nb::str(item)));
            }

            std::unordered_map<std::string,
                               std::variant<std::vector<dsf::Id>,
                                            std::vector<std::time_t>,
                                            std::vector<double>>>
                dataframe;
            dataframe.reserve(n_cols);

            dataframe["uid"] = std::vector<dsf::Id>();
            std::get<std::vector<dsf::Id>>(dataframe.at("uid")).reserve(n_rows);
            dataframe["timestamp"] = std::vector<std::time_t>();
            std::get<std::vector<std::time_t>>(dataframe.at("timestamp")).reserve(n_rows);
            dataframe["lat"] = std::vector<double>();
            std::get<std::vector<double>>(dataframe.at("lat")).reserve(n_rows);
            dataframe["lon"] = std::vector<double>();
            std::get<std::vector<double>>(dataframe.at("lon")).reserve(n_rows);

            for (auto const& colname : colnames) {
              if (colname == "uid") {
                for (std::size_t i = 0; i < n_rows; ++i) {
                  nb::object cell = arr_obj[nb::make_tuple(i, 0)];
                  std::get<std::vector<dsf::Id>>(dataframe.at("uid"))
                      .push_back(static_cast<dsf::Id>(nb::cast<double>(cell)));
                }
              } else if (colname == "timestamp") {
                for (std::size_t i = 0; i < n_rows; ++i) {
                  nb::object cell = arr_obj[nb::make_tuple(i, 1)];
                  std::get<std::vector<std::time_t>>(dataframe.at("timestamp"))
                      .push_back(static_cast<std::time_t>(nb::cast<double>(cell)));
                }
              } else if (colname == "lat") {
                for (std::size_t i = 0; i < n_rows; ++i) {
                  nb::object cell = arr_obj[nb::make_tuple(i, 2)];
                  std::get<std::vector<double>>(dataframe.at("lat"))
                      .push_back(nb::cast<double>(cell));
                }
              } else if (colname == "lon") {
                for (std::size_t i = 0; i < n_rows; ++i) {
                  nb::object cell = arr_obj[nb::make_tuple(i, 3)];
                  std::get<std::vector<double>>(dataframe.at("lon"))
                      .push_back(nb::cast<double>(cell));
                }
              }
            }

            new (self) dsf::mdt::TrajectoryCollection(std::move(dataframe));
          },
          nb::arg("df"),
          "Constructor that builds a TrajectoryCollection from a pandas or polars "
          "DataFrame.\n\nArgs:\n\tdf (pandas.DataFrame | polars.DataFrame): Input "
          "DataFrame. Must contain the following columns:\n\t\t'uid' (identifier), "
          "'timestamp' (epoch seconds), 'lat' (latitude),\n\t\t'lon' (longitude). The "
          "constructor will call ``df.columns`` and\n\t\t``df.to_numpy()`` internally. "
          "All cell values are converted to strings\n\t\twhen building the underlying "
          "C++ data structure.\n\nReturns:\n\tdsf.mdt.TrajectoryCollection: A new "
          "TrajectoryCollection constructed from\n\tthe provided DataFrame.")
      .def("filter",
           &dsf::mdt::TrajectoryCollection::filter,
           nb::arg("cluster_radius_km"),
           nb::arg("max_speed_kph") = 150.0,
           nb::arg("min_points_per_trajectory") = 2,
           nb::arg("min_duration_min") = nb::none(),
           R"doc(Filter trajectories using cluster, speed, and duration constraints.

      Args:
        cluster_radius_km (float): Maximum cluster radius in kilometers.
        max_speed_kph (float, optional): Maximum allowed speed.
        min_points_per_trajectory (int, optional): Minimum number of points.
        min_duration_min (int | None, optional): Minimum duration in minutes.

      Returns:
        TrajectoryCollection: Filtered collection.)doc")
      .def("to_csv",
           &dsf::mdt::TrajectoryCollection::to_csv,
           nb::arg("fileName"),
           nb::arg("sep") = ';',
           R"doc(Export the trajectory collection to a CSV file.

      Args:
        fileName (str): Output file path.
        sep (str, optional): Field separator.

      Returns:
        None)doc")
      .def(
          "to_pandas",
          [](const dsf::mdt::TrajectoryCollection& self) {
            nb::module_ pd = nb::module_::import_("pandas");
            nb::dict data_dict;

            std::vector<dsf::Id> uids;
            std::vector<std::size_t> trajectoryIds;
            std::vector<double> lons;
            std::vector<double> lats;
            std::vector<std::time_t> timestamps_in;
            std::vector<std::time_t> timestamps_out;

            for (auto const& [uid, trajectories] : self.trajectories()) {
              std::size_t trajIdx = 0;
              for (auto const& trajectory : trajectories) {
                for (auto const& cluster : trajectory.points()) {
                  auto const centroid = cluster.centroid();
                  uids.push_back(uid);
                  trajectoryIds.push_back(trajIdx);
                  lons.push_back(centroid.x());
                  lats.push_back(centroid.y());
                  timestamps_in.push_back(cluster.firstTimestamp());
                  timestamps_out.push_back(cluster.lastTimestamp());
                }
                ++trajIdx;
              }
            }

            data_dict["uid"] = uids;
            data_dict["trajectory_id"] = trajectoryIds;
            data_dict["lon"] = lons;
            data_dict["lat"] = lats;
            data_dict["timestamp_in"] = timestamps_in;
            data_dict["timestamp_out"] = timestamps_out;

            return pd.attr("DataFrame")(data_dict);
          },
          "Convert the TrajectoryCollection to a pandas DataFrame.\n\nReturns:\n\tpandas."
          "DataFrame: DataFrame containing the trajectory data with columns 'uid', "
          "'trajectory_id', 'lon', 'lat', 'timestamp_in', and 'timestamp_out'.")
      .def(
          "to_polars",
          [](const dsf::mdt::TrajectoryCollection& self) {
            nb::module_ pl = nb::module_::import_("polars");
            nb::dict data_dict;

            std::vector<dsf::Id> uids;
            std::vector<std::size_t> trajectoryIds;
            std::vector<double> lons;
            std::vector<double> lats;
            std::vector<std::time_t> timestamps_in;
            std::vector<std::time_t> timestamps_out;

            for (auto const& [uid, trajectories] : self.trajectories()) {
              std::size_t trajIdx = 0;
              for (auto const& trajectory : trajectories) {
                for (auto const& cluster : trajectory.points()) {
                  auto const centroid = cluster.centroid();
                  uids.push_back(uid);
                  trajectoryIds.push_back(trajIdx);
                  lons.push_back(centroid.x());
                  lats.push_back(centroid.y());
                  timestamps_in.push_back(cluster.firstTimestamp());
                  timestamps_out.push_back(cluster.lastTimestamp());
                }
                ++trajIdx;
              }
            }

            data_dict["uid"] = uids;
            data_dict["trajectory_id"] = trajectoryIds;
            data_dict["lon"] = lons;
            data_dict["lat"] = lats;
            data_dict["timestamp_in"] = timestamps_in;
            data_dict["timestamp_out"] = timestamps_out;

            return pl.attr("DataFrame")(data_dict);
          },
          R"doc(Convert the TrajectoryCollection to a polars DataFrame.\n\nReturns:\n\tpolars."
          "DataFrame: DataFrame containing the trajectory data with columns 'uid', "
          "'trajectory_id', 'lon', 'lat', 'timestamp_in', and 'timestamp_out'.)doc");
}