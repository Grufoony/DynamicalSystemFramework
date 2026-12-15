#include "dsf/dsf.hpp"
#include "dsf/mobility/TrafficSimulator.hpp"

#include <SQLiteCpp/SQLiteCpp.h>
#include <csv.hpp>

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <latch>
#include <limits>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

using namespace dsf;
using namespace dsf::mobility;

namespace {
  std::filesystem::path makeUniquePath(std::string const& prefix,
                                       std::string const& suffix) {
    auto const stamp = std::chrono::duration_cast<std::chrono::microseconds>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count();
    return std::filesystem::current_path() /
           std::filesystem::path(prefix + std::to_string(stamp) + suffix);
  }

  std::filesystem::path makeUniqueDirectory(std::string const& prefix) {
    auto const dir = makeUniquePath(prefix, "");
    std::filesystem::create_directories(dir);
    return dir;
  }

  void writeTinyEdgesCsv(std::filesystem::path const& filePath) {
    std::ofstream out(filePath);
    REQUIRE(out.is_open());
    out << "id;source;target;length;maxspeed;name;type;nlanes\n";
    out << "0;0;1;13.8888888889;50;edge_0;residential;1\n";
    out << "1;1;0;13.8888888889;50;edge_1;residential;1\n";
    out << "2;1;2;13.8888888889;50;edge_2;residential;1\n";
    out << "3;2;1;13.8888888889;50;edge_3;residential;1\n";
  }

  void writeFile(std::filesystem::path const& filePath, std::string const& content) {
    std::ofstream out(filePath);
    REQUIRE(out.is_open());
    out << content;
  }

  std::string firstLine(std::filesystem::path const& filePath) {
    std::ifstream in(filePath);
    REQUIRE(in.is_open());
    std::string line;
    REQUIRE(std::getline(in, line));
    return line;
  }

  int rowCount(SQLite::Database& db, std::string const& tableName) {
    SQLite::Statement query(db, "SELECT COUNT(*) FROM " + tableName);
    REQUIRE(query.executeStep());
    return query.getColumn(0).getInt();
  }
}  // namespace

TEST_CASE("TrafficSimulator configuration") {
  TrafficSimulator simulator;

  CHECK(simulator.database() == nullptr);
  CHECK(simulator.dynamics() == nullptr);

  simulator.setTimeFrame(10, 16);
  CHECK_EQ(simulator.initTime(), 10);
  CHECK_EQ(simulator.endTime(), 16);
}

TEST_CASE("TrafficSimulator JSON config parameters") {
  // Prepare unique input and output directories
  auto const inputDir = makeUniqueDirectory("traffic_simulator_cfg_input_");
  auto const outputDir = makeUniqueDirectory("traffic_simulator_cfg_output_");

  // Write tiny edges CSV inside input folder
  auto const edgesPath = inputDir / "edges.csv";
  writeTinyEdgesCsv(edgesPath);
  // Write minimal nodes properties CSV so importNodeProperties can be called safely
  auto const nodesPath = inputDir / "nodes.csv";
  {
    std::ofstream nout(nodesPath);
    REQUIRE(nout.is_open());
    nout << "id;type;geometry\n";
    nout << "0;normal;\n";
    nout << "1;normal;\n";
  }

  // Create JSON configuration file
  auto const jsonPath = makeUniquePath("traffic_simulator_config_", ".json");
  {
    std::ofstream out(jsonPath);
    REQUIRE(out.is_open());
    out << "{\n";
    out << "  \"general\": {\n";
    out << "    \"input_folder\": \"" << inputDir.string() << "\",\n";
    out << "    \"output_folder\": \"" << outputDir.string() << "\",\n";
    out << "    \"output_basename\": \"mybase_\",\n";
    out << "    \"name\": \"cfg_test\",\n";
    out << "    \"init_time\": 10,\n";
    out << "    \"end_time\": 16\n";
    out << "  },\n";
    out << "  \"road_network\": {\n";
    out << "    \"edges_file\": \"edges.csv\",\n";
    out << "    \"node_properties_file\": \"nodes.csv\"\n";
    out << "  },\n";
    out << "  \"dynamics\": {\n";
    out << "    \"edge_weight\": \"length\",\n";
    out << "    \"agent_insertion_method\": \"ODS\"\n";
    out << "  }\n";
    out << "}\n";
  }

  TrafficSimulator simulator;
  simulator.importConfig(jsonPath.string());

  // init_time and end_time must be read from config
  CHECK_EQ(simulator.initTime(), 10);
  CHECK_EQ(simulator.endTime(), 16);

  // Configure saving and run to flush CSVs using the output_basename
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setSpeedFunction(SpeedFunction::LINEAR, 0.8);
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});

  simulator.saveData(1, true, true, false, false);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
  simulator.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0});

  // Expect CSV files named using the output_basename inside the output folder
  auto const roadCsv = outputDir / "mybase_road_data.csv";
  auto const avgCsv = outputDir / "mybase_avg_stats.csv";

  REQUIRE(std::filesystem::exists(roadCsv));
  REQUIRE(std::filesystem::exists(avgCsv));

  // Cleanup
  std::filesystem::remove(edgesPath);
  std::filesystem::remove(nodesPath);
  std::filesystem::remove(jsonPath);
  std::filesystem::remove(roadCsv);
  std::filesystem::remove(avgCsv);
  std::filesystem::remove(inputDir);
  std::filesystem::remove(outputDir);
}

TEST_CASE("TrafficSimulator JSON config - transition matrix") {
  auto const inputDir = makeUniqueDirectory("traffic_simulator_tm_input_");
  auto const outputDir = makeUniqueDirectory("traffic_simulator_tm_output_");

  auto const edgesPath = inputDir / "edges.csv";
  writeTinyEdgesCsv(edgesPath);
  auto const nodesPath = inputDir / "nodes.csv";
  {
    std::ofstream nout(nodesPath);
    REQUIRE(nout.is_open());
    nout << "id;type;geometry\n";
    nout << "0;normal;\n";
    nout << "1;normal;\n";
  }
  // Street 0 goes 0 -> 1; the only non-U-turn transition at node 1 is street 2 (1 -> 2)
  auto const matrixPath = inputDir / "transition_matrix.json";
  {
    std::ofstream mout(matrixPath);
    REQUIRE(mout.is_open());
    mout << "{ \"0\": { \"2\": 0.8 } }\n";
  }

  auto const jsonPath = makeUniquePath("traffic_simulator_tm_config_", ".json");
  {
    std::ofstream out(jsonPath);
    REQUIRE(out.is_open());
    out << "{\n";
    out << "  \"general\": {\n";
    out << "    \"input_folder\": \"" << inputDir.string() << "\",\n";
    out << "    \"output_folder\": \"" << outputDir.string() << "\",\n";
    out << "    \"name\": \"tm_test\"\n";
    out << "  },\n";
    out << "  \"road_network\": {\n";
    out << "    \"edges_file\": \"edges.csv\",\n";
    out << "    \"node_properties_file\": \"nodes.csv\"\n";
    out << "  },\n";
    out << "  \"dynamics\": {\n";
    out << "    \"edge_weight\": \"length\",\n";
    out << "    \"agent_insertion_method\": \"RANDOM\",\n";
    out << "    \"importTransitionMatrixFromJSON\": { \"file\": "
           "\"transition_matrix.json\" }\n";
    out << "  }\n";
    out << "}\n";
  }

  TrafficSimulator simulator;
  simulator.importConfig(jsonPath.string());

  REQUIRE(simulator.dynamics() != nullptr);
  auto const& matrix = simulator.dynamics()->transitionMatrix();
  REQUIRE(matrix.contains(0));
  CHECK_EQ(matrix.size(), 1);
  CHECK_EQ(matrix.at(0).size(), 1);
  CHECK_EQ(matrix.at(0).at(2), doctest::Approx(0.8));

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(nodesPath);
  std::filesystem::remove(matrixPath);
  std::filesystem::remove(jsonPath);
  std::filesystem::remove(inputDir);
  std::filesystem::remove(outputDir);
}

TEST_CASE("TrafficSimulator JSON config - all options") {
  // The mean vehicle length is static: restore it for the following test cases
  auto const previousMeanVehicleLength{Road::meanVehicleLength()};
  auto const inputDir = makeUniqueDirectory("traffic_simulator_all_input_");
  auto const outputDir = makeUniqueDirectory("traffic_simulator_all_output_");

  // Street 0 carries a coil and node 1 is a roundabout, so both end up in the dump
  writeFile(inputDir / "edges.csv",
            "id;source;target;length;maxspeed;name;type;nlanes;coilcode\n"
            "0;0;1;13.8888888889;50;edge_0;residential;1;C0\n"
            "1;1;0;13.8888888889;50;edge_1;residential;1;\n"
            "2;1;2;13.8888888889;50;edge_2;residential;1;\n"
            "3;2;1;13.8888888889;50;edge_3;residential;1;\n");
  writeFile(inputDir / "nodes.csv",
            "id;type;geometry\n"
            "0;normal;POINT (0 0)\n"
            "1;roundabout;POINT (1 0)\n"
            "2;normal;POINT (2 0)\n");
  // Compat format: an empty probability means the street is not an origin/destination
  writeFile(inputDir / "ods.csv", "id,o_prob,d_prob\n0,1.0,\n3,,1.0\n");

  auto const jsonPath = makeUniquePath("traffic_simulator_all_config_", ".json");
  writeFile(jsonPath,
            R"({
  "general": {
    "input_folder": ")" +
                inputDir.string() +
                R"(",
    "output_folder": ")" +
                outputDir.string() +
                R"(",
    "name": "all options",
    "database": "all_options.db",
    "init_time": "20240101",
    "end_time": "20240101 000020",
    "save_data": { "interval": 1, "avg": true, "road": true, "travel": true,
                   "agent": true, "turn_counts": true }
  },
  "road_network": {
    "edges_file": "edges.csv",
    "node_properties_file": "nodes.csv",
    "mean_vehicle_length": 2.5
  },
  "dynamics": {
    "intelligent_fraction": 0.5,
    "edge_weight": "datt",
    "distance_cost": 0.05,
    "path_randomness": 0.5,
    "route_algorithm": "DIJKSTRA",
    "seed": 42,
    "max_concurrency": 2,
    "min_nodes_per_thread": 2,
    "adaptive_step_threads": true,
    "step_thread_tuning": {
      "warmup_steps": 4,
      "min_window_steps": 32,
      "max_window_steps": 64,
      "min_window_seconds": 0.01,
      "up_margin": 0.1,
      "max_pause": 8
    },
    "min_node_grain": 1,
    "min_street_grain": 4,
    "allow_uturns": false,
    "mode": "EDGES",
    "agent_insertion_method": "RANDOM_ODS",
    "kill_stagnant_agents": 10.0,
    "reroute_stagnant_agents": 5.0,
    "mean_travel_distance": 1000.0,
    "mean_travel_time": 600,
    "importODsFromCSV": { "file": "ods.csv", "separator": "," }
  }
})");

  TrafficSimulator simulator{jsonPath.string()};
  CHECK_EQ(simulator.name(), "all options");
  CHECK_EQ(simulator.safeName(), "all_options");
  CHECK_EQ(simulator.strInitTime(), "2024-01-01 00:00:00");
  CHECK_EQ(simulator.strEndTime(), "2024-01-01 00:00:20");
  REQUIRE(simulator.database() != nullptr);
  REQUIRE(simulator.dynamics() != nullptr);
  CHECK_EQ(simulator.dynamics()->origins().size(), 1);
  CHECK_EQ(simulator.dynamics()->destinations().size(), 1);
  CHECK_EQ(simulator.dynamics()->intelligentAgentsFraction(), 0.5);
  CHECK_FALSE(simulator.dynamics()->allowRandomUTurns());
  CHECK_EQ(simulator.dynamics()->minNodesPerThread(), 2);
  CHECK(simulator.dynamics()->adaptiveStepThreads());
  {
    auto const& tuning{simulator.dynamics()->stepThreadTuning()};
    CHECK_EQ(tuning.warmupSteps, 4UL);
    CHECK_EQ(tuning.minWindowSteps, 32UL);
    CHECK_EQ(tuning.maxWindowSteps, 64UL);
    CHECK_EQ(tuning.minWindowSeconds, 0.01);
    CHECK_EQ(tuning.tuner.upMargin, 0.1);
    CHECK_EQ(tuning.tuner.maxPause, 8U);
    // The keys left out keep their default
    CHECK_EQ(tuning.tuner.downMargin, 0.);
    CHECK_EQ(tuning.tuner.loadChange, 0.25);
  }
  CHECK_EQ(simulator.dynamics()->minNodeGrain(), 1);
  CHECK_EQ(simulator.dynamics()->router().minStreetGrain(), 4);
  CHECK_EQ(simulator.dynamics()->router().algorithm(), RouteAlgorithm::DIJKSTRA);
  CHECK_EQ(simulator.dynamics()->router().distanceCost(), 0.05);
  CHECK_EQ(simulator.dynamics()->router().pathRandomness(), 0.5);
  // The streets have no capacity column: it follows from the mean vehicle length
  CHECK_EQ(Road::meanVehicleLength(), 2.5);
  CHECK_EQ(simulator.dynamics()->graph().edge(0).capacity(), 6);

  simulator.run(std::vector<std::size_t>{2, 2, 2, 2});
  CHECK(simulator.dynamics()->router().isBuilt());

  auto const dbPath = outputDir / "all_options.db";
  {
    SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
    CHECK_GT(rowCount(db, "travel_data"), 0);
    CHECK_GT(rowCount(db, "agent_data"), 0);
    CHECK_GT(rowCount(db, "turn_counts"), 0);
    SQLite::Statement coil(db, "SELECT coilcode FROM edges WHERE id = 0");
    REQUIRE(coil.executeStep());
    CHECK_EQ(coil.getColumn(0).getString(), "c0");
    SQLite::Statement node(db, "SELECT type, geometry FROM nodes WHERE id = 1");
    REQUIRE(node.executeStep());
    CHECK_EQ(node.getColumn(0).getString(), "roundabout");
    CHECK_FALSE(node.getColumn(1).isNull());
  }

  std::filesystem::remove_all(inputDir);
  std::filesystem::remove_all(outputDir);
  std::filesystem::remove(jsonPath);
  Road::setMeanVehicleLength(previousMeanVehicleLength);
}

TEST_CASE("TrafficSimulator JSON config errors") {
  auto const inputDir = makeUniqueDirectory("traffic_simulator_err_input_");
  auto const outputDir = makeUniqueDirectory("traffic_simulator_err_output_");
  auto const jsonPath = makeUniquePath("traffic_simulator_err_config_", ".json");
  writeTinyEdgesCsv(inputDir / "edges.csv");
  writeFile(inputDir / "nodes.csv", "id;type;geometry\n0;normal;\n");

  // Builds a config from the body of the "general" section and the other sections
  auto const makeConfig = [&](std::string const& generalExtra,
                              std::string const& otherSections) {
    return R"({ "general": { "input_folder": ")" + inputDir.string() +
           R"(", "output_folder": ")" + outputDir.string() + R"(", "name": "err")" +
           generalExtra + "}" + otherSections + "}";
  };
  std::string const roadNetwork{
      R"(, "road_network": { "edges_file": "edges.csv", "node_properties_file": )"
      R"("nodes.csv" })"};
  auto const importConfig = [&](std::string const& content) {
    writeFile(jsonPath, content);
    TrafficSimulator simulator;
    simulator.importConfig(jsonPath.string());
  };

  SUBCASE("The file does not exist") {
    CHECK_THROWS_AS(TrafficSimulator{(inputDir / "missing.json").string()},
                    std::runtime_error);
  }
  SUBCASE("The root is not an object") {
    CHECK_THROWS_AS(importConfig("[1, 2]"), std::runtime_error);
  }
  SUBCASE("A required section or field is missing") {
    CHECK_THROWS_AS(importConfig("{}"), std::runtime_error);
    CHECK_THROWS_AS(importConfig(R"({ "general": {} })"), std::runtime_error);
    CHECK_THROWS_AS(importConfig(makeConfig("", "")), std::runtime_error);
    CHECK_THROWS_AS(importConfig(makeConfig("", roadNetwork)), std::runtime_error);
  }
  SUBCASE("A time field is malformed") {
    CHECK_THROWS_AS(importConfig(makeConfig(R"(, "init_time": true)", "")),
                    std::invalid_argument);
    CHECK_THROWS_AS(importConfig(makeConfig(R"(, "init_time": "2024")", "")),
                    std::invalid_argument);
  }
  SUBCASE("dynamic_ods is malformed") {
    CHECK_THROWS_AS(importConfig(makeConfig(R"(, "dynamic_ods": {})", "")),
                    std::runtime_error);
    CHECK_THROWS_AS(importConfig(makeConfig(R"(, "dynamic_ods": [1])", "")),
                    std::runtime_error);
  }
  SUBCASE("road_events") {
    auto const withEvents = [&](std::string const& events) {
      return makeConfig(
          R"(, "road_events": )" + events,
          roadNetwork + R"(, "dynamics": { "agent_insertion_method": "UNIFORM" })");
    };
    CHECK_NOTHROW(importConfig(
        withEvents(R"([{ "time": 10, "street_ids": [0, 2], "status": "closed" }, )"
                   R"({ "time": 20, "street_name": "edge_0", "status": "Open" }])")));
    for (auto const* events :
         {R"({})",
          R"([1])",
          R"([{ "street_ids": [0], "status": "closed" }])",
          R"([{ "time": -1, "street_ids": [0], "status": "closed" }])",
          R"([{ "time": 1, "street_ids": [0] }])",
          R"([{ "time": 1, "street_ids": [0], "status": "foo" }])",
          R"([{ "time": 1, "status": "closed" }])",
          R"([{ "time": 1, "street_ids": [0], "street_name": "a", "status": "closed" }])",
          R"([{ "time": 1, "street_ids": 0, "status": "closed" }])",
          R"([{ "time": 1, "street_ids": [-1], "status": "closed" }])",
          R"([{ "time": 1, "street_name": 0, "status": "closed" }])"}) {
      CAPTURE(events);
      CHECK_THROWS_AS(importConfig(withEvents(events)), std::runtime_error);
    }
  }
  SUBCASE("The mean vehicle length is not positive") {
    CHECK_THROWS_AS(
        importConfig(makeConfig(
            "",
            R"(, "road_network": { "edges_file": "edges.csv", "node_properties_file": )"
            R"("nodes.csv", "mean_vehicle_length": 0.0 })")),
        std::invalid_argument);
  }
  SUBCASE("The route algorithm is unknown") {
    CHECK_THROWS_AS(
        importConfig(makeConfig("",
                                roadNetwork + R"(, "dynamics": { )"
                                              R"("route_algorithm": "FOO", )"
                                              R"("agent_insertion_method": "ODS" })")),
        std::runtime_error);
  }
  SUBCASE("The agent insertion method is unknown") {
    CHECK_THROWS_AS(
        importConfig(makeConfig(
            "", roadNetwork + R"(, "dynamics": { "agent_insertion_method": "FOO" })")),
        std::runtime_error);
  }
  SUBCASE("The mode is unknown") {
    CHECK_THROWS_AS(
        importConfig(makeConfig("",
                                roadNetwork + R"(, "dynamics": { "mode": "FOO", )"
                                              R"("agent_insertion_method": "ODS" })")),
        std::runtime_error);
  }
  SUBCASE("The mode selects how OD ids are read") {
    // Node 1 has outgoing streets 1 and 2, node 2 has ingoing street 2
    writeFile(inputDir / "ods.csv", "id;type;weight\n1;O;1.0\n2;D;1.0\n");
    auto const importODs = [&](std::string const& modeField) {
      writeFile(jsonPath,
                makeConfig("",
                           roadNetwork + R"(, "dynamics": { )" + modeField +
                               R"("agent_insertion_method": "RANDOM_ODS", )"
                               R"("importODsFromCSV": { "file": "ods.csv" } })"));
      auto pSimulator{std::make_unique<TrafficSimulator>()};
      pSimulator->importConfig(jsonPath.string());
      return pSimulator;
    };
    auto const sortedIds = [](auto const& weightedIds) {
      std::vector<Id> ids;
      for (auto const& [id, weight] : weightedIds) {
        ids.push_back(id);
      }
      std::ranges::sort(ids);
      return ids;
    };
    SUBCASE("Default: street ids") {
      auto const pSimulator{importODs("")};
      CHECK_EQ(pSimulator->dynamics()->mode(), DynamicsMode::EDGES);
      CHECK_EQ(sortedIds(pSimulator->dynamics()->origins()), std::vector<Id>{1});
      CHECK_EQ(sortedIds(pSimulator->dynamics()->destinations()), std::vector<Id>{2});
    }
    SUBCASE("NODES: node ids") {
      auto const pSimulator{importODs(R"("mode": "NODES", )")};
      CHECK_EQ(pSimulator->dynamics()->mode(), DynamicsMode::NODES);
      CHECK_EQ(sortedIds(pSimulator->dynamics()->origins()), (std::vector<Id>{1, 2}));
      CHECK_EQ(sortedIds(pSimulator->dynamics()->destinations()), std::vector<Id>{2});
    }
  }
  SUBCASE("The intelligent fraction is out of range") {
    CHECK_THROWS_AS(
        importConfig(makeConfig("",
                                roadNetwork + R"(, "dynamics": { )"
                                              R"("intelligent_fraction": 1.5, )"
                                              R"("agent_insertion_method": "ODS" })")),
        std::invalid_argument);
  }
  SUBCASE("Every other agent insertion method is accepted") {
    for (auto const* method :
         {"RANDOM_WEIGHTED_ORIGIN", "CONDITIONAL_RANDOM_ODS", "UNIFORM"}) {
      CHECK_NOTHROW(importConfig(
          makeConfig("",
                     roadNetwork + R"(, "dynamics": { "agent_insertion_method": ")" +
                         method + R"(" })")));
    }
  }

  std::filesystem::remove_all(inputDir);
  std::filesystem::remove_all(outputDir);
  std::filesystem::remove(jsonPath);
}

TEST_CASE("TrafficSimulator - dynamic ODs") {
  SUBCASE("TrafficSimulator - dynamic ODs") {
    auto DATA_FOLDER = std::filesystem::current_path().parent_path() / "test" / "data";
    GIVEN("A TrafficSimulator with a valid road network config") {
      WHEN("JSON config contains a valid dynamic_ods array starting at time 0") {
        // Write a minimal JSON config to a temp file
        auto const configPath = (DATA_FOLDER / "dynamic_ods_valid.json").string();
        TrafficSimulator simulator;
        CHECK_NOTHROW(simulator.importConfig(configPath));
      }

      WHEN("JSON config has dynamic_ods whose first entry time is not 0") {
        auto const configPath = (DATA_FOLDER / "dynamic_ods_bad_time.json").string();
        TrafficSimulator simulator;
        simulator.importConfig(configPath);
        // The throw happens at run-time, not at config-import time
        THEN("Running the simulation throws a std::runtime_error") {
          CHECK_THROWS_AS(simulator.run({10}), std::runtime_error);
          CHECK_THROWS_AS(simulator.run(1, 1, 1), std::runtime_error);
        }
      }

      WHEN("JSON config has both dynamic_ods and importODsFromCSV") {
        auto const configPath = (DATA_FOLDER / "dynamic_ods_and_static.json").string();
        TrafficSimulator simulator;
        // Should not throw — dynamic_ods wins but a warning is logged
        CHECK_NOTHROW(simulator.importConfig(configPath));
      }

      WHEN("dynamic_ods array is missing the 'time' field") {
        auto const configPath = (DATA_FOLDER / "dynamic_ods_missing_time.json").string();
        TrafficSimulator simulator;
        THEN("importConfig throws a std::runtime_error") {
          CHECK_THROWS_AS(simulator.importConfig(configPath), std::runtime_error);
        }
      }

      WHEN("dynamic_ods array is missing the 'file' field") {
        auto const configPath = (DATA_FOLDER / "dynamic_ods_missing_file.json").string();
        TrafficSimulator simulator;
        THEN("importConfig throws a std::runtime_error") {
          CHECK_THROWS_AS(simulator.importConfig(configPath), std::runtime_error);
        }
      }

      WHEN("dynamic_ods contains two updates and we run enough steps to trigger both") {
        // Config schedules:
        //   time 0  → ods_phase1.csv  (origin 0 → dest 2)
        //   time 5  → ods_phase2.csv  (origin 1 → dest 14)
        // Total simulation: 10 steps, 1 agent per step
        auto const configPath = (DATA_FOLDER / "dynamic_ods_two_phases.json").string();
        TrafficSimulator simulator;
        simulator.importConfig(configPath);

        CHECK_NOTHROW(simulator.run({1, 1, 1, 1, 1, 1, 1, 1, 1, 1}));
        CHECK_EQ(simulator.dynamics()->time_step(), 10);
      }

      WHEN("dynamic_ods contains two updates and we run a slow charge") {
        auto const configPath = (DATA_FOLDER / "dynamic_ods_two_phases.json").string();
        TrafficSimulator simulator;
        simulator.importConfig(configPath);
        simulator.setTimeFrame(0, 10);

        CHECK_NOTHROW(simulator.run(1, 1, 5));
        CHECK_EQ(simulator.dynamics()->time_step(), 10);
      }

      WHEN("The OD file referenced in dynamic_ods does not exist") {
        auto const configPath = (DATA_FOLDER / "dynamic_ods_bad_file.json").string();
        TrafficSimulator simulator;
        simulator.importConfig(configPath);

        THEN("Running throws when the missing CSV is loaded") {
          CHECK_THROWS(simulator.run({1, 1, 1}));
        }
      }
    }
  }
}

TEST_CASE("TrafficSimulator slow charge on a saturated network") {
  auto const edgesPath = makeUniquePath("traffic_simulator_saturated_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  TrafficSimulator simulator;
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  auto const capacity{simulator.dynamics()->graph().capacity()};
  simulator.setTimeFrame(0, 100);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::UNIFORM);
  WHEN("Agents are added much faster than the network can hold them") {
    THEN("The run stops at saturation instead of throwing") {
      CHECK_NOTHROW(simulator.run(capacity / 2 + 1, 1, 100));
      CHECK_LT(simulator.dynamics()->time_step(), 100);
      auto const stats{simulator.dynamics()->agentStats()};
      CHECK_LE(stats.nAgents, capacity);
      // The refused insertion is not counted as added
      CHECK_EQ(stats.nAdded, stats.nInserted);
    }
  }
  std::filesystem::remove(edgesPath);
}

TEST_CASE("TrafficSimulator output prefix") {
  auto const outputDir = makeUniqueDirectory("traffic_simulator_output_");
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  TrafficSimulator simulator;
  simulator.setName("traffic_simulator_prefix_test");
  simulator.setOutputPrefix(outputDir.string());
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setSpeedFunction(SpeedFunction::LINEAR, 0.8);
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});

  simulator.saveData(1, true, true, false, false);
  simulator.setTimeFrame(0, 6);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
  simulator.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0});

  auto const roadCsv = outputDir / "road_data.csv";
  auto const avgCsv = outputDir / "avg_stats.csv";

  REQUIRE(std::filesystem::exists(roadCsv));
  REQUIRE(std::filesystem::exists(avgCsv));

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(roadCsv);
  std::filesystem::remove(avgCsv);
  std::filesystem::remove(outputDir);
}

TEST_CASE("TrafficSimulator SQL persistence") {
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  auto const dbPath = makeUniquePath("traffic_simulator_", ".db");
  writeTinyEdgesCsv(edgesPath);
  std::filesystem::remove(dbPath);

  TrafficSimulator simulator;
  simulator.setName("traffic_simulator_sql_test");
  simulator.connectDataBase(dbPath.string());
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setSpeedFunction(SpeedFunction::LINEAR, 0.8);
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});

  simulator.saveData(1, true, true, false, false);
  simulator.setTimeFrame(0, 6);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
  simulator.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0});

  SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
  CHECK(rowCount(db, "edges") == 4);
  CHECK(rowCount(db, "nodes") == 3);
  CHECK(rowCount(db, "road_data") > 0);
  CHECK(rowCount(db, "avg_stats") > 0);

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(dbPath);
  // Remove eventually generated .db-wal and .db-shm files
  std::filesystem::remove(dbPath.string() + "-wal");
  std::filesystem::remove(dbPath.string() + "-shm");
}

TEST_CASE("TrafficSimulator id") {
  TrafficSimulator simulator;
  CHECK(simulator.id() > 0);
  simulator.setId(42);
  CHECK_EQ(simulator.id(), 42);
  CHECK_THROWS_AS(simulator.setId(std::numeric_limits<Id>::max()), std::invalid_argument);
  CHECK_EQ(simulator.id(), 42);
}

TEST_CASE("TrafficSimulator SQL persistence of two simulations in one database") {
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  auto const dbPath = makeUniquePath("traffic_simulator_shared_", ".db");
  writeTinyEdgesCsv(edgesPath);
  std::filesystem::remove(dbPath);

  // Both are created within the same second, so only setId tells them apart
  TrafficSimulator first, second;
  first.setId(1);
  second.setId(2);
  for (auto* pSimulator : {&first, &second}) {
    pSimulator->connectDataBase(dbPath.string());
    pSimulator->importRoadNetwork(edgesPath.string());
    REQUIRE(pSimulator->dynamics() != nullptr);
    pSimulator->dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});
    pSimulator->saveData(1, true, true, false, false);
    pSimulator->setTimeFrame(0, 6);
    pSimulator->setAgentInsertionMethod(AgentInsertionMethod::ODS);
  }
  first.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0});
  second.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0});

  SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
  CHECK(rowCount(db, "simulation_info") == 2);
  for (auto const* table : {"road_data", "avg_stats"}) {
    SQLite::Statement query(
        db, std::string("SELECT COUNT(DISTINCT simulation_id) FROM ") + table);
    REQUIRE(query.executeStep());
    CHECK(query.getColumn(0).getInt() == 2);
  }

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(dbPath);
  std::filesystem::remove(dbPath.string() + "-wal");
  std::filesystem::remove(dbPath.string() + "-shm");
}

TEST_CASE("TrafficSimulator SQL persistence of simulations starting together") {
  // Each simulation has its own connection, as separate processes would
  auto const dbPath = makeUniquePath("traffic_simulator_together_", ".db");
  std::filesystem::remove(dbPath);
  auto const dataDir = std::filesystem::current_path().parent_path() / "test" / "data";
  auto const edgesPath = (dataDir / "manhattan_edges.csv").string();
  auto const nodesPath = (dataDir / "manhattan_nodes.csv").string();

  constexpr std::size_t nSimulations{8};
  std::atomic<std::size_t> nFailures{0};
  std::size_t nEdges{0}, nNodes{0};
  {
    std::latch start{1};
    std::vector<std::jthread> threads;
    for (std::size_t i{0}; i < nSimulations; ++i) {
      threads.emplace_back([&, i] {
        try {
          TrafficSimulator simulator;
          simulator.setId(i + 1);
          start.wait();
          simulator.connectDataBase(dbPath.string());
          simulator.saveData(1, true, true, false, false);
          simulator.importRoadNetwork(edgesPath, nodesPath);
          if (i == 0) {
            nEdges = simulator.dynamics()->graph().nEdges();
            nNodes = simulator.dynamics()->graph().nNodes();
          }
        } catch (std::exception const& e) {
          MESSAGE("Simulation " << i << " failed: " << e.what());
          ++nFailures;
        }
      });
    }
    start.count_down();
  }
  CHECK_EQ(nFailures.load(), 0);

  SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
  CHECK_EQ(static_cast<std::size_t>(rowCount(db, "edges")), nEdges);
  CHECK_EQ(static_cast<std::size_t>(rowCount(db, "nodes")), nNodes);
  CHECK_EQ(static_cast<std::size_t>(rowCount(db, "simulation_info")), nSimulations);

  std::filesystem::remove(dbPath);
  std::filesystem::remove(dbPath.string() + "-wal");
  std::filesystem::remove(dbPath.string() + "-shm");
}

TEST_CASE("TrafficSimulator CSV persistence") {
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  TrafficSimulator simulator;
  simulator.setName("traffic_simulator_csv_test");
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setSpeedFunction(SpeedFunction::LINEAR, 0.8);
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});

  simulator.saveData(1, true, true, false, false);
  simulator.setTimeFrame(0, 6);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
  simulator.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0});

  auto const baseName = std::to_string(static_cast<std::uint64_t>(simulator.id())) +
                        "_traffic_simulator_csv_test";
  auto const roadCsv = std::filesystem::current_path() / (baseName + "_road_data.csv");
  auto const avgCsv = std::filesystem::current_path() / (baseName + "_avg_stats.csv");

  REQUIRE(std::filesystem::exists(roadCsv));
  REQUIRE(std::filesystem::exists(avgCsv));

  {
    std::ifstream roadFile(roadCsv);
    REQUIRE(roadFile.is_open());
    std::string header;
    REQUIRE(std::getline(roadFile, header));
    CHECK_EQ(header,
             "datetime;time_step;street_id;coil;density_vpk;avg_speed_kph;std_speed_kph;"
             "n_observations;counts;queue_length");
  }

  {
    std::ifstream avgFile(avgCsv);
    REQUIRE(avgFile.is_open());
    std::string header;
    REQUIRE(std::getline(avgFile, header));
    CHECK_EQ(header,
             "datetime;time_step;n_ghost_agents;n_agents;mean_speed_kph;std_speed_kph;"
             "mean_density_vpk;std_density_vpk;mean_travel_time_s;mean_queue_length");
  }

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(roadCsv);
  std::filesystem::remove(avgCsv);
}

TEST_CASE("TrafficSimulator CSV writer semantics") {
  // The CSV artifacts are written with csv::DelimWriter over an appended stream, so
  // two properties matter: the header must be written once for the whole run, and a
  // field holding the separator must be escaped instead of corrupting the row.
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  TrafficSimulator simulator;
  simulator.setName("traffic_simulator_writer_test");
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setSpeedFunction(SpeedFunction::LINEAR, 0.8);
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});
  simulator.dynamics()->graph().edge(0).enableCounter("coil;with;separators");

  // Saving every step means several appends to the same file.
  simulator.saveData(1, false, true, false, false);
  simulator.setTimeFrame(0, 6);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
  simulator.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0});

  auto const baseName = std::to_string(static_cast<std::uint64_t>(simulator.id())) +
                        "_traffic_simulator_writer_test";
  auto const roadCsv = std::filesystem::current_path() / (baseName + "_road_data.csv");
  REQUIRE(std::filesystem::exists(roadCsv));

  std::string const expectedHeader{
      "datetime;time_step;street_id;coil;density_vpk;avg_speed_kph;std_speed_kph;"
      "n_observations;counts;queue_length"};

  SUBCASE("The header is written exactly once for the whole run") {
    std::ifstream file(roadCsv);
    REQUIRE(file.is_open());
    std::size_t nHeaders{0}, nLines{0};
    std::string line;
    while (std::getline(file, line)) {
      if (line == expectedHeader) {
        ++nHeaders;
      }
      ++nLines;
    }
    CHECK_EQ(nHeaders, 1);
    // One header plus at least one flush of the four streets.
    CHECK_GT(nLines, 4);
  }

  SUBCASE("A field containing the separator is quoted and round-trips") {
    csv::CSVFormat format;
    format.delimiter(';');
    csv::CSVReader reader(roadCsv.string(), format);
    std::size_t nCoilRows{0};
    for (auto const& row : reader) {
      // Escaping is what keeps the row parseable: without it the coil name would
      // spill into the neighbouring columns.
      REQUIRE_EQ(row.size(), 10);
      auto const coil = row["coil"].get<std::string>();
      if (!coil.empty()) {
        CHECK_EQ(coil, "coil;with;separators");
        CHECK_EQ(row["street_id"].get<Id>(), 0);
        ++nCoilRows;
      }
    }
    CHECK_GT(nCoilRows, 0);
  }

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(roadCsv);
}

TEST_CASE("TrafficSimulator SQL turn counts persistence") {
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  auto const dbPath = makeUniquePath("traffic_simulator_", ".db");
  writeTinyEdgesCsv(edgesPath);
  std::filesystem::remove(dbPath);

  TrafficSimulator simulator;
  spdlog::set_level(spdlog::level::trace);
  simulator.setName("traffic_simulator_turn_counts_sql_test");
  simulator.connectDataBase(dbPath.string());
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setSpeedFunction(SpeedFunction::LINEAR, 0.8);
  // Route agents from node 0 to node 2: they must cross both edges.
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 3, 1.0}});

  // 4th flag = save turn counts
  simulator.saveData(1, false, false, false, false, true);
  simulator.setTimeFrame(0, 10);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
  // Insert one agent at t=0, then idle.
  simulator.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0, 0, 0, 0, 0});
  spdlog::set_level(spdlog::level::info);

  SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
  spdlog::info("Turn counts table row count: {}", rowCount(db, "turn_counts"));
  spdlog::info(dbPath.string());

  // Table must exist.
  CHECK(db.tableExists("turn_counts"));
  CHECK(rowCount(db, "turn_counts") > 0);

  // At least one turn event: edge 0 → edge 1.
  // Take all rows with source_edge_id = 0 and target_edge_id = 1, sum counts.
  {
    SQLite::Statement q(db,
                        "SELECT SUM(counts) FROM turn_counts WHERE source_edge_id = 0 "
                        "AND target_edge_id = 2");
    REQUIRE(q.executeStep());
    CHECK(q.getColumn(0).getInt64() == 1);
  }

  // Every row must reference valid, distinct edge IDs.
  {
    SQLite::Statement q(db, "SELECT source_edge_id, target_edge_id FROM turn_counts");
    while (q.executeStep()) {
      CHECK_NE(q.getColumn(0).getInt64(), q.getColumn(1).getInt64());
    }
  }

  // Counts must be positive.
  {
    SQLite::Statement q(db, "SELECT counts FROM turn_counts");
    while (q.executeStep()) {
      CHECK(q.getColumn(0).getInt64() > 0);
    }
  }

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(dbPath);
  std::filesystem::remove(dbPath.string() + "-wal");
  std::filesystem::remove(dbPath.string() + "-shm");
}

TEST_CASE("TrafficSimulator CSV turn counts persistence") {
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  TrafficSimulator simulator;
  simulator.setName("traffic_simulator_turn_counts_csv_test");
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setSpeedFunction(SpeedFunction::LINEAR, 0.8);
  // Route agents from edge 0 to edge 3 so that they actually turn (0 -> 2). With
  // destination edge 1 the agent arrives at that edge's source node and is removed
  // without ever turning, so no turn event would be recorded at all.
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 3, 1.0}});

  // 4th flag = save turn counts
  simulator.saveData(1, false, false, false, false, true);
  simulator.setTimeFrame(0, 10);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
  simulator.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0, 0, 0, 0, 0});

  auto const baseName = std::to_string(static_cast<std::uint64_t>(simulator.id())) +
                        "_traffic_simulator_turn_counts_csv_test";
  auto const turnCountsCsv =
      std::filesystem::current_path() / (baseName + "_turn_counts.csv");

  // The linear network must have generated at least one turn event.
  REQUIRE(std::filesystem::exists(turnCountsCsv));

  {
    std::ifstream tcFile(turnCountsCsv);
    REQUIRE(tcFile.is_open());

    // Header row.
    std::string header;
    REQUIRE(std::getline(tcFile, header));
    CHECK_EQ(header, "datetime;time_step;source_edge_id;target_edge_id;counts");

    // At least one data row must follow.
    std::string dataRow;
    REQUIRE(std::getline(tcFile, dataRow));
    CHECK_FALSE(dataRow.empty());

    // The data row must contain 5 semicolon-separated fields.
    auto fieldCount = std::count(dataRow.begin(), dataRow.end(), ';');
    CHECK_EQ(fieldCount, 4);  // 4 delimiters → 5 fields
  }

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(turnCountsCsv);
}
TEST_CASE("TrafficSimulator run validation") {
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  SUBCASE("Running without a road network throws") {
    TrafficSimulator simulator;
    CHECK_THROWS_AS(simulator.run(std::vector<std::size_t>{1}), std::runtime_error);
    CHECK_THROWS_AS(simulator.run(1, 1, 1), std::runtime_error);
  }
  SUBCASE("Invalid schedules throw") {
    TrafficSimulator simulator;
    simulator.importRoadNetwork(edgesPath.string());
    simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});
    CHECK_THROWS_AS(simulator.run(std::vector<std::size_t>{}), std::runtime_error);
    CHECK_THROWS_AS(simulator.run(std::vector<std::size_t>{1}, 0), std::invalid_argument);
    CHECK_THROWS_AS(simulator.run(1, 0, 1), std::invalid_argument);
    CHECK_THROWS_AS(simulator.run(1, 1, 0), std::invalid_argument);

    simulator.setTimeFrame(10, 16);
    // An end time not after the init time is ignored, leaving end (16) < init (20)
    simulator.setTimeFrame(20, 20);
    CHECK_EQ(simulator.endTime(), 16);
    CHECK_THROWS_AS(simulator.run(std::vector<std::size_t>{1}), std::runtime_error);
    CHECK_THROWS_AS(simulator.run(1, 1, 1), std::runtime_error);
  }

  std::filesystem::remove(edgesPath);
}

TEST_CASE("TrafficSimulator run schedule") {
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  TrafficSimulator simulator;
  simulator.setName("traffic_simulator_schedule_test");
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);

  SUBCASE("An explicit insertion delta time overrides the end time") {
    simulator.setTimeFrame(0, 100);
    simulator.run(std::vector<std::size_t>{1, 1}, 3);
    CHECK_EQ(simulator.endTime(), 6);
    CHECK_EQ(simulator.dynamics()->time_step(), 6);
  }
  SUBCASE("A saving interval of 0 saves a single snapshot") {
    // 7 steps for 2 insertions: the delta time is 3 and step 6 exceeds the schedule
    simulator.setTimeFrame(0, 7);
    simulator.saveData(0, true);
    simulator.run(std::vector<std::size_t>{1, 1});
    CHECK_EQ(simulator.dynamics()->time_step(), 7);

    auto const avgCsv = std::filesystem::current_path() /
                        (std::to_string(static_cast<std::uint64_t>(simulator.id())) +
                         "_traffic_simulator_schedule_test_avg_stats.csv");
    REQUIRE(std::filesystem::exists(avgCsv));
    std::ifstream avgFile(avgCsv);
    std::size_t nLines{0};
    for (std::string line; std::getline(avgFile, line);) {
      ++nLines;
    }
    CHECK_EQ(nLines, 2);  // header + one snapshot
    avgFile.close();
    std::filesystem::remove(avgCsv);
  }

  SUBCASE("Scheduled street status changes are made during the run, in time order") {
    simulator.setTimeFrame(0, 5);
    simulator.scheduleStreetStatusByName(3, "edge_3", RoadStatus::OPEN);
    simulator.scheduleStreetStatusById(1, {2, 3}, RoadStatus::CLOSED);
    // After the end of the run
    simulator.scheduleStreetStatusById(10, {0}, RoadStatus::CLOSED);
    simulator.run(std::vector<std::size_t>{1});
    auto const& network{simulator.dynamics()->graph()};
    CHECK_EQ(network.edge(2).roadStatus(), RoadStatus::CLOSED);
    CHECK_EQ(network.edge(3).roadStatus(), RoadStatus::OPEN);
    CHECK_EQ(network.edge(0).roadStatus(), RoadStatus::OPEN);
  }
  SUBCASE("An unknown scheduled street id stops the run before it starts") {
    simulator.setTimeFrame(0, 5);
    simulator.scheduleStreetStatusById(3, {2, 999}, RoadStatus::CLOSED);
    CHECK_THROWS_AS(simulator.run(std::vector<std::size_t>{1}), std::out_of_range);
    CHECK_THROWS_AS(simulator.run(1, 1, 1), std::out_of_range);
    CHECK_EQ(simulator.dynamics()->time_step(), 0);
    CHECK_EQ(simulator.dynamics()->graph().edge(2).roadStatus(), RoadStatus::OPEN);
  }

  std::filesystem::remove(edgesPath);
}

TEST_CASE("TrafficSimulator slow charge with travel and agent data") {
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  TrafficSimulator simulator;
  simulator.setName("traffic_simulator_slow_charge_test");
  simulator.importRoadNetwork(edgesPath.string());
  REQUIRE(simulator.dynamics() != nullptr);
  simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 3, 1.0}});

  simulator.saveData(5, false, false, true, true);
  simulator.setTimeFrame(0, 20);
  simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
  // One agent at t=0, then insertions every 2 steps, checked every 4 steps
  simulator.run(1, 2, 4);

  CHECK_EQ(simulator.dynamics()->time_step(), 20);
  auto const [nAdded, nInserted, nArrived, nKilled, nRemaining, nRerouted] =
      simulator.dynamics()->agentStats();
  CHECK_GE(nAdded, 10);
  CHECK_GT(nArrived, 0);

  auto const baseName = std::to_string(static_cast<std::uint64_t>(simulator.id())) +
                        "_traffic_simulator_slow_charge_test";
  auto const travelCsv =
      std::filesystem::current_path() / (baseName + "_travel_data.csv");
  auto const agentCsv = std::filesystem::current_path() / (baseName + "_agent_data.csv");
  REQUIRE(std::filesystem::exists(travelCsv));
  REQUIRE(std::filesystem::exists(agentCsv));
  CHECK_EQ(firstLine(travelCsv), "datetime;time_step;distance_m;travel_time_s");
  CHECK_EQ(firstLine(agentCsv), "agent_id;edge_id;time_step_in;time_step_out");

  std::filesystem::remove(edgesPath);
  std::filesystem::remove(travelCsv);
  std::filesystem::remove(agentCsv);
}

namespace {
  void removeDatabase(std::filesystem::path const& dbPath) {
    std::filesystem::remove(dbPath);
    std::filesystem::remove(dbPath.string() + "-wal");
    std::filesystem::remove(dbPath.string() + "-shm");
  }

  std::int64_t queryInt(SQLite::Database& db, std::string const& sql) {
    SQLite::Statement query(db, sql);
    REQUIRE(query.executeStep());
    return query.getColumn(0).getInt64();
  }

  /// @brief Run a short simulation saving street data and average stats in the database
  void runSavingSimulation(TrafficSimulator& simulator,
                           std::filesystem::path const& dbPath,
                           std::filesystem::path const& edgesPath) {
    simulator.connectDataBase(dbPath.string());
    simulator.importRoadNetwork(edgesPath.string());
    REQUIRE(simulator.dynamics() != nullptr);
    simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});
    simulator.saveData(1, true, true, false, false);
    simulator.setTimeFrame(0, 6);
    simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
    simulator.run(std::vector<std::size_t>{1, 0, 0, 0, 0, 0});
  }

  /// @brief Turn a database written by runSavingSimulation into the layout before
  ///   versioning (version 1), as an older dsf wrote it
  void downgradeToV1(std::filesystem::path const& dbPath) {
    SQLite::Database db(dbPath.string(), SQLite::OPEN_READWRITE);
    db.exec(R"sql(
      DROP VIEW road_data_view;
      DROP VIEW avg_stats_view;
      CREATE TABLE edges_v1 (id INTEGER PRIMARY KEY, source INTEGER NOT NULL,
        target INTEGER NOT NULL, length REAL NOT NULL, maxspeed REAL NOT NULL, name TEXT,
        nlanes INTEGER NOT NULL, coilcode TEXT, geometry TEXT NOT NULL);
      INSERT INTO edges_v1 SELECT id, source, target, length, maxspeed, name, nlanes,
        coilcode, geometry FROM edges;
      DROP TABLE edges;
      ALTER TABLE edges_v1 RENAME TO edges;
      CREATE TABLE nodes_v1 (id INTEGER PRIMARY KEY, type TEXT, geometry TEXT);
      INSERT INTO nodes_v1 SELECT id, type, geometry FROM nodes;
      DROP TABLE nodes;
      ALTER TABLE nodes_v1 RENAME TO nodes;
      CREATE TABLE simulation_info_v1 (id INTEGER PRIMARY KEY, name TEXT, init_time TEXT,
        end_time TEXT, agent_insertion_method TEXT);
      INSERT INTO simulation_info_v1 SELECT id, name, init_time, end_time,
        agent_insertion_method FROM simulation_info;
      DROP TABLE simulation_info;
      ALTER TABLE simulation_info_v1 RENAME TO simulation_info;
      CREATE TABLE road_data_v1 (id INTEGER PRIMARY KEY AUTOINCREMENT,
        simulation_id INTEGER NOT NULL, datetime TEXT NOT NULL, time_step INTEGER NOT NULL,
        street_id INTEGER NOT NULL, coil TEXT, density_vpk REAL, avg_speed_kph REAL,
        std_speed_kph REAL, n_observations INTEGER, counts INTEGER, queue_length INTEGER);
      INSERT INTO road_data_v1 SELECT id, simulation_id, '1970-01-01 00:00:00', time_step,
        street_id, NULL, density_vpk, avg_speed_kph, std_speed_kph, n_observations, counts,
        queue_length FROM road_data;
      DROP TABLE road_data;
      ALTER TABLE road_data_v1 RENAME TO road_data;
      PRAGMA user_version = 0;
    )sql");
  }
}  // namespace

TEST_CASE("TrafficSimulator SQL layout") {
  auto const edgesPath = makeUniquePath("traffic_simulator_layout_edges_", ".csv");
  auto const dbPath = makeUniquePath("traffic_simulator_layout_", ".db");
  writeTinyEdgesCsv(edgesPath);
  removeDatabase(dbPath);

  SUBCASE("A new database gets the current layout version and the dsf version") {
    TrafficSimulator simulator;
    runSavingSimulation(simulator, dbPath, edgesPath);
    SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
    CHECK_EQ(queryInt(db, "PRAGMA user_version"), DB_SCHEMA_VERSION);
    SQLite::Statement info(db, "SELECT dsf_version, network_id FROM simulation_info");
    REQUIRE(info.executeStep());
    CHECK_EQ(info.getColumn(0).getString(), std::string(DSF_VERSION));
    CHECK_EQ(info.getColumn(1).getInt64(), simulator.networkId());
    CHECK_GE(simulator.networkId(), 0);
    // The views give back the columns the tables no longer store
    CHECK_EQ(queryInt(db, "SELECT COUNT(*) FROM road_data_view WHERE datetime IS NULL"),
             0);
    CHECK_EQ(queryInt(db, "SELECT COUNT(*) FROM road_data_view"),
             rowCount(db, "road_data"));
    CHECK_EQ(queryInt(db, "SELECT COUNT(*) FROM avg_stats_view"),
             rowCount(db, "avg_stats"));
    // The datetime of the first step is the initial time, as the simulator writes it
    SQLite::Statement datetime(db,
                               "SELECT datetime FROM avg_stats_view WHERE time_step = 0");
    REQUIRE(datetime.executeStep());
    CHECK_EQ(datetime.getColumn(0).getString(), simulator.strInitTime());
    CHECK_EQ(queryInt(db,
                      "SELECT unixepoch(v.datetime) - unixepoch(s.init_time) "
                      "FROM avg_stats_view v JOIN simulation_info s "
                      "ON s.id = v.simulation_id WHERE v.time_step = 5"),
             5);
    SQLite::Statement indexes(
        db, "SELECT COUNT(*) FROM sqlite_master WHERE type = 'index' AND name LIKE ?");
    indexes.bind(1, "%_simulation_idx");
    REQUIRE(indexes.executeStep());
    CHECK_EQ(indexes.getColumn(0).getInt(), 2);  // road_data and avg_stats
  }

  SUBCASE("The network id depends on the network, not on the order of its rows") {
    auto const shuffledPath =
        makeUniquePath("traffic_simulator_layout_shuffled_", ".csv");
    writeFile(shuffledPath,
              "id;source;target;length;maxspeed;name;type;nlanes\n"
              "3;2;1;13.8888888889;50;edge_3;residential;1\n"
              "1;1;0;13.8888888889;50;edge_1;residential;1\n"
              "2;1;2;13.8888888889;50;edge_2;residential;1\n"
              "0;0;1;13.8888888889;50;edge_0;residential;1\n");
    TrafficSimulator first, second;
    CHECK_THROWS_AS(static_cast<void>(first.networkId()), std::runtime_error);
    first.importRoadNetwork(edgesPath.string());
    second.importRoadNetwork(shuffledPath.string());
    CHECK_EQ(first.networkId(), second.networkId());
    second.dynamics()->graph().changeStreetNLanesById(0, 2);
    CHECK_NE(first.networkId(), second.networkId());
    std::filesystem::remove(shuffledPath);
  }

  SUBCASE("Simulations on the same network share it, on different networks keep theirs") {
    auto const fastEdgesPath = makeUniquePath("traffic_simulator_layout_fast_", ".csv");
    writeFile(fastEdgesPath,
              "id;source;target;length;maxspeed;name;type;nlanes\n"
              "0;0;1;13.8888888889;70;edge_0;residential;1\n"
              "1;1;0;13.8888888889;50;edge_1;residential;1\n"
              "2;1;2;13.8888888889;50;edge_2;residential;1\n"
              "3;2;1;13.8888888889;50;edge_3;residential;1\n");
    TrafficSimulator first, second, third;
    first.setId(1);
    second.setId(2);
    third.setId(3);
    runSavingSimulation(first, dbPath, edgesPath);
    runSavingSimulation(second, dbPath, edgesPath);
    runSavingSimulation(third, dbPath, fastEdgesPath);
    CHECK_EQ(first.networkId(), second.networkId());
    CHECK_NE(first.networkId(), third.networkId());

    SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
    CHECK_EQ(rowCount(db, "edges"), 8);
    CHECK_EQ(rowCount(db, "nodes"), 6);
    CHECK_EQ(queryInt(db, "SELECT COUNT(DISTINCT network_id) FROM simulation_info"), 2);
    // Every street row finds its street in the network of its simulation
    CHECK_EQ(
        queryInt(db,
                 "SELECT COUNT(*) FROM road_data r "
                 "JOIN simulation_info s ON s.id = r.simulation_id "
                 "JOIN edges e ON e.network_id = s.network_id AND e.id = r.street_id"),
        rowCount(db, "road_data"));
    CHECK_EQ(
        queryInt(db,
                 "SELECT DISTINCT ROUND(e.maxspeed * 3.6) FROM road_data r "
                 "JOIN simulation_info s ON s.id = r.simulation_id "
                 "JOIN edges e ON e.network_id = s.network_id AND e.id = r.street_id "
                 "WHERE r.simulation_id = 3 AND r.street_id = 0"),
        70);
    std::filesystem::remove(fastEdgesPath);
  }

  SUBCASE("A database without a version is migrated") {
    std::int64_t networkId{0};
    std::int64_t nRoadRows{0};
    {
      TrafficSimulator old;
      old.setId(1);
      runSavingSimulation(old, dbPath, edgesPath);
      networkId = old.networkId();
    }
    downgradeToV1(dbPath);
    {
      SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
      nRoadRows = rowCount(db, "road_data");
      REQUIRE_GT(nRoadRows, 0);
    }

    SUBCASE("by one simulation") {
      TrafficSimulator simulator;
      simulator.setId(2);
      runSavingSimulation(simulator, dbPath, edgesPath);
    }
    SUBCASE("by simulations connecting together") {
      constexpr std::size_t nSimulations{4};
      std::atomic<std::size_t> nFailures{0};
      std::latch start{1};
      {
        std::vector<std::jthread> threads;
        for (std::size_t i{0}; i < nSimulations; ++i) {
          threads.emplace_back([&, i] {
            try {
              TrafficSimulator simulator;
              simulator.setId(i + 2);
              start.wait();
              simulator.connectDataBase(dbPath.string());
              simulator.importRoadNetwork(edgesPath.string());
            } catch (std::exception const& e) {
              MESSAGE("Simulation " << i << " failed: " << e.what());
              ++nFailures;
            }
          });
        }
        start.count_down();
      }
      CHECK_EQ(nFailures.load(), 0);
    }

    SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
    CHECK_EQ(queryInt(db, "PRAGMA user_version"), DB_SCHEMA_VERSION);
    // The stored network gets the id the same network has now, so it is not stored again
    CHECK_EQ(rowCount(db, "edges"), 4);
    CHECK_EQ(rowCount(db, "nodes"), 3);
    CHECK_EQ(queryInt(db, "SELECT MIN(network_id) FROM edges"), networkId);
    CHECK_EQ(queryInt(db, "SELECT MAX(network_id) FROM edges"), networkId);
    CHECK_EQ(queryInt(db, "SELECT network_id FROM simulation_info WHERE id = 1"),
             networkId);
    CHECK_EQ(queryInt(db, "SELECT COUNT(*) FROM road_data WHERE simulation_id = 1"),
             nRoadRows);
    CHECK_FALSE(db.tableExists("road_data_old"));
    // The rebuilt tables get their indexes back
    CHECK_EQ(queryInt(db,
                      "SELECT COUNT(*) FROM sqlite_master WHERE type = 'index' "
                      "AND tbl_name IN ('road_data', 'avg_stats') "
                      "AND name LIKE '%_simulation_idx'"),
             2);
    CHECK_EQ(queryInt(db,
                      "SELECT COUNT(*) FROM pragma_table_info('road_data') "
                      "WHERE name IN ('datetime', 'coil')"),
             0);
    CHECK_EQ(queryInt(db, "SELECT COUNT(*) FROM road_data_view WHERE simulation_id = 1"),
             nRoadRows);
  }

  SUBCASE("A database with a newer layout is refused") {
    {
      SQLite::Database db(dbPath.string(), SQLite::OPEN_READWRITE | SQLite::OPEN_CREATE);
      db.exec(std::format("PRAGMA user_version = {}", DB_SCHEMA_VERSION + 1));
    }
    TrafficSimulator simulator;
    CHECK_THROWS_AS(simulator.connectDataBase(dbPath.string()), std::runtime_error);
    CHECK(simulator.database() == nullptr);
  }

  SUBCASE("Scheduled street status changes are stored when they are made") {
    TrafficSimulator simulator;
    // A repeated id gives one row
    simulator.scheduleStreetStatusById(2, {3, 2, 3}, RoadStatus::CLOSED);
    simulator.scheduleStreetStatusByName(4, "edge_3", RoadStatus::OPEN);
    runSavingSimulation(simulator, dbPath, edgesPath);

    SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
    SQLite::Statement rows(
        db, "SELECT time_step, street_id, status FROM street_status ORDER BY id");
    std::vector<std::tuple<std::int64_t, std::int64_t, std::string>> stored;
    while (rows.executeStep()) {
      stored.emplace_back(rows.getColumn(0).getInt64(),
                          rows.getColumn(1).getInt64(),
                          rows.getColumn(2).getString());
    }
    CHECK_EQ(stored,
             std::vector<std::tuple<std::int64_t, std::int64_t, std::string>>{
                 {2, 2, "closed"}, {2, 3, "closed"}, {4, 3, "open"}});
    CHECK_EQ(rowCount(db, "street_status_view"), 3);
  }

  removeDatabase(dbPath);
  std::filesystem::remove(edgesPath);
}

TEST_CASE("TrafficSimulator street speed standard deviation") {
  // The standard deviation of the speeds on a street is the sample one: it needs two
  // observations, and is stored as NULL (an empty CSV field) with one
  auto const edgesPath = makeUniquePath("traffic_simulator_edges_", ".csv");
  writeTinyEdgesCsv(edgesPath);

  auto const run = [&edgesPath](TrafficSimulator& simulator) {
    simulator.importRoadNetwork(edgesPath.string());
    REQUIRE(simulator.dynamics() != nullptr);
    simulator.dynamics()->setODs(std::vector<dsf::mobility::ODEntry>{{0, 1, 1.0}});
    simulator.saveData(5, true, true, false, false);
    simulator.setTimeFrame(0, 15);
    simulator.setAgentInsertionMethod(AgentInsertionMethod::ODS);
    // Three agents cross the street before the first saving, one before the last
    simulator.run(std::vector<std::size_t>{1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0});
  };

  SUBCASE("SQL") {
    auto const dbPath = makeUniquePath("traffic_simulator_std_", ".db");
    removeDatabase(dbPath);
    {
      TrafficSimulator simulator;
      simulator.connectDataBase(dbPath.string());
      run(simulator);
    }
    {
      SQLite::Database db(dbPath.string(), SQLite::OPEN_READONLY);
      auto const count = [&db](std::string const& where) {
        return queryInt(db, "SELECT COUNT(*) FROM road_data WHERE " + where);
      };
      CHECK_GT(count("n_observations = 1"), 0);
      CHECK_EQ(count("n_observations = 1 AND avg_speed_kph IS NULL"), 0);
      CHECK_EQ(count("n_observations = 1 AND std_speed_kph IS NOT NULL"), 0);
      CHECK_GT(count("n_observations > 1"), 0);
      CHECK_EQ(count("n_observations > 1 AND std_speed_kph IS NULL"), 0);
      CHECK_EQ(count("n_observations = 0 AND "
                     "(avg_speed_kph IS NOT NULL OR std_speed_kph IS NOT NULL)"),
               0);
      // The network average keeps its standard deviation, whatever the observations
      CHECK_GT(
          queryInt(db, "SELECT COUNT(*) FROM avg_stats WHERE mean_speed_kph IS NOT NULL"),
          0);
      CHECK_EQ(queryInt(db,
                        "SELECT COUNT(*) FROM avg_stats WHERE mean_speed_kph IS NOT NULL "
                        "AND std_speed_kph IS NULL"),
               0);
    }
    removeDatabase(dbPath);
  }

  SUBCASE("CSV") {
    auto const outputDir = makeUniqueDirectory("traffic_simulator_std_");
    TrafficSimulator simulator;
    simulator.setOutputPrefix(outputDir.string());
    run(simulator);

    csv::CSVFormat format;
    format.delimiter(';');
    csv::CSVReader reader((outputDir / "road_data.csv").string(), format);
    std::size_t nSingle{0}, nSeveral{0};
    for (auto const& row : reader) {
      auto const nObservations{row["n_observations"].get<std::size_t>()};
      auto const stdSpeed{row["std_speed_kph"].get<std::string>()};
      if (nObservations == 1) {
        CHECK_FALSE(row["avg_speed_kph"].get<std::string>().empty());
        CHECK(stdSpeed.empty());
        ++nSingle;
      } else if (nObservations > 1) {
        CHECK_FALSE(stdSpeed.empty());
        ++nSeveral;
      }
    }
    CHECK_GT(nSingle, 0);
    CHECK_GT(nSeveral, 0);
    std::filesystem::remove_all(outputDir);
  }

  std::filesystem::remove(edgesPath);
}
