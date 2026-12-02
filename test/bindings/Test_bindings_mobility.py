import itertools
import sqlite3
from pathlib import Path

import pytest

from dsf import mobility


def _write_tiny_edges_csv(file_path: Path) -> None:
    file_path.write_text(
        "id;source;target;length;maxspeed;name;type;nlanes\n"
        "0;0;1;13.8888888889;50;edge_0;residential;1\n"
        "1;1;0;13.8888888889;50;edge_1;residential;1\n"
    )


def test_traffic_simulator_configuration():
    simulator = mobility.TrafficSimulator()

    assert simulator.dynamics() is None

    simulator.setName("traffic simulator test")
    simulator.setTimeFrame(10, 16)

    assert simulator.id() > 0
    simulator.setId(7)
    assert simulator.id() == 7
    assert simulator.initTime() == 10
    assert simulator.endTime() == 16
    assert simulator.name() == "traffic simulator test"
    assert simulator.safeName() == "traffic_simulator_test"


def test_traffic_simulator_import_counts(manhattan_edges_path, manhattan_nodes_path):
    simulator = mobility.TrafficSimulator()
    simulator.importRoadNetwork(str(manhattan_edges_path), str(manhattan_nodes_path))

    dynamics = simulator.dynamics()

    assert dynamics is not None
    assert dynamics.graph().nNodes() == 120
    assert dynamics.graph().nEdges() == 436


def test_dynamics_edge_weight_and_route_algorithm(dynamics):
    dynamics.setEdgeWeight("length")
    dynamics.setEdgeWeight("uniform")
    dynamics.setEdgeWeight("datt", 0.1)
    dynamics.setEdgeWeight("datt", distanceCost=0.05)
    with pytest.raises(ValueError):
        dynamics.setEdgeWeight("datt", -0.1)
    dynamics.setPathRandomness(0.3)
    dynamics.setPathRandomness(sigma=0.0)
    with pytest.raises(ValueError):
        dynamics.setPathRandomness(-0.1)
    dynamics.setRouteAlgorithm(mobility.RouteAlgorithm.DIJKSTRA)
    dynamics.setRouteAlgorithm(mobility.RouteAlgorithm.ASTAR)
    dynamics.setDestinations([1])


def test_dynamics_router_plans_routes(dynamics):
    router = dynamics.router()
    assert router.isBuilt()
    assert router.nEdges() == 436
    assert router.hasHeuristic()
    assert router.algorithm() == mobility.RouteAlgorithm.ASTAR
    dynamics.setRouteAlgorithm(mobility.RouteAlgorithm.DIJKSTRA)
    assert router.algorithm() == mobility.RouteAlgorithm.DIJKSTRA
    dynamics.setEdgeWeight("datt", 0.05)
    assert router.distanceCost() == pytest.approx(0.05)

    # From node 0 to a street on the opposite corner of the grid
    goal = 434
    route = router.routeFromNode(0, goal)
    assert len(route) > 1
    assert route[-1] == goal
    assert router.route(route[0], route[0]) == [route[0]]
    # The grid has many tied routes: compare costs, not streets
    from_street = router.route(route[0], goal)
    assert from_street[0] == route[0] and from_street[-1] == goal
    assert router.routeCost(from_street) == pytest.approx(router.routeCost(route))
    assert all(router.isTurnAllowed(a, b) for a, b in itertools.pairwise(route))
    with pytest.raises(IndexError):
        router.route(route[0], 123456)

    dijkstra_cost = router.routeCost(route)
    dynamics.setRouteAlgorithm(mobility.RouteAlgorithm.ASTAR)
    astar = router.routeFromNode(0, goal, mobility.RouteWeights.FREE_FLOW)
    assert router.routeCost(astar) == pytest.approx(dijkstra_cost)
    assert router.routeFromNode(0, goal, mobility.RouteWeights.CURRENT)[-1] == goal


def test_router_path_randomness(dynamics):
    router = dynamics.router()
    goal = 434
    assert mobility.Router.noise(7, goal, 0.0) == 1.0
    assert mobility.Router.noise(7, goal, 0.3) == mobility.Router.noise(7, goal, 0.3)

    optimum = router.routeFromNode(0, goal)
    best_cost = router.routeCost(optimum)
    assert all(
        router.routeFromNode(0, goal, agentKey=key) == optimum for key in range(20)
    )

    dynamics.setPathRandomness(0.5)
    assert router.pathRandomness() == pytest.approx(0.5)
    routes = {tuple(router.routeFromNode(0, goal, agentKey=key)) for key in range(50)}
    assert len(routes) > 1
    assert router.routeFromNode(0, goal, agentKey=3) == router.routeFromNode(
        0, goal, agentKey=3
    )

    dynamics.setPathRandomness(0.0)
    for route in routes:
        assert route[-1] == goal
        assert router.routeCost(list(route)) >= best_cost - 1e-9


def test_road_network_betweenness_takes_a_weight(dynamics):
    graph = dynamics.graph()
    graph.computeEdgeBetweennessCentralities("length")
    assert len(graph.edgeBetweennessCentralities()) == graph.nEdges()


def test_road_network_sets_the_status_of_several_streets(dynamics):
    graph = dynamics.graph()
    street_ids = [0, 1]
    graph.setStreetStatusById(street_ids, mobility.RoadStatus.CLOSED)
    assert all(
        graph.edge(street_id).roadStatus() == mobility.RoadStatus.CLOSED
        for street_id in street_ids
    )
    # An unknown id changes nothing
    with pytest.raises(IndexError):
        graph.setStreetStatusById([street_ids[0], 10**9], mobility.RoadStatus.OPEN)
    assert graph.edge(street_ids[0]).roadStatus() == mobility.RoadStatus.CLOSED
    graph.setStreetStatusById(street_ids[0], mobility.RoadStatus.OPEN)
    assert graph.edge(street_ids[0]).roadStatus() == mobility.RoadStatus.OPEN


def test_traffic_simulator_scheduled_street_status(tmp_path):
    edges_path = tmp_path / "tiny_edges.csv"
    _write_tiny_edges_csv(edges_path)

    simulator = mobility.TrafficSimulator()
    simulator.importRoadNetwork(str(edges_path))
    dynamics = simulator.dynamics()
    dynamics.setODs([(0, 1, 1.0)])
    simulator.setTimeFrame(0, 4)
    simulator.setAgentInsertionMethod(mobility.AgentInsertionMethod.ODS)
    simulator.scheduleStreetStatusById(1, [0], mobility.RoadStatus.CLOSED)
    simulator.scheduleStreetStatusByName(2, "edge_0", mobility.RoadStatus.OPEN)
    simulator.scheduleStreetStatusByName(3, "edge_1", mobility.RoadStatus.CLOSED)
    simulator.run([1])

    graph = dynamics.graph()
    assert graph.edge(0).roadStatus() == mobility.RoadStatus.OPEN
    assert graph.edge(1).roadStatus() == mobility.RoadStatus.CLOSED


def test_traffic_simulator_smoke_run_with_linear_speed(tmp_path):
    edges_path = tmp_path / "tiny_edges.csv"
    db_path = tmp_path / "traffic_simulator.db"
    _write_tiny_edges_csv(edges_path)

    simulator = mobility.TrafficSimulator()
    simulator.setName("traffic simulator csv test")
    simulator.connectDataBase(str(db_path))
    simulator.importRoadNetwork(str(edges_path))

    dynamics = simulator.dynamics()

    assert dynamics is not None

    dynamics.setSpeedFunction(mobility.SpeedFunction.LINEAR, 0.8)
    dynamics.setODs([(0, 1, 1.0)])

    simulator.setTimeFrame(0, 6)
    simulator.saveData(1, True, True, False, False)
    simulator.setAgentInsertionMethod(mobility.AgentInsertionMethod.ODS)
    simulator.run([1, 0, 0, 0, 0, 0])

    assert db_path.exists()

    with sqlite3.connect(db_path) as connection:
        cursor = connection.cursor()

        for table_name in (
            "simulation_info",
            "edges",
            "nodes",
            "road_data",
            "avg_stats",
        ):
            cursor.execute(
                "SELECT name FROM sqlite_master WHERE type='table' AND name=?",
                (table_name,),
            )
            assert cursor.fetchone() is not None

        cursor.execute("SELECT COUNT(*) FROM road_data")
        assert cursor.fetchone()[0] > 0

        cursor.execute("SELECT COUNT(*) FROM avg_stats")
        assert cursor.fetchone()[0] > 0

        cursor.execute("PRAGMA user_version")
        assert cursor.fetchone()[0] == mobility.DB_SCHEMA_VERSION

        cursor.execute("SELECT network_id FROM simulation_info")
        assert cursor.fetchone()[0] == simulator.networkId()

        cursor.execute("SELECT COUNT(*) FROM road_data_view WHERE datetime IS NOT NULL")
        assert cursor.fetchone()[0] > 0


def test_dynamics_transition_matrix_set_and_get(dynamics):
    # Street 2 goes 0 -> 1; node 1 has the outgoing streets 3 (the U-turn), 4 and 6
    assert dynamics.transitionMatrix() == {}

    dynamics.setTransitionMatrix({2: {4: 0.6, 6: 0.2}})

    matrix = dynamics.transitionMatrix()
    assert set(matrix) == {2}
    assert matrix[2] == pytest.approx({4: 0.6, 6: 0.2})


def test_dynamics_transition_matrix_keeps_uturns_by_default(dynamics):
    # Street 3 (1 -> 0) is the U-turn of street 2 (0 -> 1)
    assert dynamics.allowRandomUTurns()

    dynamics.setTransitionMatrix({2: {3: 0.2, 4: 0.4, 6: 0.4}})

    assert dynamics.transitionMatrix()[2] == pytest.approx({3: 0.2, 4: 0.4, 6: 0.4})


def test_dynamics_transition_matrix_redistributes_uturns_if_not_allowed(dynamics):
    dynamics.setAllowRandomUTurns(False)
    assert not dynamics.allowRandomUTurns()

    dynamics.setTransitionMatrix({2: {3: 0.2, 4: 0.4, 6: 0.4}})

    assert dynamics.transitionMatrix()[2] == pytest.approx({4: 0.5, 6: 0.5})


def test_dynamics_transition_matrix_rejects_rows_summing_above_one(dynamics):
    with pytest.raises(ValueError):
        dynamics.setTransitionMatrix({2: {4: 0.8, 6: 0.4}})


def test_dynamics_import_transition_matrix_from_json(dynamics, tmp_path):
    matrix_path = tmp_path / "transition_matrix.json"
    matrix_path.write_text('{"2": {"4": 0.6, "6": 0.2}}', encoding="utf-8")

    dynamics.importTransitionMatrixFromJSON(str(matrix_path))

    matrix = dynamics.transitionMatrix()
    assert set(matrix) == {2}
    assert matrix[2] == pytest.approx({4: 0.6, 6: 0.2})


def test_dynamics_constant_speed_function(dynamics):
    dynamics.setSpeedFunction(mobility.SpeedFunction.CONSTANT)

    street = dynamics.graph().edge(0)
    assert street.estimatedTravelTime() == pytest.approx(
        street.length() / street.maxSpeed()
    )


def test_street_moving_density(dynamics):
    street = dynamics.graph().edge(0)
    assert street.movingDensity() == street.density() == 0.0
    assert street.movingDensity(normalized=True) == 0.0


def test_street_reverse(loaded_road_network):
    # Street 2 goes 0 -> 1 and street 3 goes 1 -> 0
    street = loaded_road_network.edge(2)
    assert street.reverse() == 3
    assert loaded_road_network.edge(3).reverse() == 2


def test_dynamics_constant_speed_function_rejects_argument(dynamics):
    with pytest.raises(ValueError):
        dynamics.setSpeedFunction(mobility.SpeedFunction.CONSTANT, 0.8)


def test_dynamics_intelligent_agents_fraction(dynamics):
    assert dynamics.intelligentAgentsFraction() == 0.0
    dynamics.setIntelligentAgentsFraction(0.3)
    assert dynamics.intelligentAgentsFraction() == pytest.approx(0.3)
    with pytest.raises(ValueError):
        dynamics.setIntelligentAgentsFraction(1.5)


def test_dynamics_mode_defaults_to_edges(dynamics):
    assert dynamics.mode() == mobility.DynamicsMode.EDGES
    dynamics.setDestinations([1])
    assert dynamics.destinationStreets() == {1}


def test_dynamics_mode_nodes(loaded_road_network):
    # Node 1 is entered by streets 2, 5 and 7: agents arrive at the end of one of them
    dynamics = mobility.Dynamics(
        loaded_road_network, seed=69, mode=mobility.DynamicsMode.NODES
    )
    assert dynamics.mode() == mobility.DynamicsMode.NODES
    dynamics.setDestinations([1])
    assert dynamics.destinationStreets() == {2, 5, 7}

    with pytest.raises(RuntimeError):
        dynamics.setMode(mobility.DynamicsMode.EDGES)


def test_dynamics_set_mode(dynamics):
    dynamics.setMode(mobility.DynamicsMode.NODES)
    assert dynamics.mode() == mobility.DynamicsMode.NODES
    dynamics.setODs([(0, 1, 1.0)])
    assert dynamics.destinationStreets() == {2, 5, 7}


def _make_station_line(n_stations: int, management_time: int) -> mobility.RoadNetwork:
    # Stations 0 - 1 - ... joined by streets in both directions
    network = mobility.RoadNetwork()
    for i in range(n_stations - 1):
        network.addStreet(2 * i, i, i + 1, 1000.0, 30.0)
        network.addStreet(2 * i + 1, i + 1, i, 1000.0, 30.0)
    for i in range(n_stations):
        network.makeStation(i, management_time)
    return network


def test_train_dynamics_priority():
    # One track and a management time of 5: the regional train due at 20 waits for
    # the Frecciarossa due at 23, then for the track
    dynamics = mobility.TrainDynamics(_make_station_line(2, 5), seed=69)
    dynamics.setTravelTimeNoise(0.0, float("inf"), 1.0)
    dynamics.addTrain("R", mobility.TrainType.R, [(0, 0, 20), (1, 50, 0)])
    dynamics.addTrain("FR", mobility.TrainType.FRECCIAROSSA, [(0, 0, 23), (1, 50, 0)])

    station = dynamics.stations()[0]
    assert isinstance(dynamics.graph().node(0), mobility.Station)
    assert station.managementTime() == 5
    assert station.capacity() == 1
    assert station.nTrains() == 2
    assert dynamics.nTrains() == 2

    for _ in range(29):
        dynamics.evolve()
    assert dynamics.time_step() == 29
    regional, frecciarossa = dynamics.trains()
    assert (regional.name(), regional.type()) == ("R", mobility.TrainType.R)
    assert regional.stops() == [(0, 0, 20), (1, 50, 0)]
    assert frecciarossa.freeTime() == 50
    assert regional.freeTime() == 58
    assert regional.congestion() == 2
    assert regional.isAtLastStop()
    assert station.nTrains() == 0
    assert station.congestion() == 2
    assert station.nextFreeTime() == 33
    assert station.nFreeTracks(32) == 0

    while dynamics.nTrains() > 0:
        dynamics.evolve()
    assert dynamics.nArrivedTrains() == 2
    assert frecciarossa.meanDepartureDelay() == 0.0
    assert regional.meanDepartureDelay() == 8.0
    assert regional.meanArrivalDelay() == 8.0
    assert regional.duration() == 30


def test_train_dynamics_rejects_invalid_input():
    dynamics = mobility.TrainDynamics(_make_station_line(3, 5), seed=69)
    with pytest.raises(ValueError):
        dynamics.setTravelTimeNoise(0.0, 0.0, 1.0)
    with pytest.raises(ValueError):
        dynamics.addTrain("R", mobility.TrainType.R, [(0, 0, 20)])
    # There is no street from station 0 to station 2
    with pytest.raises(ValueError):
        dynamics.addTrain("R", mobility.TrainType.R, [(0, 0, 20), (2, 50, 0)])
    assert dynamics.nTrains() == 0


def test_train_dynamics_import_and_save(tmp_path):
    stations_path = tmp_path / "stations.txt"
    stations_path.write_text("A\t5\t2\nB\t5\t3\n")
    trains_path = tmp_path / "trains.csv"
    trains_path.write_text(
        'T1,Regionale,"[\'A\', \'B\']","[10, 99]","[0, 30]"\n'
        'T2,Frecciarossa,"[\'B\', \'A\']","[12, 99]","[0, 32]"\n'
    )
    network = mobility.RoadNetwork()
    network.importStations(str(stations_path))
    assert network.nNodes() == 2
    assert network.node(1).name() == "B"
    assert network.node(1).capacity() == 3

    dynamics = mobility.TrainDynamics(network, seed=69)
    dynamics.setPriorityLossDelay(30)
    dynamics.importTrains(str(trains_path))
    dynamics.importTrains(
        str(trains_path),
        {"Regionale": mobility.TrainType.RV, "Frecciarossa": mobility.TrainType.ES},
    )
    assert dynamics.graph().nEdges() == 2
    assert [train.type() for train in dynamics.trains()] == [
        mobility.TrainType.R,
        mobility.TrainType.FRECCIAROSSA,
        mobility.TrainType.RV,
        mobility.TrainType.ES,
    ]
    with pytest.raises(ValueError):
        dynamics.importTrains(str(trains_path), {"Regionale": mobility.TrainType.R})

    for _ in range(200):
        dynamics.evolve()
    assert dynamics.nArrivedTrains() == 4

    prefix = str(tmp_path / "results_")
    dynamics.saveResults(prefix)
    train_rows = Path(prefix + "tr.txt").read_text().splitlines()
    assert train_rows[0] == (
        "Train_id;Train_Priority;Duration;Train_avg_delay_a;Train_avg_delay_d;"
        "Train_congestion"
    )
    assert len(train_rows) == 5
    assert train_rows[1].startswith("T1;2;20;")
    station_rows = Path(prefix + "st.txt").read_text().splitlines()
    assert station_rows[0] == "Station_id;Station_Congestion"
    assert [row.split(";")[0] for row in station_rows[1:]] == ["A", "B"]
