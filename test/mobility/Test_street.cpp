#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <numbers>
#include <format>
#include <string>

#include "dsf/mobility/Agent.hpp"
#include "dsf/mobility/Intersection.hpp"
#include "dsf/mobility/Roundabout.hpp"
#include "dsf/mobility/Street.hpp"
#include "dsf/utility/Typedef.hpp"

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

using Agent = dsf::mobility::Agent;
using Intersection = dsf::mobility::Intersection;
using Street = dsf::mobility::Street;
using Road = dsf::mobility::Road;

// Streets are built from their junctions: these standalone ones are kept alive here
static std::pair<dsf::Node*, dsf::Node*> nodes(dsf::Id const source,
                                               dsf::Id const target) {
  static std::map<dsf::Id, std::unique_ptr<Intersection>> junctions;
  auto const junction = [](dsf::Id const id) {
    auto& pJunction = junctions[id];
    if (!pJunction) {
      pJunction = std::make_unique<Intersection>(id);
    }
    return pJunction.get();
  };
  return {junction(source), junction(target)};
}

TEST_CASE("Street") {
  Road::setMeanVehicleLength(1.);
  SUBCASE("Constructor_1") {
    /*This tests the constructor that takes an Id, capacity, and length.
    GIVEN: An Id, capacity, and length
    WHEN: A Street is constructed
    THEN: The Id, capacity, and length are set correctly
    */

    Street street{1, nodes(0, 1)};
    CHECK_EQ(street.id(), 1);
    CHECK_EQ(street.capacity(), 1);
    CHECK_EQ(street.transportCapacity(), 1);
    CHECK_EQ(street.length(), 1.);
    CHECK_EQ(street.source()->id(), 0);
    CHECK_EQ(street.target()->id(), 1);
    CHECK(street.nodePair() == nodes(0, 1));
    // A street needs both of its junctions
    CHECK_THROWS_AS((Street{2, {nullptr, nodes(0, 1).second}}), std::invalid_argument);
    // and they can only be replaced by junctions with the same id
    CHECK_THROWS_AS(street.setSource(nodes(1, 0).first), std::invalid_argument);
    CHECK_THROWS_AS(street.setTarget(nullptr), std::invalid_argument);
    CHECK(street.nodePair() == nodes(0, 1));
    CHECK_EQ(street.maxSpeed(), 13.8888888889);
    CHECK_EQ(street.nLanes(), 1);
  }

  SUBCASE("Constructor_2") {
    /*This tests the constructor that takes an Id, capacity, length, and nodePair.
    GIVEN: An Id, capacity, length and nodePair
    WHEN: A Street is constructed
    THEN: The Id, capacity, length and nodePair are set correctly
    */

    Street street{1, nodes(4, 5), 1.5};
    CHECK_EQ(street.id(), 1);
    CHECK_EQ(street.capacity(), 2);
    CHECK_EQ(street.transportCapacity(), 1);
    CHECK_EQ(street.length(), 1.5);
    CHECK_EQ(street.source()->id(), 4);
    CHECK_EQ(street.target()->id(), 5);
    CHECK_EQ(doctest::Approx(street.density<false>()), 0);
    CHECK_EQ(street.maxSpeed(), 13.8888888889);
    CHECK_EQ(street.nLanes(), 1);
  }
  SUBCASE("Constructor_3") {
    /*This tests the constructor that takes an Id, capacity, length, nodePair, and maxSpeed.
    GIVEN: An Id, capacity, length, nodePair, and maxSpeed
    WHEN: A Street is constructed
    THEN: The Id, capacity, length, nodePair, and maxSpeed are set correctly
    */

    Street street{1, nodes(4, 5), 1.5, 40.};
    CHECK_EQ(street.id(), 1);
    CHECK_EQ(street.capacity(), 2);
    CHECK_EQ(street.transportCapacity(), 1);
    CHECK_EQ(street.length(), 1.5);
    CHECK_EQ(street.source()->id(), 4);
    CHECK_EQ(street.target()->id(), 5);
    CHECK_EQ(doctest::Approx(street.density<false>()), 0);
    CHECK_EQ(street.maxSpeed(), 40.);
    CHECK_EQ(street.nLanes(), 1);
  }
  SUBCASE("EstimatedTravelTime_Default") {
    Street::setEstimatedTravelTimeFunction(
        [](Street const& street) { return street.length() / street.maxSpeed(); });

    Street street{1, nodes(4, 5), 120., 20.};
    CHECK_EQ(street.estimatedTravelTime(), doctest::Approx(6.0));
  }

  SUBCASE("EstimatedTravelTime_CustomEstimator") {
    Street::setEstimatedTravelTimeFunction(
        [](Street const& street) { return street.length() / street.maxSpeed(); });

    Street street{1, nodes(4, 5), 120., 20.};
    CHECK_EQ(street.estimatedTravelTime(), doctest::Approx(6.0));

    Street::setEstimatedTravelTimeFunction(
        [](Street const& street) { return 2.0 * street.length() / street.maxSpeed(); });
    CHECK_EQ(street.estimatedTravelTime(), doctest::Approx(12.0));
    CHECK_EQ(Street::estimatedTravelTimeFunction()(street), doctest::Approx(12.0));
    CHECK_THROWS_AS(Street::setEstimatedTravelTimeFunction(nullptr),
                    std::invalid_argument);

    Street::setEstimatedTravelTimeFunction([](Street const& resetStreet) {
      return resetStreet.length() / resetStreet.maxSpeed();
    });
  }

  SUBCASE("Lane Mapping") {
    GIVEN("A street with three lanes") {
      Street street{0, nodes(0, 1), 5., 13.8888888889, 3};
      CHECK_EQ(street.laneMapping().size(), 3);
      CHECK_EQ(street.laneMapping()[0], dsf::Direction::ANY);
      CHECK_EQ(street.laneMapping()[1], dsf::Direction::ANY);
      CHECK_EQ(street.laneMapping()[2], dsf::Direction::ANY);
      WHEN("We change the lane mapping") {
        street.setLaneMapping(std::vector<dsf::Direction>{
            dsf::Direction::RIGHT, dsf::Direction::STRAIGHT, dsf::Direction::STRAIGHT});
        THEN("The lane mapping is updated") {
          CHECK_EQ(street.laneMapping().size(), 3);
          CHECK_EQ(street.laneMapping()[0], dsf::Direction::RIGHT);
          CHECK_EQ(street.laneMapping()[1], dsf::Direction::STRAIGHT);
          CHECK_EQ(street.laneMapping()[2], dsf::Direction::STRAIGHT);
        }
      }
      WHEN("We map compound directions and queue one agent per lane") {
        street.setLaneMapping(
            std::vector<dsf::Direction>{dsf::Direction::RIGHTANDSTRAIGHT,
                                        dsf::Direction::STRAIGHT,
                                        dsf::Direction::LEFTANDSTRAIGHT});
        for (std::size_t lane{0}; lane < 3; ++lane) {
          street.addAgent(std::make_unique<Agent>(lane, 0), 0);
          street.enqueue(lane);
        }
        THEN("Each direction counts the agents on the lanes serving it") {
          CHECK_EQ(street.nExitingAgents(dsf::Direction::RIGHT, false), 1.);
          CHECK_EQ(street.nExitingAgents(dsf::Direction::STRAIGHT, false), 3.);
          CHECK_EQ(street.nExitingAgents(dsf::Direction::LEFT, false), 1.);
          CHECK_EQ(street.nExitingAgents(dsf::Direction::RIGHTANDSTRAIGHT, false), 2.);
          // Two lanes serve LEFT&STRAIGHT, one agent each
          CHECK_EQ(street.nExitingAgents(dsf::Direction::LEFTANDSTRAIGHT, true), 1.);
        }
      }
      THEN("A lane mapping with the wrong size throws") {
        CHECK_THROWS_AS(
            street.setLaneMapping(std::vector<dsf::Direction>{dsf::Direction::RIGHT}),
            std::invalid_argument);
      }
    }
  }
  SUBCASE("changeNLanes") {
    GIVEN("A street with 2 lanes") {
      Street street{1, nodes(0, 1), 100.0, 20.0, 2};
      auto const initialCapacity = street.capacity();
      double const initialTransportCapacity = street.transportCapacity();
      double const initialMaxSpeed = street.maxSpeed();

      WHEN("Number of lanes is increased to 4") {
        street.setLaneMapping({dsf::Direction::RIGHT, dsf::Direction::LEFT});
        street.changeNLanes(4);
        THEN("All properties scale correctly") {
          CHECK_EQ(street.nLanes(), 4);
          CHECK_EQ(street.capacity(), initialCapacity * 2);
          CHECK_EQ(street.transportCapacity(), initialTransportCapacity * 2);
          CHECK_EQ(street.maxSpeed(), initialMaxSpeed);
          CHECK_EQ(street.lanes().size(), 4);
        }
        THEN("The lane mapping is reset, as the old one does not fit the new lanes") {
          CHECK_EQ(street.laneMapping(),
                   std::vector<dsf::Direction>(4, dsf::Direction::ANY));
        }
      }

      WHEN("Number of lanes is decreased to 1") {
        street.changeNLanes(1);
        THEN("All properties scale correctly") {
          CHECK_EQ(street.nLanes(), 1);
          CHECK_EQ(street.capacity(), initialCapacity / 2);
          CHECK_EQ(street.transportCapacity(), initialTransportCapacity / 2);
          CHECK_EQ(street.maxSpeed(), initialMaxSpeed);
          CHECK_EQ(street.lanes().size(), 1);
          CHECK_EQ(street.laneMapping().size(), 1);
        }
      }

      WHEN("Number of lanes is decreased while agents are queued on both lanes") {
        for (std::size_t lane{0}; lane < 2; ++lane) {
          street.addAgent(std::make_unique<Agent>(lane, 0), 0);
          street.enqueue(lane);
        }
        street.changeNLanes(1);
        THEN("The agents of the removed lane are moved to the surviving one") {
          CHECK_EQ(street.lanes().size(), 1);
          CHECK_EQ(street.queue(0).size(), 2);
        }
      }

      WHEN("Number of lanes is kept the same") {
        street.changeNLanes(2);
        THEN("Nothing changes") {
          CHECK_EQ(street.nLanes(), 2);
          CHECK_EQ(street.capacity(), initialCapacity);
          CHECK_EQ(street.transportCapacity(), initialTransportCapacity);
          CHECK_EQ(street.maxSpeed(), initialMaxSpeed);
        }
      }

      WHEN("Number of lanes changes with speed factor") {
        street.changeNLanes(1, 0.5);
        THEN("Speed is reduced by the factor") {
          CHECK_EQ(street.nLanes(), 1);
          CHECK_EQ(street.maxSpeed(), doctest::Approx(initialMaxSpeed * 0.5));
        }
      }

      WHEN("Invalid number of lanes is provided") {
        THEN("Exception is thrown") {
          CHECK_THROWS_AS(street.changeNLanes(0), std::invalid_argument);
          CHECK_THROWS_AS(street.changeNLanes(-1), std::invalid_argument);
        }
      }
    }

    GIVEN("A street with 3 lanes") {
      Street street{2, nodes(1, 2), 150.0, 25.0, 3};

      WHEN("Lanes change from 3 to 6 with speed factor 1.2") {
        double const initialMaxSpeed = street.maxSpeed();
        street.changeNLanes(6, 1.2);
        THEN("Capacity doubles and speed increases") {
          CHECK_EQ(street.nLanes(), 6);
          CHECK_EQ(street.capacity(),
                   static_cast<int>(std::ceil((150.0 * 6) / Road::meanVehicleLength())));
          CHECK_EQ(street.maxSpeed(), doctest::Approx(initialMaxSpeed * 1.2));
          CHECK_EQ(street.lanes().size(), 6);
        }
      }
    }
  }
  SUBCASE("addAgent") {
    Agent a1{0, 0, std::nullopt, 0};
    a1.setFreeTime(5);
    Agent a2{1, 0, std::nullopt, 0};
    a2.setFreeTime(3);
    Agent a3{2, 0, std::nullopt, 0};
    a3.setFreeTime(7);

    Street street{1, nodes(0, 1), 3.5};
    street.addAgent(std::make_unique<Agent>(a1), 0);
    CHECK_EQ(street.movingAgents().top()->freeTime(), 5);
    street.addAgent(std::make_unique<Agent>(a2), 0);
    CHECK_EQ(street.movingAgents().top()->freeTime(), 3);
    street.addAgent(std::make_unique<Agent>(a3), 0);
    CHECK_EQ(street.movingAgents().top()->freeTime(), 3);
  }
  SUBCASE("Enqueue") {
    /*This tests the insertion of an agent in a street's queue*/

    // define some agents
    Agent a1{0, 0, std::nullopt, 0};  // they are all in street 1
    Agent a2{1, 0, std::nullopt, 0};
    Agent a3{2, 0, std::nullopt, 0};
    Agent a4{3, 0, std::nullopt, 0};

    Street street{1, nodes(0, 1), 3.5};
    // fill the queue
    street.addAgent(std::make_unique<Agent>(a1), 0);
    street.enqueue(0);
    street.addAgent(std::make_unique<Agent>(a2), 0);
    street.enqueue(0);
    CHECK_EQ(doctest::Approx(street.density<false>()), 0.571429);
    // Queued agents do not count in the moving density
    CHECK_EQ(street.movingDensity<false>(), 0.);
    street.addAgent(std::make_unique<Agent>(a3), 0);
    CHECK_EQ(doctest::Approx(street.movingDensity<false>()), 0.285714);
    CHECK_EQ(doctest::Approx(street.movingDensity<true>()), 0.25);
    street.enqueue(0);
    street.addAgent(std::make_unique<Agent>(a4), 0);
    street.enqueue(0);
    CHECK(street.queue(0).front());
    CHECK(street.queue(0).back());
    CHECK_EQ(street.queue(0).size(), street.capacity());
    CHECK_EQ(doctest::Approx(street.density<false>()), 1.14286);
    CHECK(street.isFull());
  }

  SUBCASE("Dequeue") {
    /*This tests the exit of an agent from a street's queue*/

    // define some agents
    Agent a1{0, 0, std::nullopt, 0};  // they are all in street 1
    Agent a2{1, 0, std::nullopt, 0};
    Agent a3{2, 0, std::nullopt, 0};
    Agent a4{3, 0, std::nullopt, 0};

    Street street{1, nodes(0, 1), 3.5};
    // fill the queue
    street.addAgent(std::make_unique<Agent>(a1), 0);
    street.enqueue(0);
    street.addAgent(std::make_unique<Agent>(a2), 0);
    street.enqueue(0);
    street.addAgent(std::make_unique<Agent>(a3), 0);
    street.enqueue(0);
    street.addAgent(std::make_unique<Agent>(a4), 0);
    street.enqueue(0);
    CHECK(street.queue(0).front());
    // dequeue
    street.dequeue(0, 1);
    CHECK(street.queue(0).front());  // check that agent 2 is now at front
    // check that the length of the queue has decreased
    CHECK_EQ(street.queue(0).size(), 3);
    // check that the next agent dequeued is agent 2
    CHECK(street.dequeue(0, 2));
    CHECK_EQ(street.queue(0).size(), 2);
    street.dequeue(0, 3);
    street.dequeue(0, 4);  // the queue is now empty
  }
  SUBCASE("nAgents") {
    GIVEN("A street with 2 lanes and 4 agents") {
      Street street{1, nodes(0, 1), 100., 13.89, 2};
      for (dsf::Id agentId{0}; agentId < 4; ++agentId) {
        street.addAgent(std::make_unique<Agent>(agentId, 0), 0);
      }
      WHEN("Agents are queued, moved between lanes, removed and replaced") {
        THEN("The number of agents follows each change") {
          CHECK_EQ(street.nAgents(), 4);
          street.enqueue(0);
          street.enqueue(1);
          street.changeNLanes(1);
          // Queueing and merging lanes move agents inside the street
          CHECK_EQ(street.nAgents(), 4);
          street.dequeue(0, 1);
          CHECK_EQ(street.nAgents(), 3);
          street.dequeueMovingAgent();
          CHECK_EQ(street.nAgents(), 2);
          street.dequeueArrivedAgent(1);
          CHECK_EQ(street.nAgents(), 1);
          // The lane's queue of one agent is replaced by one of two
          dsf::queue<std::unique_ptr<Agent>> queue;
          queue.push(std::make_unique<Agent>(4, 0));
          queue.push(std::make_unique<Agent>(5, 0));
          street.setQueue(std::move(queue), 0);
          CHECK_EQ(street.nAgents(), 2);
          CHECK_EQ(street.nMovingAgents(), 0);
          CHECK_EQ(street.queue(0).size(), 2);
        }
      }
    }
  }
  SUBCASE("Flow accumulators") {
    GIVEN("A two-lane street with transport capacity 0.5") {
      Street street{1, nodes(0, 1), 30., 13.8888888889, 2};
      street.setTransportCapacity(0.5);
      Agent agent{0, 0, std::nullopt, 0};
      street.addAgent(std::make_unique<Agent>(agent), 0);
      street.enqueue(0);
      street.refillFlowAccumulator(0, 0);
      street.refillFlowAccumulator(1, 0);
      WHEN("An agent is dequeued from the first lane") {
        street.dequeue(0, 1);
        THEN("Only that lane's gate is consumed") {
          CHECK_FALSE(street.lane(0).flowAccumulator.canPass());
          CHECK(street.lane(1).flowAccumulator.canPass());
        }
        THEN("The gate reopens after 1 / transport capacity time steps") {
          street.refillFlowAccumulator(0, 1);
          CHECK_FALSE(street.lane(0).flowAccumulator.canPass());
          street.refillFlowAccumulator(0, 2);
          CHECK(street.lane(0).flowAccumulator.canPass());
        }
      }
      WHEN("The number of lanes changes") {
        street.changeNLanes(3);
        street.refillFlowAccumulator(2, 0);
        THEN("Each lane has a gate, rescaled with the transport capacity") {
          CHECK_EQ(street.lane(2).flowAccumulator.value(), doctest::Approx(0.75));
        }
      }
    }
  }
  SUBCASE("Angle") {
    /// This tests the angle method
    /// GIVEN: A street
    /// WHEN: The angle method is called
    /// THEN: The angle is returned and is correct
    Street street{1, nodes(0, 1), 3.5};
    CHECK_EQ(street.angle(), 0);
    street.setGeometry(
        dsf::geometry::PolyLine{dsf::geometry::Point{0, 1}, dsf::geometry::Point{1, 0}});
    CHECK_EQ(street.angle(), 7 * std::numbers::pi / 4);
  }
}

TEST_CASE("Street with a coil") {
  SUBCASE("Entry Counter") {
    GIVEN("A street with an entry counter") {
      Street street{1, nodes(0, 1), 3.5};
      CHECK_THROWS_AS(street.resetCounter(), std::runtime_error);
      street.enableCounter("EntryCoil", dsf::mobility::CounterPosition::ENTRY);
      CHECK_EQ(street.counterName(), "EntryCoil");
      CHECK_THROWS_AS(street.enableCounter("OtherCoil"), std::runtime_error);
      WHEN("An agent is added") {
        street.addAgent(std::make_unique<Agent>(0, 0, std::nullopt, 0), 0);
        THEN("The input flow is one immediately") { CHECK_EQ(street.counts(), 1); }
        street.enqueue(0);
        THEN("The input flow is still one") { CHECK_EQ(street.counts(), 1); }
      }
    }
  }

  SUBCASE("Middle Counter") {
    GIVEN("A street with a counter") {
      Street street{1, nodes(0, 1), 3.5};
      street.enableCounter("", dsf::mobility::CounterPosition::MIDDLE);
      CHECK_EQ(street.counterName(), "Coil_1");
      WHEN("An agent is added") {
        street.addAgent(std::make_unique<Agent>(0, 0, std::nullopt, 0), 0);
        THEN("The input flow is zero") { CHECK_EQ(street.counts(), 0); }
        street.enqueue(0);
        THEN("The input flow is one once enqueued") { CHECK_EQ(street.counts(), 1); }
        street.resetCounter();
        THEN("The counts are 0 after reset") { CHECK_EQ(street.counts(), 0); }
      }
    }
  }

  SUBCASE("Exit Counter") {
    GIVEN("A street with an exit counter") {
      Street street{1, nodes(0, 1), 3.5};
      street.enableCounter("ExitCoil", dsf::mobility::CounterPosition::EXIT);
      CHECK_EQ(street.counterName(), "ExitCoil");
      WHEN("An agent is added and enqueued") {
        street.addAgent(std::make_unique<Agent>(0, 0, std::nullopt, 0), 0);
        street.enqueue(0);
        THEN("The input flow is zero") { CHECK_EQ(street.counts(), 0); }
        street.dequeue(0, 1);
        THEN("The input flow is one after dequeue") { CHECK_EQ(street.counts(), 1); }
      }
    }
  }

  SUBCASE("meanSpeed") {
    GIVEN("A street with multiple agents") {
      Street street{1, nodes(0, 1), 100.0, 20.0};

      WHEN("No agents have exited") {
        THEN("meanSpeed returns zero mean and no std") {
          auto measurement = street.meanSpeed<false>();
          CHECK_EQ(measurement.mean, 0.);
          CHECK_FALSE(measurement.std.has_value());
        }
      }

      WHEN("A single agent has exited") {
        // Speed = 100/5 = 20 m/s
        street.addAgent(std::make_unique<Agent>(0, 0, std::nullopt, 0), 0);
        street.enqueue(0);
        street.dequeue(0, 5);

        THEN("meanSpeed returns its speed and no std") {
          auto measurement = street.meanSpeed<false>();
          CHECK_EQ(measurement.n, 1);
          CHECK_EQ(measurement.mean, 20.0);
          CHECK_FALSE(measurement.std.has_value());
        }
      }

      WHEN("Agents are added and dequeued at different times") {
        // Add agents at time 0
        street.addAgent(std::make_unique<Agent>(0, 0, std::nullopt, 0), 0);
        street.addAgent(std::make_unique<Agent>(1, 0, std::nullopt, 0), 0);
        street.addAgent(std::make_unique<Agent>(2, 0, std::nullopt, 0), 0);

        // Enqueue them
        street.enqueue(0);
        street.enqueue(0);
        street.enqueue(0);

        // Dequeue at time 5 (speed = 100/5 = 20 m/s for each)
        street.dequeue(0, 5);
        street.dequeue(0, 5);
        street.dequeue(0, 5);

        THEN("meanSpeed returns correct mean and std without reset") {
          auto measurement = street.meanSpeed<false>();
          CHECK_EQ(measurement.mean, 20.0);
          CHECK_EQ(measurement.std.value(), 0.0);
        }

        THEN("meanSpeed data is not cleared when bReset=false") {
          street.meanSpeed<false>();
          auto measurement = street.meanSpeed<false>();
          CHECK_EQ(measurement.mean, 20.0);
        }

        THEN("meanSpeed data is cleared when bReset=true") {
          street.meanSpeed<true>();
          auto measurement = street.meanSpeed<false>();
          CHECK_EQ(measurement.mean, 0.0);
          CHECK_FALSE(measurement.std.has_value());
        }
      }

      WHEN("Agents exit at different times") {
        // Agent 0 added at time 0, exits at time 10 (speed = 100/10 = 10 m/s)
        street.addAgent(std::make_unique<Agent>(0, 0, std::nullopt, 0), 0);
        street.enqueue(0);
        street.dequeue(0, 10);

        // Agent 1 added at time 0, exits at time 5 (speed = 100/5 = 20 m/s)
        street.addAgent(std::make_unique<Agent>(1, 0, std::nullopt, 0), 0);
        street.enqueue(0);
        street.dequeue(0, 5);

        THEN("meanSpeed returns correct mean and std") {
          auto measurement = street.meanSpeed<false>();
          CHECK_EQ(measurement.mean, 15.0);  // (10 + 20) / 2
          // Sample std: sqrt(((10-15)^2 + (20-15)^2) / (2 - 1))
          CHECK_EQ(measurement.std.value(), doctest::Approx(std::sqrt(50.0)));
        }
      }
    }
  }
}

TEST_CASE("Road") {
  SUBCASE("Constructor") {
    GIVEN("Valid road parameters") {
      WHEN("A road is constructed with basic parameters") {
        Street road{1, nodes(0, 1), 100.0, 13.8888888889, 2, "Main Street"};
        THEN("All parameters are set correctly") {
          CHECK_EQ(road.id(), 1);
          CHECK_EQ(road.source()->id(), 0);
          CHECK_EQ(road.target()->id(), 1);
          CHECK_EQ(road.length(), 100.0);
          CHECK_EQ(road.maxSpeed(), 13.8888888889);
          CHECK_EQ(road.nLanes(), 2);
          CHECK_EQ(road.name(), "Main Street");
          // capacity = ceil((length * nLanes) / meanVehicleLength)
          CHECK_EQ(road.capacity(),
                   static_cast<int>(std::ceil((100.0 * 2) / Road::meanVehicleLength())));
          CHECK_EQ(road.transportCapacity(), 1.0);
          CHECK_FALSE(road.hasPriority());
          road.setPriority();
          CHECK(road.hasPriority());
        }
      }

      WHEN("A road is constructed with explicit capacity") {
        Street road{2,
                    nodes(1, 2),
                    50.0,
                    20.0,
                    1,
                    "Side Street",
                    dsf::geometry::PolyLine{},
                    25,
                    2.5};
        THEN("Capacity is set to explicit value") {
          CHECK(road.geometry().empty());
          CHECK_EQ(road.capacity(), 25);
          CHECK_EQ(road.transportCapacity(), 2.5);
        }
      }
    }

    GIVEN("Invalid road parameters") {
      WHEN("Length is non-positive") {
        THEN("Constructor throws invalid_argument") {
          CHECK_THROWS_AS(Street(1, nodes(0, 1), 0.0), std::invalid_argument);
          CHECK_THROWS_AS(Street(1, nodes(0, 1), -5.0), std::invalid_argument);
        }
      }

      WHEN("Max speed is non-positive") {
        THEN("Constructor throws invalid_argument") {
          CHECK_THROWS_AS(Street(1, nodes(0, 1), 100.0, 0.0), std::invalid_argument);
          CHECK_THROWS_AS(Street(1, nodes(0, 1), 100.0, -10.0), std::invalid_argument);
        }
      }

      WHEN("Number of lanes is zero or negative") {
        THEN("Constructor throws invalid_argument") {
          CHECK_THROWS_AS(Street(1, nodes(0, 1), 100.0, 13.8888888889, 0),
                          std::invalid_argument);
          CHECK_THROWS_AS(Street(1, nodes(0, 1), 100.0, 13.8888888889, -1),
                          std::invalid_argument);
        }
      }

      WHEN("Transport capacity is non-positive") {
        THEN("Constructor throws invalid_argument") {
          CHECK_THROWS_AS(Street(1,
                                 nodes(0, 1),
                                 100.0,
                                 13.8888888889,
                                 1,
                                 "",
                                 dsf::geometry::PolyLine{},
                                 std::nullopt,
                                 0.0),
                          std::invalid_argument);
          CHECK_THROWS_AS(Street(1,
                                 nodes(0, 1),
                                 100.0,
                                 13.8888888889,
                                 1,
                                 "",
                                 dsf::geometry::PolyLine{},
                                 std::nullopt,
                                 -1.0),
                          std::invalid_argument);
        }
      }
    }
  }

  SUBCASE("Mean Vehicle Length") {
    GIVEN("Default mean vehicle length") {
      THEN("It should be positive") { CHECK(Road::meanVehicleLength() > 0.0); }
    }

    WHEN("Mean vehicle length is set to a valid value") {
      Road::setMeanVehicleLength(4.5);
      THEN("The new value is returned") { CHECK_EQ(Road::meanVehicleLength(), 4.5); }
    }

    WHEN("Mean vehicle length is set to invalid value") {
      THEN("setMeanVehicleLength throws invalid_argument") {
        CHECK_THROWS_AS(Road::setMeanVehicleLength(0.0), std::invalid_argument);
        CHECK_THROWS_AS(Road::setMeanVehicleLength(-1.0), std::invalid_argument);
      }
    }
  }

  SUBCASE("Setters") {
    Street road{1, nodes(0, 1), 100.0};

    SUBCASE("setMaxSpeed") {
      WHEN("Valid speed is set") {
        road.setMaxSpeed(25.0);
        THEN("Max speed is updated") { CHECK_EQ(road.maxSpeed(), 25.0); }
      }

      WHEN("Invalid speed is set") {
        THEN("setMaxSpeed throws invalid_argument") {
          CHECK_THROWS_AS(road.setMaxSpeed(0.0), std::invalid_argument);
          CHECK_THROWS_AS(road.setMaxSpeed(-5.0), std::invalid_argument);
        }
      }
    }

    SUBCASE("setCapacity") {
      WHEN("Valid capacity is set") {
        road.setCapacity(50);
        THEN("Capacity is updated") { CHECK_EQ(road.capacity(), 50); }
      }

      WHEN("Invalid capacity is set") {
        THEN("setCapacity throws invalid_argument") {
          CHECK_THROWS_AS(road.setCapacity(0), std::invalid_argument);
          CHECK_THROWS_AS(road.setCapacity(-1), std::invalid_argument);
        }
      }
    }

    SUBCASE("setTransportCapacity") {
      WHEN("Valid transport capacity is set") {
        road.setTransportCapacity(3.5);
        THEN("Transport capacity is updated") { CHECK_EQ(road.transportCapacity(), 3.5); }
      }

      WHEN("Invalid transport capacity is set") {
        THEN("setTransportCapacity throws invalid_argument") {
          CHECK_THROWS_AS(road.setTransportCapacity(0.0), std::invalid_argument);
          CHECK_THROWS_AS(road.setTransportCapacity(-2.0), std::invalid_argument);
        }
      }
    }

    SUBCASE("setPriority") {
      WHEN("Priority is set") {
        road.setPriority();
        THEN("Priority is updated") { CHECK(road.hasPriority()); }
      }
    }
  }

  SUBCASE("Forbidden Turns") {
    Street road{1, nodes(0, 1), 100.0};

    SUBCASE("addForbiddenTurn") {
      WHEN("A forbidden turn is added") {
        road.addForbiddenTurn(5);
        THEN("The forbidden turn is in the set") {
          CHECK(road.forbiddenTurns().contains(5));
        }

        WHEN("Another forbidden turn is added") {
          road.addForbiddenTurn(10);
          THEN("Both forbidden turns are in the set") {
            CHECK(road.forbiddenTurns().contains(5));
            CHECK(road.forbiddenTurns().contains(10));
          }
        }
      }
    }

    SUBCASE("setForbiddenTurns") {
      WHEN("Forbidden turns are set") {
        dsf::small_unordered_set<dsf::Id> turns{2, 4, 6};
        road.setForbiddenTurns(turns);
        THEN("The forbidden turns are set correctly") {
          CHECK_EQ(road.forbiddenTurns(), turns);
        }
      }
    }
  }

  SUBCASE("Getters") {
    Street road{1, nodes(0, 1), 100.0, 20.0, 2, "Test Road"};

    CHECK_EQ(road.length(), 100.0);
    CHECK_EQ(road.maxSpeed(), 20.0);
    CHECK_EQ(road.nLanes(), 2);
    CHECK_EQ(road.capacity(),
             static_cast<int>(std::ceil((100.0 * 2) / Road::meanVehicleLength())));
    CHECK_EQ(road.transportCapacity(), 1.0);
    CHECK_EQ(road.name(), "Test Road");
    CHECK_FALSE(road.hasPriority());
    CHECK(road.forbiddenTurns().empty());
  }

  SUBCASE("turnDirection") {
    Street road{1, nodes(0, 1), 100.0};
    road.setGeometry(
        dsf::geometry::PolyLine{dsf::geometry::Point{0, 0}, dsf::geometry::Point{1, 0}});

    WHEN("Previous street angle is straight ahead") {
      double previousAngle = 0.0;
      THEN("Turn direction is STRAIGHT") {
        CHECK_EQ(road.turnDirection(previousAngle), dsf::Direction::STRAIGHT);
      }
    }

    WHEN("Previous street angle creates small right turn") {
      double previousAngle = -std::numbers::pi / 16;  // Small negative angle
      THEN("Turn direction is STRAIGHT") {
        CHECK_EQ(road.turnDirection(previousAngle), dsf::Direction::STRAIGHT);
      }
    }

    WHEN("Previous street angle creates right turn") {
      double previousAngle = std::numbers::pi / 4;  // 45 degrees
      THEN("Turn direction is RIGHT") {
        CHECK_EQ(road.turnDirection(previousAngle), dsf::Direction::RIGHT);
      }
    }

    WHEN("Previous street angle creates left turn") {
      double previousAngle = -std::numbers::pi / 4;  // -45 degrees
      THEN("Turn direction is LEFT") {
        CHECK_EQ(road.turnDirection(previousAngle), dsf::Direction::LEFT);
      }
    }

    WHEN("Previous street angle creates U-turn") {
      double previousAngle = std::numbers::pi;  // exactly pi
      THEN("Turn direction is UTURN") {
        CHECK_EQ(road.turnDirection(previousAngle), dsf::Direction::UTURN);
      }

      double previousAngle2 = -std::numbers::pi;  // -pi
      THEN("Turn direction is UTURN") {
        CHECK_EQ(road.turnDirection(previousAngle2), dsf::Direction::UTURN);
      }
    }
  }
}

TEST_CASE("Street formatting") {
  Road::setMeanVehicleLength(1.);

  SUBCASE("std::format with unnamed street") {
    Street street{10, nodes(5, 8), 100.0, 13.89, 2};

    std::string formatted = std::format("{}", street);
    CHECK(formatted.find("Street(id: 10") != std::string::npos);
    CHECK(formatted.find("from 5 to 8") != std::string::npos);
    CHECK(formatted.find("length: 100") != std::string::npos);
    CHECK(formatted.find("max speed: 13.89 m/s") != std::string::npos);
    CHECK(formatted.find("lanes: 2") != std::string::npos);
    CHECK(formatted.find("agents: 0") != std::string::npos);
    CHECK(formatted.find("n enqueued: 0") != std::string::npos);
  }

  SUBCASE("std::format with named street") {
    Street street{20, nodes(1, 2), 250.5, 25.0, 3, "Main Street"};

    std::string formatted = std::format("{}", street);
    CHECK(formatted.find("Street(id: 20 \"Main Street\"") != std::string::npos);
    CHECK(formatted.find("from 1 to 2") != std::string::npos);
    CHECK(formatted.find("length: 250.5") != std::string::npos);
    CHECK(formatted.find("max speed: 25.00 m/s") != std::string::npos);
    CHECK(formatted.find("lanes: 3") != std::string::npos);
  }

  SUBCASE("std::format with street containing agents") {
    Street street{30, nodes(10, 20), 50.0, 15.0, 1};

    // Add some agents
    auto agent1 = std::make_unique<Agent>(0, 0, std::nullopt);
    auto agent2 = std::make_unique<Agent>(1, 0, std::nullopt);
    street.addAgent(std::move(agent1), 0);
    street.addAgent(std::move(agent2), 0);

    std::string formatted = std::format("{}", street);
    CHECK(formatted.find("Street(id: 30") != std::string::npos);
    CHECK(formatted.find("agents: 2") != std::string::npos);
  }

  SUBCASE("Waking junctions up") {
    GIVEN("A street between two sleeping junctions which report their wake-ups") {
      Intersection source{0}, target{1};
      Street street{1, std::make_pair(&source, &target), 100.};
      tbb::concurrent_vector<std::uint32_t> wokenJunctions;
      source.reportWakeUps(&wokenJunctions, 7);
      target.reportWakeUps(&wokenJunctions, 8);
      CHECK(target.isAwake());
      source.sleep();
      target.sleep();
      WHEN("Agents enter the street") {
        street.addAgent(std::make_unique<Agent>(0, 0), 0);
        street.addAgent(std::make_unique<Agent>(1, 0), 0);
        THEN("Its target junction wakes up and reports it once") {
          CHECK(target.isAwake());
          CHECK_FALSE(source.isAwake());
          REQUIRE_EQ(wokenJunctions.size(), 1);
          CHECK_EQ(wokenJunctions[0], 8);
        }
        AND_WHEN("The junction sleeps again and a lane of the street gets a queue") {
          target.sleep();
          dsf::queue<std::unique_ptr<Agent>> queue;
          queue.push(std::make_unique<Agent>(2, 0));
          street.setQueue(std::move(queue), 0);
          THEN("It wakes up again") {
            CHECK(target.isAwake());
            CHECK_EQ(wokenJunctions.size(), 2);
          }
        }
      }
      WHEN("An agent enters a junction") {
        source.addAgent(0., std::make_unique<Agent>(0, 0));
        target.addAgent(std::make_unique<Agent>(1, 0));
        dsf::mobility::Roundabout roundabout{2};
        roundabout.reportWakeUps(&wokenJunctions, 9);
        roundabout.sleep();
        roundabout.enqueue(std::make_unique<Agent>(2, 0));
        THEN("The junction wakes up and reports it") {
          CHECK(source.isAwake());
          CHECK(target.isAwake());
          CHECK(roundabout.isAwake());
          CHECK_EQ(
              std::vector<std::uint32_t>(wokenJunctions.begin(), wokenJunctions.end()),
              std::vector<std::uint32_t>{7, 8, 9});
        }
      }
      WHEN("A copy of a junction wakes up") {
        dsf::mobility::RoadJunction copy{target};
        copy.sleep();
        copy.wake();
        THEN("It is awake but reports nothing") {
          CHECK(copy.isAwake());
          CHECK_FALSE(target.isAwake());
          CHECK(wokenJunctions.empty());
        }
      }
    }
  }

  SUBCASE("std::format with lane mapping and forbidden turns") {
    Street street{40, nodes(1, 2), 100.0, 15.0, 6};
    street.setLaneMapping(std::vector<dsf::Direction>{dsf::Direction::RIGHT,
                                                      dsf::Direction::RIGHTANDSTRAIGHT,
                                                      dsf::Direction::STRAIGHT,
                                                      dsf::Direction::LEFTANDSTRAIGHT,
                                                      dsf::Direction::LEFT,
                                                      dsf::Direction::UTURN});
    street.setForbiddenTurns(dsf::small_unordered_set<dsf::Id>{3, 5});

    std::string formatted = std::format("{}", street);
    CHECK(formatted.find("Lane mapping: R RS S LS L U") != std::string::npos);
    CHECK(formatted.find("Forbidden turns: 3 5") != std::string::npos);
  }
}
