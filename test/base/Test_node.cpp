#include <cstdint>
#include <format>
#include <string>

#include "dsf/base/Node.hpp"
#include "dsf/mobility/Intersection.hpp"
#include "dsf/mobility/Roundabout.hpp"
#include "dsf/mobility/TrafficLight.hpp"
#include "dsf/mobility/Station.hpp"
#include "dsf/utility/Typedef.hpp"

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

using Intersection = dsf::mobility::Intersection;
using TrafficLight = dsf::mobility::TrafficLight;
using Station = dsf::mobility::Station;
using Street = dsf::mobility::Street;

TEST_CASE("Node basic") {
  SUBCASE("Constructors and getters") {
    dsf::Node n1{5};
    CHECK_EQ(n1.id(), 5);
    CHECK_FALSE(n1.geometry().has_value());
    CHECK_EQ(n1.name(), "");
    CHECK(n1.ingoingEdges().empty());
    CHECK(n1.outgoingEdges().empty());

    dsf::Node n2{6, dsf::geometry::Point{1.0, 2.0}};
    CHECK_EQ(n2.id(), 6);
    REQUIRE(n2.geometry().has_value());
    CHECK_EQ(n2.geometry()->x(), 1.0);
    CHECK_EQ(n2.geometry()->y(), 2.0);
  }

  SUBCASE("Copy and assignment") {
    dsf::Node n1{7, dsf::geometry::Point{3.0, 4.0}};
    n1.setName("A node");
    dsf::Node other{0};
    Street in{10, {&other, &n1}};
    Street out{11, {&n1, &other}};
    n1.addIngoingEdge(&in);
    n1.addOutgoingEdge(&out);

    dsf::Node n2 = n1;  // copy ctor
    CHECK_EQ(n2.id(), 7);
    REQUIRE(n2.geometry().has_value());
    CHECK_EQ(n2.geometry()->x(), 3.0);
    CHECK_EQ(n2.name(), "A node");
    CHECK_EQ(n2.ingoingEdges().size(), 1);
    CHECK_EQ(n2.outgoingEdges().size(), 1);

    dsf::Node n3{0};
    n3 = n1;  // assignment
    CHECK_EQ(n3.id(), 7);
    CHECK_EQ(n3.name(), "A node");
    // Copies share the (non-owned) edges
    CHECK_EQ(n3.ingoingEdges().front(), &in);
    CHECK_EQ(n3.outgoingEdges().front(), &out);
  }

  SUBCASE("Setters and edge additions") {
    dsf::Node n{8};
    n.setId(9);
    CHECK_EQ(n.id(), 9);
    n.setGeometry(dsf::geometry::Point{4.5, -1.2});
    REQUIRE(n.geometry().has_value());
    CHECK_EQ(n.geometry()->x(), 4.5);
    n.setName("Test node");
    CHECK_EQ(n.name(), "Test node");

    dsf::Node other{0};
    Street in{20, {&other, &n}};
    Street out{30, {&n, &other}};
    n.addIngoingEdge(&in);
    CHECK_EQ(n.ingoingEdges().size(), 1);
    CHECK_EQ(n.ingoingEdges().front(), &in);

    n.addOutgoingEdge(&out);
    CHECK_EQ(n.outgoingEdges().size(), 1);
    CHECK_EQ(n.outgoingEdges().front(), &out);

    // adding duplicate should throw
    CHECK_THROWS_AS(n.addIngoingEdge(&in), std::invalid_argument);
    CHECK_THROWS_AS(n.addOutgoingEdge(&out), std::invalid_argument);
    // and so should adding a null edge or one not linked to this node
    CHECK_THROWS_AS(n.addIngoingEdge(nullptr), std::invalid_argument);
    CHECK_THROWS_AS(n.addOutgoingEdge(&in), std::invalid_argument);
  }
}

TEST_CASE("Intersection") {
  SUBCASE("Constructor") {
    constexpr dsf::Id id = 1;
    constexpr double lat = 2.5;
    constexpr double lon = 3.5;
    Intersection intersection{id};
    CHECK_EQ(intersection.id(), id);
    CHECK_FALSE(intersection.geometry().has_value());
    CHECK_EQ(intersection.capacity(), 1);
    CHECK_EQ(intersection.transportCapacity(), 1);
    CHECK(intersection.name().empty());
    Intersection intersection2{id, dsf::geometry::Point{lon, lat}};
    CHECK_EQ(intersection2.id(), id);
    CHECK(intersection2.geometry().has_value());
    CHECK_EQ(intersection2.geometry().value().x(), lon);
    CHECK_EQ(intersection2.geometry().value().y(), lat);
    CHECK_EQ(intersection2.capacity(), 1);
    CHECK_EQ(intersection2.transportCapacity(), 1);
    CHECK(intersection2.name().empty());
  }

  SUBCASE("Agent management and priorities") {
    Intersection intersection{42};
    intersection.setCapacity(3);
    // Add agents with different angles
    auto agent1 = std::make_unique<dsf::mobility::Agent>(1, 1);
    auto agent2 = std::make_unique<dsf::mobility::Agent>(2, 2);
    auto agent3 = std::make_unique<dsf::mobility::Agent>(3, 3);
    intersection.addAgent(10.0, std::move(agent1));
    intersection.addAgent(5.0, std::move(agent2));
    intersection.addAgent(20.0, std::move(agent3));
    CHECK_EQ(intersection.nAgents(), 3);
    CHECK(intersection.isFull());
    // Density calculation
    CHECK_EQ(intersection.density(), doctest::Approx(1.0));
    // Street priorities
    dsf::small_unordered_set<dsf::Id> priorities{100, 101};
    Intersection other{0};
    Street street100{100, {&other, &intersection}};
    Street street101{101, {&other, &intersection}};
    intersection.addIngoingEdge(&street100);
    intersection.addIngoingEdge(&street101);
    intersection.setStreetPriorities(priorities);
    CHECK_EQ(intersection.streetPriorities(), priorities);
    intersection.addStreetPriority(100);
    CHECK(intersection.streetPriorities().contains(100));
    // Error on adding non-existent street priority
    CHECK_THROWS_AS(intersection.addStreetPriority(999), std::invalid_argument);
  }

  SUBCASE("Capacity and error handling") {
    Intersection intersection{99};
    intersection.setCapacity(2);
    auto agent1 = std::make_unique<dsf::mobility::Agent>(1, 1);
    auto agent2 = std::make_unique<dsf::mobility::Agent>(2, 2);
    intersection.addAgent(0.0, std::move(agent1));
    intersection.addAgent(1.0, std::move(agent2));
    CHECK(intersection.isFull());
    auto agent3 = std::make_unique<dsf::mobility::Agent>(3, 3);
    CHECK_THROWS_AS(intersection.addAgent(2.0, std::move(agent3)), std::runtime_error);
    // Lowering capacity below current agent count throws
    CHECK_THROWS_AS(intersection.setCapacity(1), std::runtime_error);
  }

  SUBCASE("Single parameter addAgent") {
    Intersection intersection{50};
    intersection.setCapacity(3);
    // Add agents using single parameter version (without explicit angle)
    auto agent1 = std::make_unique<dsf::mobility::Agent>(0, 10);
    auto agent2 = std::make_unique<dsf::mobility::Agent>(1, 20);
    auto agent3 = std::make_unique<dsf::mobility::Agent>(2, 30);

    intersection.addAgent(std::move(agent1));
    CHECK_EQ(intersection.nAgents(), 1);

    intersection.addAgent(std::move(agent2));
    CHECK_EQ(intersection.nAgents(), 2);

    intersection.addAgent(std::move(agent3));
    CHECK_EQ(intersection.nAgents(), 3);
    CHECK(intersection.isFull());

    // Verify that adding another agent when full throws an error
    auto agent4 = std::make_unique<dsf::mobility::Agent>(3, 40);
    CHECK_THROWS_AS(intersection.addAgent(std::move(agent4)), std::runtime_error);
  }
}

TEST_CASE("TrafficLight") {
  using TrafficLightPhase = dsf::mobility::TrafficLightPhase;

  SUBCASE("Constructor") {
    GIVEN("A traffic light object") {
      TrafficLight tl{0, dsf::geometry::Point{0., 0.}};
      tl.addPhase(TrafficLightPhase{60});
      THEN("The traffic light is created with the correct id and cycle time") {
        CHECK_EQ(tl.id(), 0);
        CHECK_EQ(tl.cycleTime(), 60);
      }
    }
    GIVEN("A node object") {
      Intersection intersection(0, dsf::geometry::Point{1., 2.});
      WHEN("The node is converted to a traffic light") {
        TrafficLight tl(intersection);
        tl.addPhase(TrafficLightPhase{60});
        THEN("The traffic light is created with correct parameters") {
          CHECK_EQ(tl.id(), 0);
          CHECK_EQ(tl.cycleTime(), 60);
          CHECK(tl.geometry().has_value());
          CHECK_EQ(tl.geometry().value().x(), 1.);
          CHECK_EQ(tl.geometry().value().y(), 2.);
        }
      }
    }
  }
  SUBCASE("Light cycle") {
    GIVEN("A traffic light object with two phases") {
      TrafficLight tl{0, dsf::geometry::Point{0., 0.}};
      tl.setAllowFreeTurns(true);

      TrafficLightPhase phase0{1};
      phase0.addGreen(0, dsf::Direction::RIGHT);
      phase0.addGreen(0, dsf::Direction::STRAIGHT);

      TrafficLightPhase phase1{1};
      phase1.addGreen(0);

      tl.addPhase(phase0);
      tl.addPhase(phase1);

      THEN("The first phase resolves only right and straight movements") {
        CHECK(tl.isGreen(0, dsf::Direction::RIGHT));
        CHECK(tl.isGreen(0, dsf::Direction::STRAIGHT));
        CHECK_FALSE(tl.isGreen(0, dsf::Direction::LEFT));
        CHECK_FALSE(tl.isGreen(0, dsf::Direction::UTURN));
      }

      WHEN("We increase counter") {
        ++tl;
        THEN("The second phase makes all movements green") {
          CHECK(tl.isGreen(0, dsf::Direction::RIGHT));
          CHECK(tl.isGreen(0, dsf::Direction::STRAIGHT));
          CHECK(tl.isGreen(0, dsf::Direction::LEFT));
          CHECK(tl.isGreen(0, dsf::Direction::UTURN));
        }
        ++tl;
        THEN("The cycle wraps back to the first phase") {
          CHECK(tl.isGreen(0, dsf::Direction::RIGHT));
          CHECK(tl.isGreen(0, dsf::Direction::STRAIGHT));
          CHECK_FALSE(tl.isGreen(0, dsf::Direction::LEFT));
          CHECK_FALSE(tl.isGreen(0, dsf::Direction::UTURN));
        }
      }
    }
  }
  SUBCASE("Phase management") {
    GIVEN("A traffic light without phases") {
      TrafficLight tl{0, dsf::geometry::Point{0., 0.}};
      THEN("It does nothing and follows the free-turn policy") {
        ++tl;
        tl.advanceBy(3);
        tl.restore();  // no snapshot: ignored
        CHECK_EQ(tl.counter(), 0);
        CHECK_FALSE(tl.isGreen(0, dsf::Direction::ANY));
        tl.setAllowFreeTurns(true);
        CHECK(tl.isGreen(0, dsf::Direction::ANY));
      }
      THEN("Phases with zero duration are rejected") {
        CHECK_THROWS_AS(tl.addPhase(TrafficLightPhase{0}), std::invalid_argument);
        CHECK_THROWS_AS(tl.setPhases({TrafficLightPhase{0}}), std::invalid_argument);
      }
      WHEN("We set a compound-direction phase and a second phase") {
        TrafficLightPhase phase0{3};
        phase0.addGreen(0, dsf::Direction::RIGHTANDSTRAIGHT);
        tl.setPhases({phase0, TrafficLightPhase{2}});
        THEN("Simple directions fall back on the compound one, but not vice versa") {
          CHECK(tl.isGreen(0, dsf::Direction::RIGHT));
          CHECK(tl.isGreen(0, dsf::Direction::STRAIGHT));
          CHECK_FALSE(tl.isGreen(0, dsf::Direction::LEFTANDSTRAIGHT));
          CHECK(tl.isDefault());
        }
        THEN("A modified phase is reset to its default") {
          tl.phase(0).setDuration(5);
          CHECK_FALSE(tl.isDefault());
          // 6 ticks consume the 5-tick first phase and 1 tick of the second
          tl.advanceBy(6);
          CHECK_EQ(tl.currentPhaseIndex(), 1);
          CHECK_EQ(tl.counter(), 1);
          tl.reset();
          CHECK(tl.isDefault());
          CHECK_EQ(tl.currentPhaseIndex(), 0);
          CHECK_EQ(tl.counter(), 0);
        }
        THEN("Clearing removes phases and defaults") {
          tl.clearPhases();
          CHECK(tl.phases().empty());
          CHECK(tl.defaultPhases().empty());
          CHECK_EQ(tl.cycleTime(), 0);
        }
      }
    }
  }
  SUBCASE("Snapshot restore") {
    GIVEN("A traffic light with an empty phase list") {
      TrafficLight tl{0, dsf::geometry::Point{0., 0.}};
      tl.snapshot();

      WHEN("A phase is added after the snapshot") {
        tl.addPhase(TrafficLightPhase{60});
        CHECK_EQ(tl.phases().size(), 1);

        WHEN("The snapshot is restored") {
          tl.restore();
          THEN("The empty phase list is restored") {
            CHECK(tl.phases().empty());
            CHECK_EQ(tl.cycleTime(), 0);
          }
        }
      }
    }
  }
  // SUBCASE("Phase") {
  //   /// This tests the phase.
  //   /// GIVEN: A TrafficLight
  //   /// WHEN: The phase is set to update after a green-red cycle
  //   /// THEN: It's checked that the current gree-red cycle is not affected
  //   /// and ultimately it's checked that on the next green-red cycle the phase is updated correctly
  //   TrafficLight trafficLight{0};
  //   trafficLight.setDelay(std::make_pair(5, 7));
  //   trafficLight.setPhaseAfterCycle(6);

  //   for (size_t i = 0; i < 12; ++i) {
  //     trafficLight.increaseCounter();
  //   }
  //   CHECK_FALSE(trafficLight.isGreen());
  //   trafficLight.increaseCounter();
  //   CHECK_FALSE(trafficLight.isGreen());

  //   trafficLight.setPhase(0);
  //   CHECK(trafficLight.isGreen());

  //   for (size_t i = 0; i < 12; ++i) {
  //     trafficLight.increaseCounter();
  //   }
  //   CHECK(trafficLight.isGreen());
  // }
  // SUBCASE("Asymmetric traffic light") {
  //   /// This tests the asymmetric traffic light.
  //   /// GIVEN: A TrafficLight
  //   /// WHEN: The asymmetric traffic light is set
  //   /// THEN: The asymmetric traffic light is set correctly
  //   TrafficLight trafficLight{0};
  //   trafficLight.setDelay(std::make_pair(5, 3));
  //   for (size_t i = 0; i < 8; ++i) {
  //     if (i < 5) {
  //       CHECK(trafficLight.isGreen());
  //     } else {
  //       CHECK_FALSE(trafficLight.isGreen());
  //     }
  //     trafficLight.increaseCounter();
  //   }
  //   CHECK(trafficLight.isGreen());
  // }
  // SUBCASE("Dynamic traffic light") {
  //   GIVEN("A traffic ligth object with set delay") {
  //     TrafficLight tl{0};
  //     tl.setDelay(std::make_pair(5, 3));
  //     WHEN("The delay is set with a green value smaller than the previous one") {
  //       tl.increaseCounter();
  //       tl.increaseCounter();
  //       tl.increaseCounter();
  //       tl.setDelay(std::make_pair(2, 3));
  //       THEN("It is green for two cycles") {
  //         CHECK(tl.isGreen());
  //         tl.increaseCounter();
  //         CHECK(tl.isGreen());
  //         tl.increaseCounter();
  //         CHECK_FALSE(tl.isGreen());
  //       }
  //     }
  //     WHEN("The delay is set with a red value smaller than the previous one") {
  //       tl.increaseCounter();
  //       tl.increaseCounter();
  //       tl.increaseCounter();
  //       tl.increaseCounter();
  //       tl.increaseCounter();
  //       tl.setDelay(std::make_pair(1, 3));
  //       THEN("It is red for one cycles") {
  //         CHECK_FALSE(tl.isGreen());
  //         tl.increaseCounter();
  //         CHECK(tl.isGreen());
  //       }
  //     }
  //   }
  // }
}

TEST_CASE("Station") {
  SUBCASE("Constructors") {
    constexpr dsf::Id id = 1;
    constexpr dsf::Delay managementTime = 2;
    constexpr double lat = 2.5;
    constexpr double lon = 3.5;
    GIVEN("A Station object") {
      WHEN("The Station is created using only an Id") {
        Station station{id, managementTime};
        THEN("Parameters are set correctly") {
          CHECK_EQ(station.id(), id);
          CHECK_EQ(station.managementTime(), managementTime);
          CHECK_EQ(station.capacity(), 1);
          CHECK_EQ(station.transportCapacity(), 1);
          CHECK(station.name().empty());
          CHECK(station.isStation());
          CHECK_EQ(station.congestion(), 0);
        }
      }
      WHEN("The Station is created using an Id and coordinates") {
        Station station{id, dsf::geometry::Point(lat, lon), managementTime};
        THEN("Parameters are set correctly") {
          CHECK_EQ(station.id(), id);
          CHECK_EQ(station.managementTime(), managementTime);
          CHECK_EQ(station.capacity(), 1);
          CHECK_EQ(station.transportCapacity(), 1);
          CHECK(station.name().empty());
        }
      }
      WHEN("The Station is created from a junction") {
        Intersection base{id, dsf::geometry::Point(lat, lon)};
        base.setCapacity(2);
        base.setTransportCapacity(3);
        base.setName("S0001");
        Station station{base, managementTime};
        THEN("Parameters are set correctly, with a track per unit of capacity") {
          CHECK_EQ(station.id(), id);
          CHECK_EQ(station.managementTime(), managementTime);
          CHECK_EQ(station.capacity(), 2);
          CHECK_EQ(station.transportCapacity(), 3);
          CHECK_EQ(station.name(), "S0001");
          CHECK_EQ(station.nFreeTracks(0), 2);
        }
      }
    }
  }
  SUBCASE("Enqueue and dequeue") {
    auto const makeTrain = [](dsf::Id const trainId,
                              dsf::train_t const type,
                              std::size_t const queueNumber) {
      auto pTrain{std::make_unique<dsf::mobility::Train>(
          trainId,
          0,
          std::string{},
          type,
          std::vector<dsf::mobility::TrainStop>{{1, 0, 10}, {2, 20, 20}})};
      pTrain->setQueueNumber(queueNumber);
      return pTrain;
    };
    GIVEN("A Station object") {
      Station station{1, 2};
      WHEN("A train is enqueued") {
        station.enqueue(makeTrain(1, dsf::train_t::BUS, 0));
        THEN("The train is in the station") {
          CHECK_EQ(station.density(), doctest::Approx(1.));
          CHECK(station.isFull());
          CHECK_EQ(station.dequeue(1)->id(), 1);
          CHECK_FALSE(station.isFull());
        }
        THEN("A train which is not in the station cannot be dequeued") {
          CHECK_THROWS_AS(station.dequeue(2), std::invalid_argument);
        }
      }
      WHEN("Multiple trains are enqueued") {
        station.enqueue(makeTrain(1, dsf::train_t::RV, 1));
        station.enqueue(makeTrain(2, dsf::train_t::FRECCIAROSSA, 3));
        station.enqueue(makeTrain(3, dsf::train_t::RV, 0));
        station.enqueue(makeTrain(4, dsf::train_t::FRECCIAROSSA, 2));
        THEN("They are kept by type, then by queue number") {
          std::vector<dsf::Id> ids;
          for (auto const& pTrain : station.trains()) {
            ids.push_back(pTrain->id());
          }
          CHECK_EQ(ids, std::vector<dsf::Id>{4, 2, 3, 1});
        }
      }
    }
  }
  SUBCASE("Tracks") {
    GIVEN("A station with two tracks and a management time of 5") {
      Station station{1, 5};
      station.setCapacity(2);
      THEN("Both tracks are free") {
        CHECK_EQ(station.nFreeTracks(0), 2);
        CHECK_EQ(station.nextFreeTime(), 0);
      }
      THEN("It cannot have zero tracks") {
        CHECK_THROWS_AS(station.setCapacity(0), std::invalid_argument);
      }
      WHEN("A train departs at time 10") {
        station.occupyTrack(10);
        THEN("One track is busy until time 15") {
          CHECK_EQ(station.nFreeTracks(10), 1);
          CHECK_EQ(station.nFreeTracks(14), 1);
          CHECK_EQ(station.nFreeTracks(15), 2);
          CHECK_EQ(station.nextFreeTime(), 0);
        }
        AND_WHEN("Another train departs at time 11") {
          station.occupyTrack(11);
          THEN("No track is free before time 15") {
            CHECK_EQ(station.nFreeTracks(11), 0);
            CHECK_EQ(station.nextFreeTime(), 15);
            CHECK_EQ(station.nFreeTracks(15), 1);
            CHECK_EQ(station.nFreeTracks(16), 2);
          }
          AND_WHEN("A track is added") {
            station.setCapacity(3);
            THEN("It is free") { CHECK_EQ(station.nFreeTracks(11), 1); }
          }
        }
      }
    }
  }
}

TEST_CASE("TrafficLight formatting") {
  using TrafficLightPhase = dsf::mobility::TrafficLightPhase;

  SUBCASE("std::format TrafficLightPhase") {
    TrafficLightPhase phase{30};
    phase.addGreen(5, dsf::Direction::STRAIGHT);
    phase.addGreen(5, dsf::Direction::LEFT);

    std::string formatted = std::format("{}", phase);
    CHECK(formatted.find("Phase (duration: 30 ticks)") != std::string::npos);
    CHECK(formatted.find("street 5:") != std::string::npos);
    CHECK(formatted.find("STRAIGHT") != std::string::npos);
    CHECK(formatted.find("LEFT") != std::string::npos);
  }

  SUBCASE("std::format TrafficLight without phases") {
    TrafficLight tl{10, dsf::geometry::Point{0., 0.}};
    tl.setName("Intersection A");

    std::string formatted = std::format("{}", tl);
    CHECK(formatted.find("TrafficLight \"Intersection A\"") != std::string::npos);
    CHECK(formatted.find("(id 10)") != std::string::npos);
    CHECK(formatted.find("cycle=0 ticks") != std::string::npos);
    CHECK(formatted.find("phase 0/0") != std::string::npos);
    CHECK(formatted.find("counter=0") != std::string::npos);
  }

  SUBCASE("std::format TrafficLight with phases") {
    TrafficLight tl{20, dsf::geometry::Point{0., 0.}};
    tl.setName("Main Intersection");

    TrafficLightPhase phase1{40};
    phase1.addGreen(1, dsf::Direction::STRAIGHT);
    phase1.addGreen(1, dsf::Direction::LEFT);
    TrafficLightPhase phase2{50};
    phase2.addGreen(2, dsf::Direction::STRAIGHT);
    phase2.addGreen(2, dsf::Direction::RIGHT);

    tl.addPhase(phase1);
    tl.addPhase(phase2);

    std::string formatted = std::format("{}", tl);
    CHECK(formatted.find("TrafficLight \"Main Intersection\"") != std::string::npos);
    CHECK(formatted.find("(id 20)") != std::string::npos);
    CHECK(formatted.find("cycle=90 ticks") != std::string::npos);
    CHECK(formatted.find("phase 0/2") != std::string::npos);
    CHECK(formatted.find("Phase (duration: 40 ticks)") != std::string::npos);
    CHECK(formatted.find("Phase (duration: 50 ticks)") != std::string::npos);
    CHECK(formatted.find("street 1:") != std::string::npos);
    CHECK(formatted.find("street 2:") != std::string::npos);
    CHECK(formatted.find("STRAIGHT") != std::string::npos);
    CHECK(formatted.find("LEFT") != std::string::npos);
    CHECK(formatted.find("RIGHT") != std::string::npos);
  }

  SUBCASE("std::format TrafficLight after counter increment") {
    TrafficLight tl{30, dsf::geometry::Point{0., 0.}};
    tl.setName("Test Light");
    tl.addPhase(TrafficLightPhase{60});
    ++tl;
    ++tl;
    ++tl;

    std::string formatted = std::format("{}", tl);
    CHECK(formatted.find("counter=3") != std::string::npos);
  }
}
TEST_CASE("RoadJunction and Intersection formatting") {
  SUBCASE("std::format RoadJunction") {
    dsf::mobility::RoadJunction junction{7};
    CHECK_EQ(junction.density(), 0.);
    CHECK(junction.isFull());
    CHECK_EQ(
        std::format("{}", junction),
        "RoadJunction(id: 7, name: , capacity: 1, transportCapacity: 1, coords: N/A)");
    dsf::mobility::RoadJunction located{8, dsf::geometry::Point{1., 2.}};
    CHECK(std::format("{}", located).find("coords: POINT (1 2))") != std::string::npos);
  }

  SUBCASE("std::format Intersection with edges and coordinates") {
    Intersection intersection{9, dsf::geometry::Point{1., 2.}};
    Intersection other{0};
    Street in{3, {&other, &intersection}};
    Street out{4, {&intersection, &other}};
    intersection.addIngoingEdge(&in);
    intersection.addOutgoingEdge(&out);
    std::string formatted = std::format("{}", intersection);
    CHECK(formatted.find("ingoing edges: 3 ") != std::string::npos);
    CHECK(formatted.find("outgoing edges: 4 ") != std::string::npos);
    CHECK(formatted.find("coords: POINT (1 2))") != std::string::npos);
  }

  SUBCASE("Roundabout density") {
    dsf::mobility::Roundabout roundabout{10};
    roundabout.setCapacity(2);
    roundabout.enqueue(std::make_unique<dsf::mobility::Agent>(0, 0));
    CHECK_EQ(roundabout.density(), doctest::Approx(0.5));
    CHECK_FALSE(roundabout.isFull());
  }
}
