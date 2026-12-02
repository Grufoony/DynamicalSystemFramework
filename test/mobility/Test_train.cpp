#include <limits>
#include <stdexcept>
#include <vector>

#include "dsf/mobility/Train.hpp"

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

using Train = dsf::mobility::Train;
using TrainStop = dsf::mobility::TrainStop;

TEST_CASE("Train") {
  SUBCASE("Constructor") {
    GIVEN("A timetable with three stops") {
      // Stations 3, 5 and 8: departure at 10, stop from 20 to 22, arrival at 30
      std::vector<TrainStop> const stops{{3, 0, 10}, {5, 20, 22}, {8, 30, 99}};
      WHEN("A train is constructed") {
        Train train{7, 4, "R 1234", dsf::train_t::R, stops};
        THEN("It waits at its first stop") {
          CHECK_EQ(train.id(), 7);
          CHECK_EQ(train.spawnTime(), 4);
          CHECK_EQ(train.name(), "R 1234");
          CHECK_EQ(train.type(), dsf::train_t::R);
          CHECK_EQ(train.stops().size(), 3);
          CHECK_EQ(train.srcNodeId(), 3);
          CHECK_EQ(train.stopIndex(), 0);
          CHECK_EQ(train.stationId(), 3);
          CHECK_FALSE(train.isAtLastStop());
          CHECK_EQ(train.departure(), 10);
          CHECK_EQ(train.scheduledTravelTime(), 10);
          CHECK_EQ(train.duration(), 20);
          CHECK_EQ(train.meanArrivalDelay(), 0.);
          CHECK_EQ(train.meanDepartureDelay(), 0.);
          CHECK_EQ(train.congestion(), 0);
        }
      }
    }
    GIVEN("A timetable with a single stop") {
      THEN("The train cannot be constructed") {
        CHECK_THROWS_AS(Train(0, 0, "", dsf::train_t::R, {{3, 0, 10}}),
                        std::invalid_argument);
      }
    }
  }
  SUBCASE("Departures") {
    GIVEN("A train with three stops") {
      Train train{0, 0, "", dsf::train_t::RV, {{3, 0, 10}, {5, 20, 22}, {8, 30, 99}}};
      WHEN("It leaves on time and reaches its next stop early") {
        train.depart(19);
        THEN("It plans to leave that stop on schedule") {
          CHECK_EQ(train.stopIndex(), 1);
          CHECK_EQ(train.stationId(), 5);
          CHECK_EQ(train.freeTime(), 19);
          CHECK_EQ(train.departure(), 22);
          CHECK_EQ(train.scheduledTravelTime(), 8);
          CHECK_EQ(train.meanArrivalDelay(), doctest::Approx(-1.));
          CHECK_EQ(train.meanDepartureDelay(), doctest::Approx(0.));
        }
      }
      WHEN("It reaches its next stop at the scheduled departure") {
        train.depart(22);
        THEN("It plans to leave at once") { CHECK_EQ(train.departure(), 22); }
      }
      WHEN("It reaches its next stop after the scheduled departure") {
        train.depart(25);
        THEN("It plans to leave one time step after its arrival") {
          CHECK_EQ(train.departure(), 26);
        }
      }
      WHEN("Its departure is postponed") {
        train.postpone(11);
        train.postpone(15);
        THEN("The postponements are counted") {
          CHECK_EQ(train.departure(), 15);
          CHECK_EQ(train.congestion(), 2);
        }
        AND_WHEN("It travels to its last stop") {
          train.depart(19);  // Left 5 late, 1 early
          train.postpone(25);
          train.depart(33);  // Left 3 late, 3 late
          THEN("Its delays are averaged over the stops") {
            CHECK_EQ(train.meanArrivalDelay(), doctest::Approx(1.));
            CHECK_EQ(train.meanDepartureDelay(), doctest::Approx(4.));
            CHECK_EQ(train.congestion(), 3);
          }
          THEN("It has no more departures") {
            CHECK(train.isAtLastStop());
            CHECK_EQ(train.stationId(), 8);
            CHECK_EQ(train.freeTime(), 33);
            CHECK_EQ(train.departure(), std::numeric_limits<std::time_t>::max());
            CHECK_THROWS_AS(train.depart(40), std::logic_error);
            CHECK_THROWS_AS(train.scheduledTravelTime(), std::logic_error);
          }
        }
      }
    }
  }
  SUBCASE("Type and queue number") {
    Train train{0, 0, "", dsf::train_t::FRECCIAROSSA, {{0, 0, 0}, {1, 1, 1}}};
    train.setType(dsf::train_t::IC);
    train.setQueueNumber(12);
    CHECK_EQ(train.type(), dsf::train_t::IC);
    CHECK_EQ(train.queueNumber(), 12);
  }
}
