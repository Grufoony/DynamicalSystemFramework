#include "dsf/utility/small_unordered_set.hpp"

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include <vector>

using dsf::small_unordered_set;

TEST_CASE("small_unordered_set") {
  SUBCASE("Default constructor") {
    small_unordered_set<int> const set;
    CHECK(set.empty());
    CHECK_EQ(set.size(), 0);
    CHECK_FALSE(set.contains(0));
  }
  SUBCASE("Initializer list removes duplicates and keeps insertion order") {
    small_unordered_set<int> const set{6, 2, 4, 2};
    CHECK_EQ(set.size(), 3);
    CHECK_EQ(std::vector<int>(set.begin(), set.end()), std::vector<int>{6, 2, 4});
  }
  SUBCASE("insert") {
    small_unordered_set<int> set;
    CHECK(set.insert(5));
    CHECK(set.insert(1));
    CHECK(set.insert(3));
    CHECK_FALSE(set.insert(3));
    CHECK_EQ(set.size(), 3);
    CHECK_EQ(std::vector<int>(set.begin(), set.end()), std::vector<int>{5, 1, 3});
  }
  SUBCASE("contains") {
    small_unordered_set<int> const set{1, 3, 5};
    CHECK(set.contains(1));
    CHECK(set.contains(3));
    CHECK(set.contains(5));
    CHECK_FALSE(set.contains(0));
    CHECK_FALSE(set.contains(2));
    CHECK_FALSE(set.contains(6));
  }
  SUBCASE("Equality does not depend on insertion order") {
    small_unordered_set<int> a;
    a.insert(3);
    a.insert(1);
    small_unordered_set<int> b;
    b.insert(1);
    b.insert(3);
    CHECK_EQ(a, b);
    CHECK_EQ(a, small_unordered_set<int>{3, 1, 3});
    CHECK_NE(a, small_unordered_set<int>{1});
    CHECK_NE(a, small_unordered_set<int>{1, 2});
  }
}
