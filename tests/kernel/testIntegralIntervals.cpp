/**
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU Lesser General Public License as
 *  published by the Free Software Foundation, either version 3 of the
 *  License, or  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 **/

/**
 * @file testIntegralIntervals.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2022/07/01
 *
 * Functions for testing class IntegralIntervals.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <algorithm>
#include <cstdint>
#include <iterator>
#include <limits>
#include <random>
#include <ranges>
#include <set>
#include <stdexcept>
#include <vector>

#if __has_include(<boost/multiprecision/cpp_int.hpp>)
#include <boost/multiprecision/cpp_int.hpp>
#define DGTAL_TEST_HAS_CPP_INT 1
#endif

#include "DGtal/kernel/IntegralIntervals.h"
#include "DGtalCatch.h"
///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;


///////////////////////////////////////////////////////////////////////////////
// Functions for testing class IntegralIntervals.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "IntegralIntervals< int > unit tests", "[intervals]" )
{
  typedef int Integer;
  typedef IntegralIntervals< Integer > Intervals;

  WHEN( "Inserting and erasing intervals" ) {
    Intervals V;
    std::set<Integer> reference;
    std::mt19937 random(20221107);
    std::uniform_int_distribution<int> start(-500, 500);
    std::uniform_int_distribution<int> length(0, 9);

    for (int step = 0; step < 1500; ++step)
    {
      const int lo = start(random);
      const int hi = lo + length(random);
      INFO("step = " << step << ", interval = [" << lo << ", " << hi << "]");
      if (step < 500 || (step >= 1000 && step % 2 == 0))
      {
        V.insert(lo, hi);
        for (int x = lo; x <= hi; ++x) reference.insert(x);
      }
      else
      {
        V.erase(lo, hi);
        for (int x = lo; x <= hi; ++x) reference.erase(x);
      }
      REQUIRE(V.isValid());
      REQUIRE(V.size() == reference.size());
      REQUIRE(V.integerSet() == reference);
    }
  }
}

SCENARIO( "IntegralIntervals< int > set operations tests", "[intervals]" )
{
  typedef int Integer;
  typedef IntegralIntervals< Integer > Intervals;

  std::set< int > X,Y;
  std::mt19937 random(20221108);
  std::uniform_int_distribution<int> value(-500, 499);
  for ( int i = 0; i < 1000; i++ ) X.insert( value(random) );
  for ( int i = 0; i < 1000; i++ ) Y.insert( value(random) );
  Intervals A( X.cbegin(), X.cend() );
  Intervals B( Y.cbegin(), Y.cend() );
  std::vector< int > X_cup_Y, X_cap_Y, X_minus_Y, X_delta_Y;
  std::set_union( X.cbegin(), X.cend(), Y.cbegin(), Y.cend(),
                  std::back_inserter( X_cup_Y ) );
  std::set_intersection( X.cbegin(), X.cend(), Y.cbegin(), Y.cend(),
                         std::back_inserter( X_cap_Y ) );
  std::set_difference( X.cbegin(), X.cend(), Y.cbegin(), Y.cend(),
                       std::back_inserter( X_minus_Y ) );
  std::set_symmetric_difference( X.cbegin(), X.cend(), Y.cbegin(), Y.cend(),
                                 std::back_inserter( X_delta_Y ) );
  Intervals A_cup_B = A.set_union( B );
  Intervals A_cap_B = A.set_intersection( B );
  Intervals A_minus_B = A.set_difference( B );
  Intervals A_delta_B = A.set_symmetric_difference( B );
  THEN( "Interval can be constructed from sets" ) {
    REQUIRE( X == A.integerSet() );
    REQUIRE( Y == B.integerSet() );
  }
  THEN( "Set operations on intervals are correct" ) {
    REQUIRE( A_cup_B.isValid() );
    REQUIRE( X_cup_Y == A_cup_B.integerVector() );
    REQUIRE( A_cap_B.isValid() );
    REQUIRE( X_cap_Y == A_cap_B.integerVector() );
    REQUIRE( A_minus_B.isValid() );
    REQUIRE( X_minus_Y == A_minus_B.integerVector() );
    REQUIRE( A_delta_B.isValid() );
    REQUIRE( X_delta_Y == A_delta_B.integerVector() );
  }
  THEN( "Inclusions are correct" ) {
    REQUIRE( A_cup_B.includes( A_cup_B ) );
    REQUIRE( A_cup_B.includes( A ) );
    REQUIRE( ! A_cup_B.equals( A ) );
    REQUIRE( ! A.includes( A_cup_B ) );
    REQUIRE( A_cup_B.includes( B ) );
    REQUIRE( ! B.includes( A_cup_B ) );
    REQUIRE( ! B.equals( A_cup_B ) );
    REQUIRE( A_cup_B.includes( A_cap_B ) );
    REQUIRE( ! A_cap_B.includes( A_cup_B ) );
    REQUIRE( A.includes( A_minus_B ) );
    REQUIRE( ! A_minus_B.includes( A ) );
    REQUIRE( A_cup_B.includes( A_delta_B ) );
    REQUIRE( ! A_delta_B.includes( A_cup_B ) );
    REQUIRE( ! A.includes( A_delta_B ) );
    REQUIRE( ! B.includes( A_delta_B ) );
  }
}

namespace
{
  // unit tests for a set-like API.
  template <typename Integer>
  void checkInterface()
  {
    using Intervals = IntegralIntervals<Integer>;
    using Container = typename Intervals::Container;
    static_assert(std::ranges::bidirectional_range<const Intervals>);

    Intervals s;
    REQUIRE(s.begin() == s.end());
    REQUIRE(s.rbegin() == s.rend());
    s.insert(-4, -2);
    s.insert(0, 2);
    const auto [position, inserted] = s.insert(-1);
    REQUIRE(inserted);
    REQUIRE(*position == -1);
    const Container merged{{-4, 2}};
    REQUIRE(s.data() == merged);

    const auto [same, duplicateInserted] = s.insert(-1);
    REQUIRE_FALSE(duplicateInserted);
    REQUIRE(*same == -1);
    s.erase(-2, 0);
    s.insert(5, 7);
    const Container split{{-4, -3}, {1, 2}, {5, 7}};
    REQUIRE(s.data() == split);
    REQUIRE(s.isValid());

    const std::vector<Integer> forward{-4, -3, 1, 2, 5, 6, 7};
    const std::vector<Integer> backward(forward.rbegin(), forward.rend());
    REQUIRE(std::ranges::equal(s, forward));
    REQUIRE(std::equal(s.rbegin(), s.rend(), backward.begin(), backward.end()));
    auto last = s.end();
    REQUIRE(*--last == 7);

    REQUIRE(s.contains(-3));
    REQUIRE_FALSE(s.contains(0));
    REQUIRE(s.find(0) == s.end());
    REQUIRE(*s.find(-3) == -3);
    REQUIRE(*s.lower_bound(-10) == -4);
    REQUIRE(*s.lower_bound(0) == 1);
    REQUIRE(*s.upper_bound(2) == 5);
    REQUIRE(s.upper_bound(7) == s.end());
    const auto [lo, hi] = s.equal_range(0);
    REQUIRE(lo == hi);
    REQUIRE(*lo == 1);

    REQUIRE(s.erase(0) == 0);
    auto next = s.erase(s.find(1));
    REQUIRE(*next == 2);
    next = s.erase(s.find(-3), s.find(6));
    REQUIRE(*next == 6);
    const Container remaining{{-4, -4}, {6, 7}};
    REQUIRE(s.data() == remaining);
    next = s.erase(next, s.end());
    REQUIRE(next == s.end());
    s.erase(s.data().front());
    REQUIRE(s.empty());

    s.insert(-4, -2);
    s.insert(0, 2);
    s.insert(4, 6);
    s.erase(-3, 5);
    const Container trimmed{{-4, -4}, {6, 6}};
    REQUIRE(s.data() == trimmed);
    s.add(s);
    REQUIRE(s.data() == trimmed);
    REQUIRE(s.set_difference(s).empty());
    s.subtract(s);
    REQUIRE(s.empty());
  }

  // unit tests for checking limit integer bounds and overflows.
  template <typename Integer>
  void checkNativeBounds()
  {
    using Intervals = IntegralIntervals<Integer>;
    using Limits = std::numeric_limits<Integer>;
    using Size = typename Intervals::size_type;

    const Integer min = Limits::min();
    const Integer max = Limits::max();
    Intervals s{max, min};
    const std::vector<Integer> endpoints{min, max};
    REQUIRE(s.isValid());
    REQUIRE(s.integerVector() == endpoints);
    REQUIRE(s.size() == 2);
    REQUIRE(*s.lower_bound(min) == min);
    REQUIRE(s.upper_bound(max) == s.end());
    REQUIRE(s.erase(min) == 1);
    REQUIRE(s.erase(max) == 1);
    REQUIRE(s.empty());

    s.insert(min, max);
    constexpr int bits = Limits::digits + 1;
    if constexpr (bits < std::numeric_limits<Size>::digits)
      REQUIRE(s.size() == (Size{1} << bits));
    else
      REQUIRE_THROWS_AS(s.size(), std::overflow_error);

    s.erase(Integer(min + 1), Integer(max - 1));
    REQUIRE(s.integerVector() == endpoints);
    REQUIRE(s.isValid());

    const Intervals nearMin{min};
    const Intervals nearMax{max};
    REQUIRE_THROWS_AS(nearMin.starOfCells(), std::overflow_error);
    REQUIRE_THROWS_AS(nearMax.starOfPoints(), std::overflow_error);
    REQUIRE(nearMin.extremaOfCells().front() == min / 2);
    REQUIRE(nearMax.extremaOfCells().back() == max / 2 + 1);
  }

  // unit tests for topology services.
  template <typename Integer>
  void checkKhalimsky()
  {
    using Intervals = IntegralIntervals<Integer>;
    using Container = typename Intervals::Container;
    const Intervals s{-6, -3, 0, 2};
    const Container pointStar{{-13, -11}, {-7, -5}, {-1, 1}, {3, 5}};
    const Container cellStar{{-7, -5}, {-3, -3}, {-1, 3}};
    const std::vector<Integer> extrema{-3, -2, -1, 0, 1};
    REQUIRE(s.starOfPoints().data() == pointStar);
    REQUIRE(s.starOfCells().data() == cellStar);
    REQUIRE(s.extremaOfCells() == extrema);
  }
}

// checks bounded integer representations.
SCENARIO("IntegralIntervals with fixed-width signed integers", "[intervals]")
{
  checkInterface<std::int32_t>();
  checkInterface<std::int64_t>();
  checkNativeBounds<std::int32_t>();
  checkNativeBounds<std::int64_t>();
  checkKhalimsky<std::int32_t>();
  checkKhalimsky<std::int64_t>();
}

#ifdef DGTAL_TEST_HAS_CPP_INT
// checks unbounded integer representations.
SCENARIO("IntegralIntervals with arbitrary-precision integers", "[intervals]")
{
  using Integer = boost::multiprecision::cpp_int;
  using Intervals = IntegralIntervals<Integer>;
  checkInterface<Integer>();
  checkKhalimsky<Integer>();

  const Integer n = Integer(1) << 200;
  const Integer min = -n;
  Intervals wide;
  wide.insert(min, n);
  REQUIRE_THROWS_AS(wide.size(), std::overflow_error);

  Intervals interior;
  interior.insert(Integer(min + 1), Integer(n - 1));
  const Intervals::Container endpoints{{min, min}, {n, n}};
  REQUIRE(wide.set_difference(interior).data() == endpoints);
  REQUIRE(wide.set_intersection(interior) == interior);
  wide.erase(Integer(min + 1), Integer(n - 1));
  REQUIRE(wide.data() == endpoints);
  REQUIRE(wide.size() == 2);
  REQUIRE(wide.starOfPoints().size() == 6);
}
#endif
