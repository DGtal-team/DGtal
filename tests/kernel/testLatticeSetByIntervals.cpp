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
 * @file testLatticeSetByIntervals.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2022/07/02
 *
 * Functions for testing class LatticeSetByIntervals.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <algorithm>
#include <iterator>
#include <limits>
#include <random>
#include <ranges>
#include <set>
#include <stdexcept>
#include <vector>
#include "DGtal/base/Common.h"
#include "DGtal/helpers/StdDefs.h"
#include "DGtal/kernel/LatticeSetByIntervals.h"
#include "DGtalCatch.h"
///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;


///////////////////////////////////////////////////////////////////////////////
// Functions for testing class LatticeSetByIntervals.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "LatticeSetByIntervals< int > unit tests", "[lattice_set]" )
{
  typedef DGtal::Z3i::Space   Space;
  typedef Space::Point Point;
  typedef LatticeSetByIntervals< Space > LatticeSet;

  WHEN( "Inserting many points" ) {
    std::set< Point > S;
    LatticeSet        L;
    std::mt19937 random(20220702);
    unsigned int nb = 10000;
    for ( unsigned int i = 0; i < nb; i++ )
      {
        Point p( random() % 20, random() % 20, random() % 20 );
        S.insert( p );
        L.insert( p );
      }
    auto vec_L = L.toPointRange();
    std::sort( vec_L.begin(), vec_L.end() );
    const std::vector<Point> vec_S( S.begin(), S.end() );
    THEN( "The lattice set contains the same points as std::set< Point >" ) {
      REQUIRE( S.size() == L.size() );
      REQUIRE( L.size() == vec_L.size() );
      REQUIRE( vec_L == vec_S );
    }
    THEN( "One can create directly a lattice set from a range" ) {
      LatticeSet L2( S.begin(), S.end() );
      REQUIRE( L2.size() == S.size() );
    }
    THEN( "When erasing all elements from the lattice set, it becomes empty" ) {
      LatticeSet L2( S.begin(), S.end() );
      for ( auto&& p : S )
        L2.erase( p );
      REQUIRE( L2.empty() );
      REQUIRE( L2.data().empty() );
    }
  }
}

SCENARIO( "LatticeSetByIntervals< int > set operations tests", "[lattice_set]" )
{
  typedef DGtal::Z3i::Space   Space;
  typedef Space::Point Point;
  typedef LatticeSetByIntervals< Space > LatticeSet;

  std::set< Point > X,Y;
  std::mt19937 random(20220703);
  const int nb = 10000;
  const int R = 20;
  for ( auto i = 0; i < nb; i++ )
    {
      Point p( random() % R, random() % R, random() % R );
      X.insert( p );
      Point q( random() % R, random() % R, random() % R );
      Y.insert( q );
    }
  LatticeSet A( X.cbegin(), X.cend() );
  LatticeSet B( Y.cbegin(), Y.cend() );
  std::vector< Point > X_cup_Y, X_cap_Y, X_minus_Y, X_delta_Y;
  std::set_union( X.cbegin(), X.cend(), Y.cbegin(), Y.cend(),
                  std::back_inserter( X_cup_Y ) );
  std::set_intersection( X.cbegin(), X.cend(), Y.cbegin(), Y.cend(),
                         std::back_inserter( X_cap_Y ) );
  std::set_difference( X.cbegin(), X.cend(), Y.cbegin(), Y.cend(),
                       std::back_inserter( X_minus_Y ) );
  std::set_symmetric_difference( X.cbegin(), X.cend(), Y.cbegin(), Y.cend(),
                                 std::back_inserter( X_delta_Y ) );
  LatticeSet A_cup_B = A.set_union( B );
  LatticeSet A_cap_B = A.set_intersection( B );
  LatticeSet A_minus_B = A.set_difference( B );
  LatticeSet A_delta_B = A.set_symmetric_difference( B );
  THEN( "Lattice sets can be constructed from sets" ) {
    REQUIRE( X.size() ==  A.size() );
    REQUIRE( Y.size() ==  B.size() );
  }
  THEN( "Set operations on lattice sets are correct" ) {
    const auto sortedPoints = []( const LatticeSet& set ) {
      auto points = set.toPointRange();
      std::sort( points.begin(), points.end() );
      return points;
    };
    REQUIRE( sortedPoints( A_cup_B ) == X_cup_Y );
    REQUIRE( sortedPoints( A_cap_B ) == X_cap_Y );
    REQUIRE( sortedPoints( A_minus_B ) == X_minus_Y );
    REQUIRE( sortedPoints( A_delta_B ) == X_delta_Y );
  }
  THEN( "Inclusions are correct" ) {
    REQUIRE( ! A.equals( B ) );
    REQUIRE( A_cup_B.equals( A_cup_B ) );
    REQUIRE( A_cup_B.includes( A_cup_B ) );
    REQUIRE( A_cup_B.includes( A ) );
    REQUIRE( ! A_cup_B.equals( A ) );
    REQUIRE( ! A.includes( A_cup_B ) );
    REQUIRE( A_cup_B.includes( B ) );
    REQUIRE( ! B.includes( A_cup_B ) );
    REQUIRE( ! A_cup_B.equals( B ) );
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

SCENARIO( "LatticeSetByIntervals< int > 3d topology operations tests", "[lattice_set][3d]" )
{
  typedef DGtal::Z3i::Space   Space;
  typedef Space::Point Point;
  typedef LatticeSetByIntervals< Space > LatticeSet;
  std::mt19937 random(20220704);
  WHEN( "Computing the star of n isolated points, the number of cells is 27*n, and taking its skel brings back the n points" ) {
    std::vector< Point > X { {0,0,0}, {10,0,0}, {5,5,0}, {0,0,8} };
    LatticeSet P( X.cbegin(), X.cend() );
    auto StarP = P.starOfPoints();
    auto SkelStarP = StarP.skeletonOfCells();
    REQUIRE( P.size() == X.size() );
    REQUIRE( StarP.size() == 27 * X.size() );
    REQUIRE( SkelStarP.size() == X.size() );
  }
  WHEN( "Computing the star of n points consecutive along space diagonal, the number of cells is 26*n+1, and taking its skel brings back the n points" ) {
    std::vector< Point > X { {0,0,0}, {1,1,1}, {2,2,2}, {3,3,3} };
    LatticeSet P( X.cbegin(), X.cend() );
    auto StarP = P.starOfPoints();
    auto SkelStarP = StarP.skeletonOfCells();
    REQUIRE( P.size() == X.size() );
    REQUIRE( StarP.size() == ( 26 * X.size() + 1 ) );
    REQUIRE( SkelStarP.size() == X.size() );
  }
  WHEN( "Computing the star of n points consecutive along any axis, the number of cells is 18*n+9, and taking its skel brings back the n points" ) {
    std::vector< Point > X { {0,0,0}, {1,0,0}, {2,0,0}, {3,0,0} };
    for ( Dimension a = 0; a < 3; a++ )
      {
        LatticeSet P( X.cbegin(), X.cend(), a );
        auto StarP = P.starOfPoints();
        auto SkelStarP = StarP.skeletonOfCells();
        CAPTURE( StarP.toPointRange() );
        CAPTURE( SkelStarP.toPointRange() );
        CAPTURE( a );
        REQUIRE( P.size() == X.size() );
        REQUIRE( StarP.size() == ( 18 * X.size() + 9 ) );
        REQUIRE( SkelStarP.size() == X.size() );
      }
  }
  WHEN( "Computing the skeleton of the star of a random set of points X, Skel(Star(X)) = X" ) {
    std::vector< Point > X;
    for ( int i = 0; i < 1000; i++ )
      X.push_back( Point( random() % 10, random() % 10, random() % 10 ) );
    for ( Dimension a = 0; a < 3; a++ )
      {
        LatticeSet P( X.cbegin(), X.cend(), a );
        auto StarP = P.starOfPoints();
        auto SkelStarP = StarP.skeletonOfCells();
        REQUIRE( SkelStarP.size() == P.size() );
      }
  }
  WHEN( "Computing the skeleton of an open random set of cells O, O = Star(O), Skel(O) subset O and O = Star(Skel(O))" ) {
    std::vector< Point > X;
    for ( int i = 0; i < 50; i++ )
      X.push_back( Point( random() % 5, random() % 5, random() % 5 ) );
    for ( Dimension a = 0; a < 3; a++ )
      {
        LatticeSet C( X.cbegin(), X.cend(), a );
        auto O     = C.starOfCells();
        auto StarO = O.starOfCells();
        auto SkelO = O.skeletonOfCells();
        auto StarSkelO = SkelO.starOfCells();
        CAPTURE( O.axis() );
        CAPTURE( O.size() );
        CAPTURE( SkelO.size() );
        CAPTURE( StarSkelO.size() );
        CAPTURE( StarO.size() );
        REQUIRE( O.includes( SkelO ) );
        REQUIRE( StarSkelO.equals( O ) );
        REQUIRE( StarO.equals( O ) );
      }
  }
  WHEN( "Computing the skeleton of a random set of cells C, C subset Star(C), Skel(C) subset C, C subset Star(Skel(C)), Star(C) = Star(Skel(Star(C)))" ) {
    std::vector< Point > X;
    for ( int i = 0; i < 50; i++ )
      X.push_back( Point( random() % 5, random() % 5, random() % 5 ) );
    for ( Dimension a = 0; a < 3; a++ )
      {
        LatticeSet C( X.cbegin(), X.cend(), a );
        auto StarC = C.starOfCells();
        auto SkelC = C.skeletonOfCells( false );
        auto StarSkelC = SkelC.starOfCells();
        auto StarSkelStarC = StarC.skeletonOfCells().starOfCells();
        CAPTURE( C.axis() );
        CAPTURE( C.size() );
        CAPTURE( SkelC.size() );
        CAPTURE( StarSkelC.size() );
        CAPTURE( StarC.size() );
        CAPTURE( StarSkelStarC.size() );
        REQUIRE( StarC.includes( C ) );
        REQUIRE( C.includes( SkelC) );
        REQUIRE( StarSkelC.equals( StarC ) );
        REQUIRE( StarSkelStarC.equals( StarC ) );
      }
  }
}

SCENARIO( "LatticeSetByIntervals< int > 2d topology operations tests", "[lattice_set][2d]" )
{
  typedef DGtal::Z2i::Space   Space;
  typedef Space::Point Point;
  typedef LatticeSetByIntervals< Space > LatticeSet;
  std::mt19937 random(20220705);
  WHEN( "Computing the skeleton of an open random set of cells O, O = Star(O), Skel(O) subset O and O = Star(Skel(O))" ) {
    std::vector< Point > X;
    for ( int i = 0; i < 30; i++ )
      X.push_back( Point( random() % 10, random() % 10 ) );
    for ( Dimension a = 0; a < 2; a++ )
      {
        LatticeSet C( X.cbegin(), X.cend(), a );
        auto O     = C.starOfCells();
        auto StarO = O.starOfCells();
        auto SkelO = O.skeletonOfCells();
        auto StarSkelO = SkelO.starOfCells();
        auto debug = StarO.set_symmetric_difference( O );
        CAPTURE( O.axis() );
        CAPTURE( O.size() );
        CAPTURE( StarO.size() );
        CAPTURE( SkelO.size() );
        CAPTURE( StarSkelO.size() );
        CAPTURE( O.toPointRange() );
        CAPTURE( StarO.toPointRange() );
        CAPTURE( SkelO.toPointRange() );
        CAPTURE( StarSkelO.toPointRange() );
        CAPTURE( debug.toPointRange() );
        REQUIRE( O.includes( SkelO ) );
        REQUIRE( StarSkelO.equals( O ) );
        REQUIRE( StarO.equals( O ) );
      }
  }
  WHEN( "Computing the skeleton of a random set of cells C, C subset Star(C), Skel(C) subset C, C subset Star(Skel(C)), Star(C) = Star(Skel(Star(C)))" ) {
    std::vector< Point > X;
    for ( int i = 0; i < 10; i++ )
      X.push_back( Point( random() % 10, random() % 10 ) );
    for ( Dimension a = 0; a < 2; a++ )
      {
        LatticeSet C( X.cbegin(), X.cend(), a );
        auto StarC = C.starOfCells();
        auto SkelC = C.skeletonOfCells( false );
        auto StarSkelC = SkelC.starOfCells();
        auto StarSkelStarC = StarC.skeletonOfCells().starOfCells();
        CAPTURE( C.axis() );
        CAPTURE( C.size() );
        CAPTURE( SkelC.size() );
        CAPTURE( StarSkelC.size() );
        CAPTURE( StarC.size() );
        CAPTURE( StarSkelStarC.size() );
        REQUIRE( StarC.includes( C ) );
        REQUIRE( C.includes( SkelC) );
        REQUIRE( StarSkelC.equals( StarC ) );
        REQUIRE( StarSkelStarC.equals( StarC ) );
      }
  }
  WHEN( "Computing the extrema of a set of cells C, extremas are correct" ) {
    std::vector< Point > XX;
    XX.push_back( Point(10,-2) );
    XX.push_back( Point(5,5) );
    XX.push_back( Point(4,5) );
    XX.push_back( Point(3,5) );
    XX.push_back( Point(2,1) );
    XX.push_back( Point(2,3) );
    XX.push_back( Point(1,1) );
    XX.push_back( Point(-2,3) );
    XX.push_back( Point(-3,2) );
    LatticeSet C( XX.cbegin(), XX.cend(), 0 );
    auto ExtrC = C.extremaOfCells();
    CAPTURE( C.toPointRange() );
    CAPTURE( ExtrC );
    const std::vector<Point> expected{ {-2,1}, {-1,1}, {-1,2}, {0,0}, {0,1}, {1,0}, {1,1}, {1,2}, {1,3}, {2,2}, {2,3}, {3,2}, {3,3}, {5,-1} };
    REQUIRE( ExtrC == expected );
  }
}

SCENARIO( "Axial extrema keep only the endpoints of each row", "[lattice_set]" )
{
  using Space = Z2i::Space;
  using LatticeSet = LatticeSetByIntervals<Space>;
  using Point = Space::Point;
  using Integer = Space::Integer;
  using Points = LatticeSet::PointRange;

  const Points input{ {-5,0}, {-4,0}, {2,0}, {4,0}, {1,1}, {1,3}, {8,2} };
  const LatticeSet horizontal( input.begin(), input.end(), 0 );
  const LatticeSet vertical( input.begin(), input.end(), 1 );
  const Points expectedHorizontal{ {-5,0}, {4,0}, {1,1}, {8,2}, {1,3} };
  const Points expectedVertical{ {-5,0}, {-4,0}, {1,1}, {1,3},
                                 {2,0}, {4,0}, {8,2} };
  REQUIRE( horizontal.extremaAlongAxis() == expectedHorizontal );
  REQUIRE( vertical.extremaAlongAxis() == expectedVertical );
  REQUIRE( LatticeSet{}.extremaAlongAxis().empty() );

  // A full coordinate range is stored and reduced without enumerating it.
  const Integer lo = std::numeric_limits<Integer>::min();
  const Integer hi = std::numeric_limits<Integer>::max();
  LatticeSet::Intervals row;
  row.insert( lo, hi );
  LatticeSet wide( 1 );
  wide.setRow( Point( 7, 0 ), row );
  const Points expectedWide{ {7,lo}, {7,hi} };
  REQUIRE( wide.extremaAlongAxis() == expectedWide );
}

SCENARIO( "Lattice sets preserve row and axis invariants", "[lattice_set]" )
{
  using LatticeSet = LatticeSetByIntervals<Z2i::Space>;
  using Point = Z2i::Space::Point;
  LatticeSet set;
  const Point p( 2, -1 );
  set.insert( p );
  const auto difference = set.set_difference( set );
  REQUIRE( difference.empty() );
  REQUIRE( difference.data().empty() );
  REQUIRE( difference.equals( LatticeSet{} ) );
  REQUIRE_THROWS_AS( difference.at( p ), std::out_of_range );
  REQUIRE_THROWS_AS( set.set_intersection( LatticeSet( 1 ) ), std::invalid_argument );
  REQUIRE_THROWS_AS( set.setAxis( 2 ), std::invalid_argument );
  REQUIRE( set.size() == 1 );
  set.subtract( set );
  REQUIRE( set.empty() );
}

SCENARIO( "Lattice sets expose an ordered range of points", "[lattice_set]" )
{
  using LatticeSet = LatticeSetByIntervals<Z2i::Space>;
  using Point = LatticeSet::Point;
  static_assert( std::ranges::bidirectional_range<const LatticeSet> );
  static_assert( std::same_as<std::ranges::range_reference_t<const LatticeSet>, Point> );

  const std::vector<Point> points{ {-2,3}, {0,0}, {1,0}, {3,0}, {-1,2}, {1,3} };
  for ( Dimension axis = 0; axis < 2; ++axis )
    {
      CAPTURE( axis );
      LatticeSet packed( points.begin(), points.end(), axis );
      std::set<Point, LatticeSet::key_compare> reference( points.begin(), points.end(),
                                                        packed.key_comp() );
      REQUIRE( std::ranges::equal( packed, reference ) );
      REQUIRE( std::equal( packed.crbegin(), packed.crend(), reference.rbegin(), reference.rend() ) );
      REQUIRE( *--packed.end() == *reference.rbegin() );
      REQUIRE( packed.value_comp()( *packed.begin(), *packed.rbegin() ) );

      // Exercise holes within rows, points beyond a row, and absent rows.
      for ( int x = -4; x <= 5; ++x )
        for ( int y = -4; y <= 5; ++y )
          {
            const Point p( x, y );
            CAPTURE( p );
            REQUIRE( packed.contains( p ) == reference.contains( p ) );
            REQUIRE( packed.count( p ) == reference.count( p ) );
            const auto checkPosition = [&]( auto actual, auto expected ) {
              if ( expected == reference.end() ) REQUIRE( actual == packed.end() );
              else
                {
                  REQUIRE( actual != packed.end() );
                  REQUIRE( *actual == *expected );
                }
            };
            checkPosition( packed.find( p ), reference.find( p ) );
            checkPosition( packed.lower_bound( p ), reference.lower_bound( p ) );
            checkPosition( packed.upper_bound( p ), reference.upper_bound( p ) );
            const auto [lo, hi] = packed.equal_range( p );
            const auto [expectedLo, expectedHi] = reference.equal_range( p );
            checkPosition( lo, expectedLo );
            checkPosition( hi, expectedHi );
          }

      const auto [same, duplicate] = packed.insert( points.front() );
      REQUIRE( !duplicate );
      REQUIRE( *same == points.front() );
      const auto [added, inserted] = packed.emplace( 9, 9 );
      REQUIRE( inserted );
      REQUIRE( *added == Point( 9, 9 ) );
      REQUIRE( packed.erase( Point( 9, 9 ) ) == 1 );
      REQUIRE( packed.erase( Point( 9, 9 ) ) == 0 );

      const auto next = packed.erase( packed.begin() );
      reference.erase( reference.begin() );
      REQUIRE( *next == *reference.begin() );
      packed.insert( points.begin(), points.end() );
      packed.insert( { points.front() } );
      reference.insert( points.begin(), points.end() );
      const auto first = std::ranges::next( packed.begin() );
      const auto last = std::ranges::prev( packed.end() );
      const Point survivor = *last;
      const auto after = packed.erase( first, last );
      reference.erase( std::next( reference.begin() ), std::prev( reference.end() ) );
      REQUIRE( *after == survivor );
      REQUIRE( std::ranges::equal( packed, reference ) );
      const auto end = packed.erase( packed.begin(), packed.end() );
      REQUIRE( end == packed.end() );
      REQUIRE( packed.empty() );
      REQUIRE( packed.rbegin() == packed.rend() );
    }

  const LatticeSet horizontal( points.begin(), points.end(), 0 );
  LatticeSet vertical( points.begin(), points.end(), 1 );
  REQUIRE( horizontal == vertical );
  vertical.erase( points.front() );
  REQUIRE( horizontal != vertical );
}

SCENARIO( "Erasing an iterator range keeps long rows compressed", "[lattice_set]" )
{
  using LatticeSet = LatticeSetByIntervals<Z2i::Space>;
  using Point = LatticeSet::Point;
  using Integer = LatticeSet::Integer;
  LatticeSet set;
  const Integer min = std::numeric_limits<Integer>::min();
  const Integer max = std::numeric_limits<Integer>::max();
  LatticeSet::Intervals row;
  row.insert( min, max );
  set.setRow( Point( 0, 0 ), row );

  const auto next = set.erase( set.find( Point( min + 1, 0 ) ), set.find( Point( max, 0 ) ) );
  REQUIRE( *next == Point( max, 0 ) );
  const std::vector<Point> endpoints{ {min,0}, {max,0} };
  REQUIRE( std::ranges::equal( set, endpoints ) );
  const auto same = set.erase( set.begin(), set.begin() );
  REQUIRE( same == set.begin() );

  const LatticeSet singleton{ Point( 1, 2 ) };
  REQUIRE( *singleton.begin() == Point( 1, 2 ) );
}
