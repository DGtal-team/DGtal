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
 * @file testBoundedLatticePolytopeCounter.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2019/01/04
 *
 * Functions for testing class BoundedLatticePolytopeCounter.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>
#include <algorithm>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/geometry/volumes/BoundedLatticePolytope.h"
#include "DGtal/geometry/volumes/BoundedLatticePolytopeCounter.h"
#include "DGtalCatch.h"
///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;


///////////////////////////////////////////////////////////////////////////////
// Functions for testing class BoundedLatticePolytopeCounter.
///////////////////////////////////////////////////////////////////////////////

namespace
{
  template <typename Space>
  void checkEnumerations( const BoundedLatticePolytope<Space>& polytope )
  {
    using Counter = BoundedLatticePolytopeCounter<Space>;
    using Point = typename Space::Point;
    using Integer = typename Space::Integer;
    const Counter counter( polytope );
    using Count = std::size_t;
    static_assert( std::is_same_v<decltype(polytope.count()), Count> );
    static_assert( std::is_same_v<decltype(polytope.countInterior()), Count> );
    static_assert( std::is_same_v<decltype(polytope.countBoundary()), Count> );
    static_assert( std::is_same_v<decltype(polytope.countWithin(Point{}, Point{})), Count> );
    static_assert( std::is_same_v<decltype(polytope.countUpTo(0)), Count> );
    static_assert( std::is_same_v<decltype(counter.countAlongAxis(0)), Count> );
    static_assert( std::is_same_v<decltype(counter.countInteriorAlongAxis(0)), Count> );

    // Pointwise predicates are an oracle independent of the line intersections.
    std::vector<Point> inside, interior, boundary;
    for ( const auto& p : polytope.getDomain() )
      {
        if ( polytope.isInside( p ) ) inside.push_back( p );
        if ( polytope.isInterior( p ) ) interior.push_back( p );
        if ( polytope.isBoundary( p ) ) boundary.push_back( p );
      }
    std::sort( inside.begin(), inside.end() );
    std::sort( interior.begin(), interior.end() );
    std::sort( boundary.begin(), boundary.end() );
    const auto checkPoints = []( std::vector<Point>& points,
                                 const std::vector<Point>& expected ) {
      std::sort( points.begin(), points.end() );
      REQUIRE( points == expected );
      points.clear();
    };

    REQUIRE( polytope.count() == inside.size() );
    REQUIRE( polytope.countInterior() == interior.size() );
    REQUIRE( polytope.countBoundary() == boundary.size() );
    REQUIRE( polytope.countByScanning() == inside.size() );
    REQUIRE( polytope.countInteriorByScanning() == interior.size() );
    REQUIRE( polytope.countBoundaryByScanning() == boundary.size() );
    std::vector<Point> points;
    polytope.getPoints( points );
    checkPoints( points, inside );
    polytope.getInteriorPoints( points );
    checkPoints( points, interior );
    polytope.getBoundaryPoints( points );
    checkPoints( points, boundary );
    polytope.getPointsByScanning( points );
    checkPoints( points, inside );
    polytope.getInteriorPointsByScanning( points );
    checkPoints( points, interior );
    polytope.getBoundaryPointsByScanning( points );
    checkPoints( points, boundary );

    for ( Dimension axis = 0; axis < Space::dimension; ++axis )
      {
        CAPTURE( axis );
        REQUIRE( counter.countAlongAxis( axis ) == inside.size() );
        REQUIRE( counter.countInteriorAlongAxis( axis ) == interior.size() );
        counter.getPointsAlongAxis( points, axis );
        checkPoints( points, inside );
        counter.getInteriorPointsAlongAxis( points, axis );
        checkPoints( points, interior );

        // Packed sections have a zero axial key and inclusive endpoints.
        for ( const auto& [key, interval] : counter.getLatticeSet( axis ) )
          {
            REQUIRE( key[axis] == 0 );
            REQUIRE( interval.first <= interval.second );
            Point p = key;
            for ( Integer x = interval.first; ; ++x )
              {
                p[axis] = x;
                points.push_back( p );
                if ( x == interval.second ) break;
              }
          }
        checkPoints( points, inside );
      }
  }
}

SCENARIO( "BoundedLatticePolytopeCounter< Z2 > unit tests", "[lattice_polytope][2d]" )
{
  typedef SpaceND<2,int>                   Space;
  typedef Space::Point                     Point;
  typedef BoundedLatticePolytope< Space >  Polytope;
  typedef BoundedLatticePolytopeCounter< Space > Counter;

  GIVEN( "A triangle P at (0,3), (8,0), (15,7)" ) {
    Point a( 0, 3 );
    Point b( 8, 0 );
    Point c( 15, 7 );
    Polytope P { a, b, c };
    const auto nbInside = P.count();
    const auto nbInterior = P.countInterior();
    Counter C( P );
    const auto nb0 = C.countAlongAxis( 0 );
    const auto nb1 = C.countAlongAxis( 1 );
    const auto nb0_int = C.countInteriorAlongAxis( 0 );
    const auto nb1_int = C.countInteriorAlongAxis( 1 );
    THEN( "Enumerated points agree with the pointwise predicates" )
      {
        checkEnumerations( P );
      }
    THEN( "Its longest axis is 0" )
      {
        REQUIRE( C.longestAxis() == 0 );
      }
    THEN( "We can count its points per point or per axis" )
      {
        REQUIRE( nbInside == nb0 );
        REQUIRE( nbInside == nb1 );
      }
    THEN( "We can count its interior points per point or per axis" )
      {
        REQUIRE( nbInterior == nb0_int );
        REQUIRE( nbInterior == nb1_int );
      }
  }
}

SCENARIO( "BoundedLatticePolytope< Z3 > unit tests", "[lattice_polytope][3d]" )
{
  typedef SpaceND<3,int>                   Space;
  typedef Space::Point                     Point;
  typedef BoundedLatticePolytope< Space >  Polytope;
  typedef BoundedLatticePolytopeCounter< Space > Counter;

  GIVEN( "A closed arbitrary simplex P at (0,0,0), (6,3,0), (0,5,-10), (-6,4,8)" ) {
    Point a( 0, 0, 0 );
    Point b( 6, 3, 0 );
    Point c( 0, 5, -10 );
    Point d( -6, 4, 8 );
    Polytope P { a, b, c, d };
    const auto nbInside   = P.count();
    const auto nbInterior = P.countInterior();
    Counter C( P );
    const auto nb0 = C.countAlongAxis( 0 );
    const auto nb1 = C.countAlongAxis( 1 );
    const auto nb2 = C.countAlongAxis( 2 );
    const auto nb0_int = C.countInteriorAlongAxis( 0 );
    const auto nb1_int = C.countInteriorAlongAxis( 1 );
    const auto nb2_int = C.countInteriorAlongAxis( 2 );
    // std::cout << P << std::endl;
    THEN( "Enumerated points agree with the pointwise predicates" )
      {
        checkEnumerations( P );
      }
    THEN( "Its longest axis is 2" )
      {
        REQUIRE( C.longestAxis() == 2 );
      }
    THEN( "We can count its points per point or per axis" )
      {
        REQUIRE( nbInside == nb0 );
        REQUIRE( nbInside == nb1 );
        REQUIRE( nbInside == nb2 );
      }
    THEN( "We can count its interior points per point or per axis" )
      {
        REQUIRE( nbInterior == nb0_int );
        REQUIRE( nbInterior == nb1_int );
        REQUIRE( nbInterior == nb2_int );
      }
  }
}

SCENARIO( "Section counts respect strict faces and the query box", "[lattice_polytope][2d]" )
{
  using Space = SpaceND<2, int>;
  using Point = Space::Point;
  using Polytope = BoundedLatticePolytope<Space>;
  using Counter = BoundedLatticePolytopeCounter<Space>;
  const std::vector<Polytope::HalfSpace> noExtraHalfSpaces;
  const Polytope::Domain domain( Point( 0, 0 ), Point( 10, 2 ) );
  const Polytope rectangle( domain, noExtraHalfSpaces.begin(), noExtraHalfSpaces.end() );

  CHECK( rectangle.count() == 33 );
  CHECK( rectangle.countInterior() == 9 );
  CHECK( rectangle.countBoundary() == 24 );
  CHECK( rectangle.countWithin( Point( 4, 1 ), Point( 6, 1 ) ) == 3 );
  CHECK( rectangle.countWithin( Point( 5, 0 ), Point( 5, 2 ) ) == 3 );
  CHECK( rectangle.countWithin( Point( -4, 0 ), Point( 2, 1 ) ) == 6 );
  CHECK( rectangle.countWithin( Point( 4, 1 ), Point( 4, 1 ) ) == 1 );
  CHECK( rectangle.countWithin( Point( 11, 1 ), Point( 13, 1 ) ) == 0 );
  CHECK( rectangle.countWithin( Point( 6, 1 ), Point( 4, 1 ) ) == 0 );

  auto cut = rectangle;
  cut.cut( Point( -2, 1 ), -1, false ); // 2*x > y + 1.
  checkEnumerations( cut );
  auto upperCut = cut;
  upperCut.cut( Point( 2, 1 ), 17, false ); // 2*x + y < 17.
  checkEnumerations( upperCut );
  const Counter counter( cut );
  const auto section = counter.intersectionIntervalAlongAxis( Point( 0, 1 ), 0 );
  CHECK( section.first == 2 );
  CHECK( section.second == 11 );
  const auto interior = counter.interiorIntersectionIntervalAlongAxis( Point( 0, 1 ), 0 );
  CHECK( interior.first == 2 );
  CHECK( interior.second == 10 );
  CHECK( cut.countWithin( Point( 0, 1 ), Point( 3, 1 ) ) == 2 );
  CHECK( cut.countWithinByScanning( Point( 0, 1 ), Point( 3, 1 ) ) == 2 );

  for ( std::size_t limit : { 0u, 1u, 7u, 33u, 40u } )
    {
      CHECK( cut.countUpTo( limit ) == std::min( limit, cut.count() ) );
      CHECK( cut.countUpToByScanning( limit ) == cut.countUpTo( limit ) );
    }
}

SCENARIO( "Packed cell rows enumerate the Khalimsky rectangle on either axis", "[lattice_polytope][2d]" )
{
  using Space = SpaceND<2, int>;
  using Point = Space::Point;
  using Polytope = BoundedLatticePolytope<Space>;
  using Counter = BoundedLatticePolytopeCounter<Space>;
  const std::vector<Polytope::HalfSpace> noExtraHalfSpaces;
  // [0,4] x [0,3] is the dilation of [0,3] x [0,2] by the unit cube.
  const Polytope::Domain domain( Point( 0, 0 ), Point( 4, 3 ) );
  const Polytope dilated( domain, noExtraHalfSpaces.begin(), noExtraHalfSpaces.end() );
  const Counter counter( dilated );
  std::vector<Point> expected;
  for ( int x = -1; x <= 7; ++x )
    for ( int y = -1; y <= 5; ++y )
      expected.emplace_back( x, y );

  for ( Dimension axis = 0; axis < 2; ++axis )
    {
      CAPTURE( axis );
      std::vector<Point> cells;
      for ( const auto& [key, interval] : counter.getLatticeCells( axis ) )
        {
          REQUIRE( key[axis] == 0 );
          REQUIRE( interval.first <= interval.second );
          Point p = key;
          for ( int x = interval.first; x <= interval.second; ++x )
            {
              p[axis] = x;
              cells.push_back( p );
            }
        }
      std::sort( cells.begin(), cells.end() );
      CHECK( cells == expected );
    }
}

SCENARIO( "The boundary count can fit when the bulk counts overflow", "[lattice_polytope][2d]" )
{
  if constexpr ( std::numeric_limits<std::size_t>::digits == 64 )
    {
      using Space = SpaceND<2, std::int64_t>;
      using Point = Space::Point;
      using Polytope = BoundedLatticePolytope<Space>;
      constexpr std::int64_t width = std::int64_t{1} << 62;
      const std::vector<Polytope::HalfSpace> noExtraHalfSpaces;
      const Polytope::Domain domain( Point( 0, 0 ), Point( width - 1, 6 ) );
      const Polytope rectangle( domain, noExtraHalfSpaces.begin(), noExtraHalfSpaces.end() );

      // Along x, only seven sections are needed. Both bulk counts exceed SIZE_MAX.
      CHECK_THROWS_AS( rectangle.count(), std::overflow_error );
      CHECK_THROWS_AS( rectangle.countInterior(), std::overflow_error );
      CHECK( rectangle.countBoundary() == (std::uint64_t{1} << 63) + 10 );
      CHECK( rectangle.countUpTo( 17 ) == 17 );
      CHECK( rectangle.countUpTo( std::numeric_limits<std::size_t>::max() )
             == std::numeric_limits<std::size_t>::max() );
    }
}
