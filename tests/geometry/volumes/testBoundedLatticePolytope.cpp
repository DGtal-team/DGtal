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
 * @file testBoundedLatticePolytope.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2019/01/04
 *
 * Functions for testing class BoundedLatticePolytope.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <cstddef>
#include <iterator>
#include <set>
#include <vector>
#include <algorithm>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/geometry/volumes/BoundedLatticePolytope.h"
#include "DGtalCatch.h"
///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;


///////////////////////////////////////////////////////////////////////////////
// Functions for testing class BoundedLatticePolytope.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "BoundedLatticePolytope< Z2 > unit tests", "[lattice_polytope][2d]" )
{
  typedef SpaceND<2,int>                   Space;
  typedef Space::Point                     Point;
  typedef Space::Vector                    Vector;
  typedef BoundedLatticePolytope< Space >  Polytope;

  GIVEN( "A triangle P at (0,0), (5,0), (0,7)" ) {
    Point a( 0, 0 );
    Point b( 5, 0 );
    Point c( 0, 7 );
    Polytope P { a, b, c };
    THEN( "Its domain contains its vertices" ) {
      REQUIRE( P.isDomainPointInside( a ) );
      REQUIRE( P.isDomainPointInside( b ) );
      REQUIRE( P.isDomainPointInside( c ) );
    }
    THEN( "Its vertices lie on its boundary" ) {
      REQUIRE( P.isBoundary( a ) );
      REQUIRE( P.isBoundary( b ) );
      REQUIRE( P.isBoundary( c ) );
      REQUIRE( ! P.isInterior( a ) );
      REQUIRE( ! P.isInterior( b ) );
      REQUIRE( ! P.isInterior( c ) );
    }
    THEN( "It contains more than 3 integer points" ) {
      REQUIRE( P.count() > 3 );
    }
    THEN( "It contains more points than its area" ) {
      REQUIRE( P.count() > (5*7/2) );
    }
    THEN( "It satisfies Pick's formula, ie 2*Area(P) = 2*#Int(P) + #Bd(P) - 2" ) {
      Polytope IntP = P.interiorPolytope();
      const auto nb_int = P.countInterior();
      const auto nb_bd = P.countBoundary();
      constexpr std::size_t area2 = 5 * 7;
      REQUIRE( IntP.count() == nb_int );
      CAPTURE( nb_int );
      CAPTURE( nb_bd );
      CAPTURE( area2 );
      REQUIRE( area2 == 2*nb_int + nb_bd - 2 );
    }
    THEN( "It satisfies #In(P) <= #Int(P) + #Bd(P)" ) {
      auto     nb = P.count();
      auto nb_int = P.countInterior();
      auto  nb_bd = P.countBoundary();
      CAPTURE( nb );
      CAPTURE( nb_int );
      CAPTURE( nb_bd );
      REQUIRE( nb <= nb_int + nb_bd );
    }
    WHEN( "Cut by some half-space" ) {
      Polytope Q = P;
      Q.cut( Vector( -1, 1 ), 3 );
      THEN( "It contains less points" ) {
	REQUIRE( Q.count() < P.count() );
      }
    }
    THEN( "Its boundary points and interior points are its inside points (closed polytope)" ) {
      std::vector<Point> inside;
      std::vector<Point> interior;
      std::vector<Point> boundary;
      std::vector<Point> all;
      P.getPoints( inside );
      P.getInteriorPoints( interior );
      P.getBoundaryPoints( boundary );
      std::sort( inside.begin(), inside.end() );
      std::sort( interior.begin(), interior.end() );
      std::sort( boundary.begin(), boundary.end() );
      CAPTURE( inside );
      CAPTURE( interior );
      CAPTURE( boundary );
      std::set_union( interior.cbegin(), interior.cend(), boundary.cbegin(), boundary.cend(),
                      std::back_inserter( all ) );
      REQUIRE( inside == all );
    }
  }
  GIVEN( "A closed segment S at (4,0), (-8,-4)" ) {
    Point a( 4, 0 );
    Point b( -8, -4 );
    Polytope P { a, b };
    THEN( "Its interior is empty #Int(P) == 0" ) {
      auto nb_int = P.countInterior();
      REQUIRE( nb_int == 0 );
    }
    THEN( "It satisfies #In(P) == #Int(P) + #Bd(P) == #Bd(P) == 5" ) {
      auto     nb = P.count();
      auto nb_int = P.countInterior();
      auto  nb_bd = P.countBoundary();
      CAPTURE( nb );
      CAPTURE( nb_int );
      CAPTURE( nb_bd );
      std::vector<Point> Ppts;
      P.getPoints( Ppts );
      CAPTURE( Ppts );
      REQUIRE( nb_bd == 5 );
      REQUIRE( nb == nb_int + nb_bd );
    }
  }
}

SCENARIO( "BoundedLatticePolytope< Z3 > unit tests", "[lattice_polytope][3d]" )
{
  typedef SpaceND<3,int>                   Space;
  typedef Space::Point                     Point;
  typedef BoundedLatticePolytope< Space >  Polytope;

  GIVEN( "A twisted simplex P at (0,0,0), (1,0,0), (0,1,0), (1,1,z)" ) {
    Point a( 0, 0, 0 );
    Point b( 1, 0, 0 );
    Point c( 0, 1, 0 );
    Point d( 1, 1, 8 );
    Polytope P { a, b, c, d };
    THEN( "Its domain contains its vertices" ) {
      REQUIRE( P.isDomainPointInside( a ) );
      REQUIRE( P.isDomainPointInside( b ) );
      REQUIRE( P.isDomainPointInside( c ) );
      REQUIRE( P.isDomainPointInside( d ) );
    }
    THEN( "Its vertices lie on its boundary" ) {
      REQUIRE( P.isBoundary( a ) );
      REQUIRE( P.isBoundary( b ) );
      REQUIRE( P.isBoundary( c ) );
      REQUIRE( P.isBoundary( d ) );
      REQUIRE( ! P.isInterior( a ) );
      REQUIRE( ! P.isInterior( b ) );
      REQUIRE( ! P.isInterior( c ) );
      REQUIRE( ! P.isInterior( d ) );
    }
    THEN( "It satisfies #In(P) <= #Int(P) + #Bd(P)" ) {
      auto     nb = P.count();
      auto nb_int = P.countInterior();
      auto  nb_bd = P.countBoundary();
      CAPTURE( nb );
      CAPTURE( nb_int );
      CAPTURE( nb_bd );
      REQUIRE( nb <= nb_int + nb_bd );
    }
    THEN( "It contains only 4 integer points" ) {
      REQUIRE( P.count() == 4 );
    }

  }

  GIVEN( "A closed arbitrary simplex P at (0,0,0), (6,3,0), (0,5,10), (6,4,8)" ) {
    Point a( 0, 0, 0 );
    Point b( 6, 3, 0 );
    Point c( 0, 5, 10 );
    Point d( 6, 4, 8 );
    Polytope P { a, b, c, d };

    THEN( "It satisfies #In(P) == #Int(P) + #Bd(P)" ) {
      auto     nb = P.count();
      auto nb_int = P.countInterior();
      auto  nb_bd = P.countBoundary();
      CAPTURE( nb );
      CAPTURE( nb_int );
      CAPTURE( nb_bd );
      REQUIRE( nb == nb_int + nb_bd );
    }
    THEN( "Its boundary points and interior points are its inside points (closed polytope)" ) {
      std::vector<Point> inside;
      std::vector<Point> interior;
      std::vector<Point> boundary;
      std::vector<Point> all;
      P.getPoints( inside );
      P.getInteriorPoints( interior );
      P.getBoundaryPoints( boundary );
      std::sort( inside.begin(), inside.end() );
      std::sort( interior.begin(), interior.end() );
      std::sort( boundary.begin(), boundary.end() );
      CAPTURE( inside );
      CAPTURE( interior );
      CAPTURE( boundary );
      std::set_union( interior.cbegin(), interior.cend(), boundary.cbegin(), boundary.cend(),
                      std::back_inserter( all ) );
      REQUIRE( inside == all );
    }
    WHEN( "Cut by some axis aligned half-space (1,0,0).x <= 3" ) {
      Polytope Q = P;
      Q.cut( 0, true, 3 );
      THEN( "It contains less points" ) {
        CAPTURE( P );
        CAPTURE( P.getDomain() );
        CAPTURE( Q );
        CAPTURE( Q.getDomain() );
	auto     Pnb = P.count();
	auto Pnb_int = P.countInterior();
	auto  Pnb_bd = P.countBoundary();
	CAPTURE( Pnb );
	CAPTURE( Pnb_int );
	CAPTURE( Pnb_bd );
	auto     Qnb = Q.count();
	auto Qnb_int = Q.countInterior();
	auto  Qnb_bd = Q.countBoundary();
	CAPTURE( Qnb );
	CAPTURE( Qnb_int );
	CAPTURE( Qnb_bd );
	std::vector<Point> Qpts;
	Q.getPoints( Qpts );
	CAPTURE( Qpts );
	REQUIRE( Q.count() < P.count() );
      }
    }
  }
  GIVEN( "A closed triangle P at (0,0,0), (6,3,0), (2,5,10)" ) {
    Point a( 0, 0, 0 );
    Point b( 6, 3, 0 );
    Point c( 2, 5, 10 );
    Polytope P { a, b, c };
    THEN( "Its interior is empty #Int(P) == 0" ) {
      auto nb_int = P.countInterior();
      REQUIRE( nb_int == 0 );
    }
    THEN( "It satisfies #In(P) == #Int(P) + #Bd(P)" ) {
      auto     nb = P.count();
      auto nb_int = P.countInterior();
      auto  nb_bd = P.countBoundary();
      CAPTURE( nb );
      CAPTURE( nb_int );
      CAPTURE( nb_bd );
      std::vector<Point> Ppts;
      P.getPoints( Ppts );
      CAPTURE( Ppts );
      REQUIRE( nb == nb_int + nb_bd );
    }
  }
  GIVEN( "A closed triangle P with relatively prime coordinates (3,0,0), (0,4,0), (0,0,5)" ) {
    Point a( 3, 0, 0 );
    Point b( 0, 4, 0 );
    Point c( 0, 0, 5 );
    Polytope P { a, b, c };
    THEN( "Its interior is empty #Int(P) == 0" ) {
      auto nb_int = P.countInterior();
      REQUIRE( nb_int == 0 );
    }
    THEN( "It satisfies #In(P) == #Int(P) + #Bd(P) == #Bd(P) == 3" ) {
      auto     nb = P.count();
      auto nb_int = P.countInterior();
      auto  nb_bd = P.countBoundary();
      CAPTURE( nb );
      CAPTURE( nb_int );
      CAPTURE( nb_bd );
      std::vector<Point> Ppts;
      P.getPoints( Ppts );
      CAPTURE( Ppts );
      REQUIRE( nb_bd == 3 );
      REQUIRE( nb == nb_int + nb_bd );
    }
  }
  GIVEN( "A closed segment S at (0,0,0), (8,-4,2)" ) {
    Point a( 0, 0, 0 );
    Point b( 8, -4, 2 );
    Polytope P { a, b };
    THEN( "Its interior is empty #Int(P) == 0" ) {
      auto nb_int = P.countInterior();
      REQUIRE( nb_int == 0 );
    }
    THEN( "It satisfies #In(P) == #Int(P) + #Bd(P) == #Bd(P) == 3" ) {
      auto     nb = P.count();
      auto nb_int = P.countInterior();
      auto  nb_bd = P.countBoundary();
      CAPTURE( nb );
      CAPTURE( nb_int );
      CAPTURE( nb_bd );
      std::vector<Point> Ppts;
      P.getPoints( Ppts );
      CAPTURE( Ppts );
      REQUIRE( nb_bd == 3 );
      REQUIRE( nb == nb_int + nb_bd );
    }
  }
}

SCENARIO( "Strict cuts change membership while the boundary uses the closure",
          "[lattice_polytope][2d]" )
{
  using Space = SpaceND<2,int>;
  using Point = Space::Point;
  using Polytope = BoundedLatticePolytope<Space>;
  const std::vector<Polytope::HalfSpace> noExtraHalfSpaces;
  const Polytope::Domain domain( Point( -4, -2 ), Point( 4, 2 ) );
  const Polytope box( domain, noExtraHalfSpaces.begin(), noExtraHalfSpaces.end() );

  auto cut = box;
  cut.cut( 0, true, 2, false );  // x < 2
  cut.cut( 1, false, 1, false ); // y > -1

  std::vector<Point> expected, expectedInterior, expectedBoundary;
  for ( int x = -4; x <= 2; ++x )
    for ( int y = -1; y <= 2; ++y )
      {
        if ( x < 2 && y > -1 ) expected.emplace_back( x, y );
        if ( -4 < x && x < 2 && -1 < y && y < 2 )
          expectedInterior.emplace_back( x, y );
        else
          expectedBoundary.emplace_back( x, y );
      }

  const auto checkPoints = []( std::vector<Point>& points,
                               const std::vector<Point>& expectedPoints ) {
    std::sort( points.begin(), points.end() );
    CHECK( points == expectedPoints );
  };
  CHECK( cut.count() == expected.size() );
  CHECK( cut.countInterior() == expectedInterior.size() );
  CHECK( cut.countBoundary() == expectedBoundary.size() );
  CHECK( cut.interiorPolytope().count() == expectedInterior.size() );
  CHECK( cut.closurePolytope().count() == expectedInterior.size() + expectedBoundary.size() );
  CHECK_FALSE( cut.isInside( Point( 2, 0 ) ) );
  CHECK( cut.isBoundary( Point( 2, 0 ) ) );
  CHECK( cut.countWithin( Point( -2, -1 ), Point( 2, 1 ) ) == 8 );
  CHECK( cut.countWithinByScanning( Point( -2, -1 ), Point( 2, 1 ) ) == 8 );
  CHECK_FALSE( cut.isDomainPointInside( Point( 2, 0 ) ) );
  CHECK_FALSE( cut.isDomainPointInside( Point( 0, -1 ) ) );
  CHECK( cut.countByScanning() == expected.size() );
  CHECK( cut.countUpToByScanning( expected.size() + 1 ) == expected.size() );

  // The vector overload can tighten an existing axial constraint
  // while leaving the stored bounding domain unchanged.
  auto tightened = box;
  tightened.cut( Point( 1, 0 ), 1 );
  CHECK_FALSE( tightened.isDomainPointInside( Point( 2, 0 ) ) );
  CHECK( tightened.countByScanning() == 30 );
  CHECK( tightened.countByScanning() == tightened.count() );

  std::vector<Point> points{ Point( 10, 10 ) };
  cut.getPoints( points );
  checkPoints( points, expected );
  cut.getPointsByScanning( points );
  checkPoints( points, expected );
  cut.getInteriorPoints( points );
  checkPoints( points, expectedInterior );
  cut.getBoundaryPoints( points );
  checkPoints( points, expectedBoundary );

  const Point shift( 1, -3 );
  std::vector<Point> expectedKhalimsky;
  for ( const auto& p : expected ) expectedKhalimsky.push_back( 2*p - shift );
  for ( Dimension axis = 0; axis < 2; ++axis )
    {
      const auto packed = cut.getLatticeSet( axis );
      CHECK( packed.axis() == axis );
      CHECK( packed.size() == expected.size() );
      auto unpacked = packed.toPointRange();
      checkPoints( unpacked, expected );
      for ( const auto& [key, row] : packed.data() )
        {
          CHECK( key[axis] == 0 );
          CHECK( row.data().size() == 1 );
        }
    }
  const auto packed = cut.getLatticeSet();
  CHECK( packed.axis() == 0 );
  auto unpacked = packed.toPointRange();
  checkPoints( unpacked, expected );
  CHECK_THROWS_AS( cut.getLatticeSet( 2 ), std::invalid_argument );

  cut.getKPoints( points, shift );
  checkPoints( points, expectedKhalimsky );

  const Point sentinel( 100, 100 );
  std::set<Point> inserted{ sentinel };
  std::set<Point> expectedInserted( expected.begin(), expected.end() );
  expectedInserted.insert( sentinel );
  cut.insertPoints( inserted );
  cut.insertPoints( inserted );
  CHECK( inserted == expectedInserted );

  std::set<Point> insertedKhalimsky{ sentinel };
  std::set<Point> expectedInsertedKhalimsky( expectedKhalimsky.begin(),
                                             expectedKhalimsky.end() );
  expectedInsertedKhalimsky.insert( sentinel );
  cut.insertKPoints( insertedKhalimsky, shift );
  cut.insertKPoints( insertedKhalimsky, shift );
  CHECK( insertedKhalimsky == expectedInsertedKhalimsky );
}

//                                                                           //
///////////////////////////////////////////////////////////////////////////////
