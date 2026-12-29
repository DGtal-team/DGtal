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
 * @file testGenericLatticeConvexHull.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2025/09/04
 *
 * Functions for testing class GenericLatticeConvexHull.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <iostream>
#include <vector>
#include <algorithm>
#include <random>
#include <set>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/geometry/tools/GenericLatticeConvexHull.h"
#include "DGtal/geometry/volumes/ConvexityHelper.h"
#include "DGtal/geometry/tools/AffineGeometry.h"
#include "DGtalCatch.h"
///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;

template < typename Point >
std::vector< Point >
makeRandomLatticePointsFromDirVectors( int nb, const vector< Point>& V )
{
  std::mt19937 g( 42 );
  std::uniform_int_distribution<int> U(-10, 10);
  vector< Point > P;
  int n = V[0].size();
  int m = V.size();
  Point A;
  for ( auto i = 0; i < n; i++ )
    A[ i ] = U( g );
  P.push_back( A );
  // Include a translated affine simplex so the test rank is deterministic.
  for ( const auto& direction : V ) P.push_back( A + direction );
  for ( auto k = 0; k < nb; k++ )
    {
      Point B = A;
      for ( auto i = 0; i < m; i++ )
        {
          int l = U( g );
          B += l * V[ i ];
        }
      P.push_back( B );
    }
  std::shuffle( P.begin(), P.end(), g );
  return P;
}

// ///////////////////////////////////////////////////////////////////////////////
// // Functions for testing class GenericLatticeConvexHull in 2D.
// ///////////////////////////////////////////////////////////////////////////////

SCENARIO( "GenericLatticeConvexHull<2> unit tests", "[genquickhull][integral_kernel][2d]" )
{
  typedef GenericLatticeConvexHull< 2, int > CvxHull;
  typedef SpaceND< 2, int >                Space;
  typedef Space::Point                     Point;


  GIVEN( "Given a set { } " ) {
    std::vector<Point> V = { };
    CvxHull hull;
    bool ok = hull.compute( V );
    std::cout << hull << std::endl;
    THEN( "Everything went fine and dim=-1." ) {
      REQUIRE( ok );
      REQUIRE( hull.affine_dimension == -1 );
      REQUIRE( hull.count() == 0 );
    }
  }
  GIVEN( "Given a set { (2,1), (2,1) } " ) {
    std::vector<Point> V
      = { Point(2,1), Point(2,1) };
    CvxHull hull;
    bool ok = hull.compute( V );
    std::cout << hull << std::endl;
    THEN( "Everything went fine and dim=0." ) {
      REQUIRE( ok );
      REQUIRE( hull.affine_dimension == 0 );
      REQUIRE( hull.count() == 1 );
    }
  }
  GIVEN( "Given a set { (0,0), (-4,-1), (8, 2), (16,4) } " ) {
    std::vector<Point> V
      = { Point(0,0), Point(-4,-1), Point(8,2), Point(16,4) };
    CvxHull hull;
    bool ok = hull.compute( V );
    std::cout << hull << std::endl;
    THEN( "Everything went fine and dim=1." ) {
      REQUIRE( ok );
      REQUIRE( hull.affine_dimension == 1 );
      REQUIRE( hull.count() == 6 );
    }
  }
  GIVEN( "Given a set { (0,0), (-4,-1), (-3,5), (7,3), (5, -2), (2, 2) } " ) {
    std::vector<Point> V
      = { Point(0,0), Point(-4,-1), Point(-3,5), Point(7,3), Point(5, -2), Point(2,2) };
    CvxHull hull;
    bool ok = hull.compute( V );
    std::cout << hull << std::endl;
    THEN( "Everything went fine and dim=2." ) {
      REQUIRE( ok );
      REQUIRE( hull.affine_dimension == 2 );
      REQUIRE( hull.count() == 58 );
    }
  }

}

SCENARIO( "GenericLatticeConvexHull<3> unit tests", "[genquickhull][integral_kernel][3d]" )
{
  typedef GenericLatticeConvexHull< 3, int > CvxHull;
  typedef SpaceND< 3, int >                Space;
  typedef Space::Point                     Point;

  std::vector< Point > V1 = { Point{ 5,-2, 1 } };
  std::vector< Point > X1 = makeRandomLatticePointsFromDirVectors( 20, V1 );
  std::vector< Point > V2 = { Point{ 5,-2, 1 }, Point{ -3, 4, 2 } };
  std::vector< Point > X2 = makeRandomLatticePointsFromDirVectors( 20, V2 );
  std::vector< Point > V3 = { Point{ 5,-2, 1 }, Point{ -3, 4, 2 }, Point{ 1, -7, 11 } };
  std::vector< Point > X3 = makeRandomLatticePointsFromDirVectors( 20, V3 );

  GIVEN( "Given a 1-d lattice set in Z3 " ) {
    CvxHull hull;
    bool ok = hull.compute( X1 );
    std::cout << hull << std::endl;
    THEN( "Everything went fine and dim=1." ) {
      CAPTURE( hull.positions );
      REQUIRE( ok );
      REQUIRE( hull.affine_dimension == 1 );
      REQUIRE( hull.count() >= 2 );
    }
  }
  GIVEN( "Given a 2-d lattice set in Z3 " ) {
    CvxHull hull;
    bool ok = hull.compute( X2 );
    std::cout << hull << std::endl;
    THEN( "Everything went fine and dim=2." ) {
      REQUIRE( ok );
      REQUIRE( hull.affine_dimension == 2 );
      REQUIRE( hull.count() >= 3 );
    }
  }
  GIVEN( "Given a 3-d lattice set in Z3 " ) {
    CvxHull hull;
    bool ok = hull.compute( X3 );
    std::cout << hull << std::endl;
    THEN( "Everything went fine and dim=3." ) {
      REQUIRE( ok );
      REQUIRE( hull.affine_dimension == 3 );
      REQUIRE( hull.count() >= 4 );
    }
  }
}

TEST_CASE( "A reduced hull counts its entire affine lattice", "[generic_lattice_convex_hull]" )
{
  // Codimension two exercises the case where a geometric basis could
  // miss the lattice point at the midpoint of the opposite edge.
  using Hull = DGtal::GenericLatticeConvexHull<4>;
  using Point = Hull::Point;
  const Point o{ 4, -3, 5, 7 };
  const Point u{ 2, 1, 0, 0 };
  const Point v{ 0, 1, 2, 0 };
  const std::vector<Point> triangle{ o + u, o + v, o, o + u };
  Hull hull;
  REQUIRE( hull.compute( triangle ) );
  REQUIRE( hull.affine_dimension == 2 );
  REQUIRE( hull.affine_lattice_basis.has_value() );
  const std::set<Point> vertices( hull.positions.begin(), hull.positions.end() );
  const std::set<Point> expected{ o, o + u, o + v };
  CHECK( vertices == expected );
  REQUIRE( hull.vertex2point.size() == hull.positions.size() );
  for ( std::size_t i = 0; i < hull.positions.size(); ++i )
    {
      REQUIRE( hull.vertex2point[i] < triangle.size() );
      CHECK( hull.positions[i] == triangle[hull.vertex2point[i]] );
    }
  REQUIRE( hull.projected_points.size() == triangle.size() );
  for ( std::size_t i = 0; i < triangle.size(); ++i )
    {
      const auto y = hull.affine_lattice_basis->coordinates( triangle[i] );
      CHECK( hull.projected_points[i][0] == y[0] );
      CHECK( hull.projected_points[i][1] == y[1] );
    }
  CHECK( hull.count() == 4 );
  CHECK( hull.countBoundary() == 4 );
  CHECK( hull.countInterior() == 0 );
  CHECK( hull.countUpTo( 0 ) == 0 );
  CHECK( hull.countUpTo( 3 ) == 3 );
  CHECK( hull.countUpTo( 20 ) == 4 );

  // Doubling the triangle yields one relative interior lattice point.
  const std::vector<Point> doubled{ o, o + 2 * u, o + 2 * v };
  REQUIRE( hull.compute( doubled ) );
  CHECK( hull.count() == 9 );
  CHECK( hull.countInterior() == 1 );
  CHECK( hull.countBoundary() == 8 );
}

TEST_CASE( "A reused hull handles full dimension and ranks one and zero",
           "[generic_lattice_convex_hull]" )
{
  using Hull = DGtal::GenericLatticeConvexHull<2>;
  using Point = Hull::Point;
  Hull hull;
  const std::vector<Point> square{ Point( 2, 2 ), Point( 0, 0 ),
                                   Point( 2, 0 ), Point( 0, 2 ) };
  REQUIRE( hull.compute( square ) );
  REQUIRE( hull.affine_dimension == 2 );
  CHECK_FALSE( hull.affine_lattice_basis.has_value() );
  CHECK( hull.projected_points == square );
  CHECK( hull.count() == 9 );

  const std::vector<Point> segment{ Point( 3, 4 ), Point( -3, -5 ), Point( 7, 10 ) };
  REQUIRE( hull.compute( segment ) );
  REQUIRE( hull.affine_dimension == 1 );
  REQUIRE( hull.affine_lattice_basis.has_value() );
  CHECK( hull.count() == 6 );
  CHECK( hull.countInterior() == 4 );
  CHECK( hull.countBoundary() == 2 );

  REQUIRE( hull.compute( std::vector<Point>{ Point( 8, 3 ), Point( 8, 3 ) } ) );
  REQUIRE( hull.affine_dimension == 0 );
  CHECK( hull.count() == 1 );
  REQUIRE( hull.compute( std::vector<Point>{} ) );
  CHECK_FALSE( hull.affine_lattice_basis.has_value() );
  CHECK( hull.count() == 0 );
}

TEST_CASE( "Ambient constraints describe a hull of codimension two",
           "[generic_lattice_convex_hull][convexity_helper]" )
{
  using Helper = DGtal::ConvexityHelper<4, DGtal::int64_t, DGtal::int64_t>;
  using Hull = DGtal::GenericLatticeConvexHull<4>;
  using Point = Hull::Point;
  const Point o{ 4, -3, 5, 7 };
  const Point u{ 2, 1, 0, 0 };
  const Point v{ 0, 1, 2, 0 };
  const Point midpoint = o + Point{ 1, 1, 1, 0 };
  const Point outsideSpan = o + Point{ 0, 1, 0, 0 };
  const Point outsideTriangle = o + u + v;
  const std::vector<Point> triangle{ o, o + u, o + v };
  Hull hull;
  REQUIRE( hull.compute( triangle ) );
  Hull::AmbientHalfSpaces constraints;
  REQUIRE( hull.getAmbientHalfSpaces( constraints ) );
  CHECK( constraints.size() == 7 ); // three edges and two affine equations

  const auto check = [&]( const Hull::AmbientPolytope& polytope )
    {
      REQUIRE( polytope.isValid() );
      for ( const auto& vertex : triangle ) CHECK( polytope.isInside( vertex ) );
      CHECK( polytope.isInside( midpoint ) );
      CHECK_FALSE( polytope.isInside( outsideSpan ) );
      CHECK( polytope.count() == 4 );
    };
  check( hull.makeAmbientPolytope() );
  check( Helper::computeLatticePolytope( triangle ) );

  // Exercise the non-simplex fallback even after removal of duplicates.
  const std::vector<Point> parallelogram{
    o, o + u, o + v, outsideTriangle, midpoint, o + Point{ 2, 2, 2, 0 } };
  const auto polytope = Helper::computeLatticePolytope( parallelogram );
  REQUIRE( polytope.isValid() );
  CHECK( polytope.isInside( outsideTriangle ) );
  CHECK_FALSE( polytope.isInside( outsideSpan ) );
  CHECK( polytope.count() == 5 );
}

TEST_CASE( "Ambient constraints also handle empty hulls, points and segments",
           "[generic_lattice_convex_hull][convexity_helper]" )
{
  using Hull = DGtal::GenericLatticeConvexHull<4>;
  using Helper = DGtal::ConvexityHelper<4, DGtal::int64_t, DGtal::int64_t>;
  using Point = Hull::Point;
  Hull hull;
  Hull::AmbientHalfSpaces constraints;
  REQUIRE( hull.compute( std::vector<Point>{} ) );
  CHECK_FALSE( hull.getAmbientHalfSpaces( constraints ) );
  const Point o{ 4, -3, 5, 7 };
  REQUIRE( hull.compute( std::vector<Point>{ o, o } ) );
  REQUIRE( hull.getAmbientHalfSpaces( constraints ) );
  CHECK( constraints.size() == 8 );
  CHECK( hull.makeAmbientPolytope().count() == 1 );

  const Point step{ 2, -3, 0, 0 };
  const std::vector<Point> segment{ o, o + 4 * step, o + 2 * step };
  REQUIRE( hull.compute( segment ) );
  REQUIRE( hull.getAmbientHalfSpaces( constraints ) );
  CHECK( constraints.size() == 8 ); // two endpoints and three affine equations
  const auto polytope = Helper::computeLatticePolytope( segment );
  REQUIRE( polytope.isValid() );
  CHECK( polytope.isInside( o + step ) );
  CHECK_FALSE( polytope.isInside( o + Point{ 1, -1, 0, 0 } ) );
  CHECK( polytope.count() == 5 );
}

TEST_CASE( "QuickHull shares a maximal affine simplex with the reduced hull",
           "[generic_lattice_convex_hull][affine_simplex]" )
{
  using Hull = DGtal::GenericLatticeConvexHull<4>;
  using Point = Hull::Point;
  using QuickHull = DGtal::QuickHull<Hull::Kernel>;
  const Point o{ 4, -3, 5, 7 };
  const Point u{ 2, 1, 0, 0 };
  const Point v{ 0, 1, 2, 0 };
  const std::vector<Point> triangle{
    o + 2 * v, o + u, o + Point{ 1, 1, 1, 0 }, o, o + v, o + 2 * u, o + 2 * v };
  QuickHull quick;
  REQUIRE( quick.setInput( triangle ) );
  CHECK_FALSE( quick.computeConvexHull() );
  REQUIRE( quick.status() == QuickHull::Status::NotFullDimensional );
  REQUIRE( quick.affineSimplex().has_value() );
  REQUIRE( quick.affineSimplex()->size() == 3 );

  Hull::IndexRange inputIndices;
  for ( const auto index : *quick.affineSimplex() )
    {
      REQUIRE( index < quick.comp2input.size() );
      const auto originalIndex = quick.comp2input[index];
      REQUIRE( originalIndex < triangle.size() );
      CHECK( quick.points[index] == triangle[originalIndex] );
      inputIndices.push_back( originalIndex );
    }

  Hull hull;
  REQUIRE( hull.compute( triangle, inputIndices ) );
  CHECK( hull.affine_dimension == 2 );
  const std::set<Point> vertices( hull.positions.begin(), hull.positions.end() );
  const std::set<Point> expected{ o, o + 2 * u, o + 2 * v };
  CHECK( vertices == expected );
  CHECK( hull.count() == 9 );

  CHECK_FALSE( quick.setInput( std::vector<Point>{ o, o + u } ) );
  CHECK_FALSE( quick.affineSimplex().has_value() );
  CHECK_FALSE( quick.setInput( std::vector<Point>{} ) );
  REQUIRE( quick.affineSimplex().has_value() );
  CHECK( quick.affineSimplex()->empty() );

  // Index maps are also populated when no deduplication is requested.
  REQUIRE( quick.setInput( triangle, false ) );
  REQUIRE( quick.comp2input.size() == triangle.size() );
  for ( std::size_t i = 0; i < triangle.size(); ++i )
    CHECK( quick.comp2input[i] == i );
}

TEST_CASE("Intrinsic rank selects planar and spatial hulls in a translated 4D lattice",
          "[generic_lattice_convex_hull][slices]")
{
  using H = DGtal::GenericLatticeConvexHull<4>;
  using P = H::Point;
  const auto lift = [](int x,int y,int z) { return P{x,y,z,7+x-2*y+z}; };
  H h;
  for (int rank : {3,2,3})
    {
      // The supplied simplex consists of interior points. None is extreme.
      std::vector<P> input{lift(2,2,0),lift(3,2,0),lift(2,3,0)};
      if (rank==3) input.push_back(lift(2,2,1));
      const int lo = rank==3 ? -2 : 0;
      const int hi = rank==3 ? 3 : 0;
      for (int z=lo;z<=hi;++z)
        for (int y=0;y<=5;++y)
          for (int x=0;x<=5;++x) input.push_back(lift(x,y,z));
      input.push_back(lift(5,5,hi));
      H::IndexRange simplex{0,1,2};
      if (rank==3) simplex.push_back(3);
      REQUIRE(h.compute(input,simplex));
      CHECK(h.affine_dimension==rank);
      REQUIRE(h.positions.size()==(rank==2 ? 4u : 8u));
      CHECK(h.facets.size()==2u*rank);
      CHECK(h.projected_points.size()==input.size());
      for (std::size_t i=0;i<h.positions.size();++i)
        {
          REQUIRE(h.vertex2point[i]<input.size());
          CHECK(input[h.vertex2point[i]]==h.positions[i]);
          CHECK(h.vertex2point[i]!=input.size()-1);
        }
      for (const auto& face:h.facets)
        {
          CHECK(face.size()==(rank==2 ? 2u : 4u));
          for (auto i:face) CHECK(i<h.positions.size());
        }
      CHECK(h.count()==(rank==2 ? 36 : 216));
      CHECK(h.countInterior()==(rank==2 ? 16 : 64));
      CHECK(h.countBoundary()==(rank==2 ? 20 : 152));
      const auto poly=h.makeAmbientPolytope();
      CHECK(poly.isInside(lift(2,2,0)));
      CHECK_FALSE(poly.isInside(lift(6,2,0)));
      CHECK_FALSE(poly.isInside(lift(2,2,0)+P{0,0,0,1}));
      simplex[1]=simplex[0];
      CHECK_FALSE(h.compute(input,simplex));
    }
}

TEST_CASE("ConvexityHelper recovers a rank-three box in four dimensions",
          "[generic_lattice_convex_hull][convexity_helper]")
{
  using Helper = DGtal::ConvexityHelper<4,int,std::int64_t>;
  using P = Helper::Point;
  std::vector<P> input;
  std::set<P> corners;
  for (int x=0;x<5;++x)
    for (int y=0;y<5;++y)
      for (int z=0;z<5;++z)
        {
          const P p{x,y,z,x+y-z};
          input.push_back(p);
          if (x%4==0 && y%4==0 && z%4==0)
            corners.insert(p);
        }
  input.push_back(input.front());
  const auto vertices = Helper::computeConvexHullVertices(input);
  const std::set<P> actual(vertices.begin(),vertices.end());
  CHECK(actual==corners);
  const auto poly = Helper::computeLatticePolytope(input);
  CHECK(poly.isInside(P{2,2,2,2}));
  CHECK_FALSE(poly.isInside(P{2,2,2,3}));
  CHECK(poly.count()==125);
}

namespace {
template <DGtal::Dimension D>
void checkAffineClouds()
{
  using Hull = DGtal::GenericLatticeConvexHull<D, int, std::int64_t>;
  using Point = typename Hull::Point;
  std::mt19937 engine( 1709 + D );
  std::uniform_int_distribution<int> offset( -5, 5 ), interiorCoordinate( -2, 2 );

  for ( DGtal::Dimension r = 1; r <= D; ++r )
    {
      CAPTURE( D, r );
      Point origin = Point::zero;
      for ( DGtal::Dimension j = 0; j < D; ++j ) origin[j] = offset( engine );

      // The leading r-by-r block is unit lower triangular, hence has rank r.
      std::vector<Point> directions;
      for ( DGtal::Dimension i = 0; i < r; ++i )
        {
          Point v = Point::base( i );
          for ( DGtal::Dimension j = i + 1; j < D; ++j )
            v[j] = (i + j) % 2 ? -1 : 1;
          directions.push_back( v );
        }

      // The corners fix the hull as an affine image of [-3,3]^r.
      std::vector<Point> input;
      for ( unsigned mask = 0; mask < (1u << r); ++mask )
        {
          Point corner = origin;
          for ( DGtal::Dimension i = 0; i < r; ++i )
            corner += ((mask & (1u << i)) ? 3 : -3) * directions[i];
          input.push_back( corner );
        }
      std::vector<Point> interior;
      for ( unsigned sample = 0; sample < 20; ++sample )
        {
          Point p = origin;
          for ( const auto& v : directions ) p += interiorCoordinate( engine ) * v;
          interior.push_back( p );
        }
      input.insert( input.end(), interior.begin(), interior.end() );
      std::shuffle( input.begin(), input.end(), engine );

      Hull hull;
      REQUIRE( hull.compute( input ) );
      REQUIRE( hull.affine_dimension == r );
      auto poly = hull.makeAmbientPolytope();
      REQUIRE( poly.isValid() );
      for ( const auto& p : input ) CHECK( poly.isInside( p ) );

      // These 2r witnesses enclose a relative neighborhood of p by convexity.
      for ( const auto& p : interior )
        for ( const auto& v : directions )
          {
            CHECK( poly.isInside( p - v ) );
            CHECK( poly.isInside( p + v ) );
          }
      CHECK_FALSE( poly.isInside( origin + 4 * directions.front() ) );
      if ( r < D ) CHECK_FALSE( poly.isInside( origin + Point::base( r ) ) );
    }
}
}

TEST_CASE( "Generated lattice clouds have the prescribed affine rank and relative interior",
           "[generic_lattice_convex_hull][affine_cloud]" )
{
  checkAffineClouds<1>();
  checkAffineClouds<2>();
  checkAffineClouds<3>();
  checkAffineClouds<4>();
}
