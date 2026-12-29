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
 * @file testAffineLatticeBasis.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2026/12/03
 *
 * Functions for testing class AffineLatticeBasis.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <vector>
#include "DGtal/geometry/tools/AffineLatticeBasis.h"
#include "DGtalCatch.h"

TEST_CASE( "Saturated projection preserves the lattice count of a translated triangle",
           "[affine_basis][projection]" )
{
  using Point = DGtal::PointVector<4, int>;
  using Projected = DGtal::PointVector<2, int>;
  using Basis = DGtal::AffineBasis<Point>;
  const Point origin( 4, -3, 5, 7 );
  const std::vector<Point> vertices {
    origin, origin + Point( 2, 1, 0, 0 ), origin + Point( 0, 1, 2, 0 ) };
  const Point midpoint = origin + Point( 1, 1, 1, 0 );
  const Basis basis( vertices, Basis::Type::ECHELON_REDUCED );
  REQUIRE( basis.dimension() == 2 );
  const DGtal::AffineLatticeBasis<Point> lattice( basis );

  std::vector<Projected> projected;
  lattice.projectPoints( projected, vertices );
  REQUIRE( projected.size() == 3 );
  CHECK( projected[0] == Projected::zero );
  const auto side = []( const Projected& a, const Projected& b, const Projected& p )
    {
      return ( b[0] - a[0] ) * ( p[1] - a[1] ) - ( b[1] - a[1] ) * ( p[0] - a[0] );
    };
  const auto& a = projected[0];
  const auto& b = projected[1];
  const auto& c = projected[2];
  const int orientation = side( a, b, c );
  REQUIRE( orientation != 0 );
  std::size_t count = 0;
  for ( int x = std::min( { a[0], b[0], c[0] } ); x <= std::max( { a[0], b[0], c[0] } ); ++x )
    for ( int y = std::min( { a[1], b[1], c[1] } ); y <= std::max( { a[1], b[1], c[1] } ); ++y )
      {
        const Projected p( x, y );
        if ( side( a, b, p ) * orientation >= 0
             && side( b, c, p ) * orientation >= 0
             && side( c, a, p ) * orientation >= 0 ) ++count;
      }
  CHECK( count == 4 );
  std::vector<Projected> middle;
  lattice.projectPoints( middle, { midpoint } );
  REQUIRE( middle.size() == 1 );
  CHECK( 2 * middle[0] == b + c );
  CHECK( lattice.recompose( lattice.coordinates( midpoint ) ) == midpoint );
  const auto outside = midpoint + Point( 0, 0, 0, 1 );
  CHECK_FALSE( lattice.contains( outside ) );

  const auto previous = projected;
  CHECK_THROWS_AS( lattice.projectPoints(
    projected, { midpoint, midpoint + Point( 0, 0, 0, 1 ) } ), std::invalid_argument );
  CHECK( projected == previous );
  std::vector<Point> wrongDimension;
  CHECK_THROWS_AS( lattice.projectPoints( wrongDimension, vertices ), std::invalid_argument );
}

TEST_CASE( "Saturated projection counts primitive steps along a line",
           "[affine_basis][projection]" )
{
  using Point = DGtal::PointVector<3, int>;
  using Projected = DGtal::PointVector<1, int>;
  using Basis = DGtal::AffineBasis<Point>;
  const Point origin( -4, 3, 5 );
  const Point step( 2, -3, 0 );
  // The stored direction generates only every fifth point of the line.
  const std::vector<Point> directions { 5 * step };
  const Basis basis( origin, directions, Basis::Type::ECHELON_REDUCED, true );
  const DGtal::AffineLatticeBasis<Point> lattice( basis );
  std::vector<Projected> projected;
  lattice.projectPoints( projected, { origin, origin + step, origin + 5 * step } );
  REQUIRE( projected.size() == 3 );
  CHECK( projected[0][0] == 0 );
  CHECK( std::abs( projected[1][0] ) == 1 );
  CHECK( projected[2][0] == 5 * projected[1][0] );
}

TEST_CASE( "Affine lattice coordinates can be lifted even outside the input lattice",
           "[affine_lattice_basis]" )
{
  using Point = DGtal::PointVector<3, int>;
  using Basis = DGtal::AffineBasis<Point>;
  const Point origin( 1, -2, 3 );
  const std::vector<Point> directions { Point( 2, 1, 0 ), Point( 0, 1, 2 ) };
  const Basis basis( origin, directions, Basis::Type::ECHELON_REDUCED );
  const DGtal::AffineLatticeBasis<Point> lattice( basis );
  REQUIRE( lattice.dimension() == 2 );
  for ( int x = -2; x <= 2; ++x )
    for ( int y = -2; y <= 2; ++y )
      {
        const std::vector<int> coordinates { x, y };
        const auto point = lattice.recompose( coordinates );
        CHECK( basis.isOnAffineSpace( point ) );
        CHECK( lattice.coordinates( point ) == coordinates );
      }
  CHECK_THROWS_AS( lattice.recompose( { 1 } ), std::invalid_argument );

  const Basis singleton( std::vector<Point>{ origin }, Basis::Type::ECHELON_REDUCED );
  const DGtal::AffineLatticeBasis<Point> rankZero( singleton );
  CHECK( rankZero.dimension() == 0 );
  CHECK( rankZero.coordinates( origin ).empty() );
  CHECK( rankZero.recompose( {} ) == origin );
  CHECK_FALSE( rankZero.contains( Point::zero ) );
}

TEST_CASE( "An affine lattice can be built directly from integer points",
           "[affine_lattice_basis]" )
{
  using InputPoint = DGtal::PointVector<4, int>;
  using Point = DGtal::PointVector<4, DGtal::int64_t>;
  using Lattice = DGtal::AffineLatticeBasis<Point>;
  const std::vector<InputPoint> points {
    InputPoint( 4, -3, 5, 7 ), InputPoint( 4, -3, 5, 7 ),
    InputPoint( 6, -2, 5, 7 ), InputPoint( 8, -1, 5, 7 ),
    InputPoint( 4, -2, 7, 7 ) };
  const Lattice lattice( points );
  const Point origin( 4, -3, 5, 7 );
  const Point midpoint( 5, -2, 6, 7 );
  CHECK( lattice.origin() == origin );
  REQUIRE( lattice.dimension() == 2 );
  CHECK( lattice.recompose( lattice.coordinates( midpoint ) ) == midpoint );
  CHECK_FALSE( lattice.contains( Point( 5, -2, 6, 8 ) ) );

  const DGtal::AffineLatticeBasis singleton( std::vector<Point>{ origin } );
  CHECK( singleton.dimension() == 0 );
  CHECK( singleton.coordinates( origin ).empty() );
  CHECK_THROWS_AS( Lattice( std::vector<InputPoint>{} ), std::invalid_argument );
}
