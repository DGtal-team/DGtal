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
 * @file testQuickHull.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2020/02/01
 *
 * Functions for testing class QuickHull.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <iostream>
#include <vector>
#include <algorithm>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/geometry/tools/QuickHull.h"
#include "DGtal/geometry/tools/AffineGeometry.h"
#include "DGtalCatch.h"
///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;

std::random_device rd;
std::mt19937 g(rd());

template <typename Point>
std::vector< Point >
randomPointsInBall( int nb, int R )
{
  std::vector< Point > V;
  Point c = Point::diagonal( R );
  double R2 = (double) R * (double) R;
  for ( int i = 0; i < nb; ) {
    Point p;
    for ( DGtal::Dimension k = 0; k < Point::dimension; ++k )
      p[ k ] = rand() % (2*R);
    if ( ( p - c ).squaredNorm() < R2 ) { V.push_back( p ); i++; }
  }
  return V;
}

template < typename Point >
std::vector< Point >
makeRandomLatticePointsFromDirVectors( int nb, const vector< Point>& V )
{
  std::uniform_int_distribution<int> U(-10, 10);
  vector< Point > P;
  int n = V[0].size();
  int m = V.size();
  Point A;
  for ( auto i = 0; i < n; i++ )
    A[ i ] = U( g );
  P.push_back( A );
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
// // Functions for testing class QuickHull in 2D.
// ///////////////////////////////////////////////////////////////////////////////

SCENARIO( "QuickHull< ConvexHullIntegralKernel< 2 > > unit tests", "[quickhull][integral_kernel][2d]" )
{
  typedef ConvexHullIntegralKernel< 2 >    QHKernel;
  typedef QuickHull< QHKernel >            QHull;
  typedef SpaceND< 2, int >                Space;
  typedef Space::Point                     Point;
  typedef QHull::Index                     Index;
  typedef QHull::IndexRange                IndexRange;


  GIVEN( "Given a star { (0,0), (-4,-1), (-3,5), (7,3), (5, -2) } " ) {
    std::vector<Point> V
      = { Point(0,0), Point(-4,-1), Point(-3,5), Point(7,3), Point(5, -2) };
    QHull hull;
    hull.setInput( V, false );
    hull.computeConvexHull();
    THEN( "The convex hull is valid and contains every point" ) {
      REQUIRE( hull.check() );
    }
    THEN( "Its convex hull has 4 vertices" ) {
      REQUIRE( hull.nbVertices() == 4 );
    }
    THEN( "Its convex hull has 4 facets" ) {
      REQUIRE( hull.nbFacets() == 4 );
    }
    THEN( "Its facets form a linked list" ) {
      std::vector< IndexRange > facets;
      hull.getFacetVertices( facets );
      std::vector< Index > next( hull.nbVertices(), (Index) -1 );
      Index nb_zero_next = hull.nbVertices();
      Index  nb_two_next = 0;
      for ( auto f : facets ) {
        if ( next[ f[ 0 ] ] != (Index) -1 ) nb_two_next += 1;
        else {
          next[ f[ 0 ] ] = f[ 1 ];
          nb_zero_next  -= 1;
        }
      }
      REQUIRE( nb_zero_next == 0 );
      REQUIRE( nb_two_next == 0 );
    }
  }
  GIVEN( "Given 100 random point in a ball of radius 50 " ) {
    std::vector<Point> V = randomPointsInBall< Point >( 100, 50 );
    QHull hull;
    hull.setInput( V, false );
    hull.computeConvexHull();
    THEN( "The convex hull is valid and contains every point" ) {
      REQUIRE( hull.check() );
    }
    THEN( "Its convex hull has the same number of vertices and facets" ) {
      REQUIRE( hull.nbVertices() == hull.nbFacets() );
    }
    THEN( "Its convex hull has much fewer vertices than input points" ) {
      REQUIRE( 2*hull.nbVertices() <= hull.nbPoints() );
    }
    THEN( "Its facets form a linked list" ) {
      std::vector< IndexRange > facets;
      hull.getFacetVertices( facets );
      std::vector< Index > next( hull.nbVertices(), (Index) -1 );
      Index nb_zero_next = hull.nbVertices();
      Index  nb_two_next = 0;
      for ( auto f : facets ) {
        if ( next[ f[ 0 ] ] != (Index) -1 ) nb_two_next += 1;
        else {
          next[ f[ 0 ] ] = f[ 1 ];
          nb_zero_next  -= 1;
        }
      }
      REQUIRE( nb_zero_next == 0 );
      REQUIRE( nb_two_next == 0 );
    }
  }
}

SCENARIO( "QuickHull< ConvexHullIntegralKernel< 2 > > dimensionality tests", "[quickhull][integral_kernel][2d][not_full_dimensional]" )
{
  typedef ConvexHullIntegralKernel< 2 >    QHKernel;
  typedef QuickHull< QHKernel >            QHull;
  typedef SpaceND< 2, int >                Space;
  typedef Space::Point                     Point;
  typedef AffineGeometry< Point >            Affine;

  std::vector< Point > V = { Point{ 3, 1 } };

  GIVEN( "Given 100 aligned points" ) {
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality" ) {
      CAPTURE( d );
      REQUIRE( d == 1 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 aligned points + another not aligned" ) {
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    X.push_back( X[ 0 ] + Point(-1,1) );
    std::shuffle( X.begin(), X.end(), g );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect full dimensionality" ) {
      CAPTURE( d );
      REQUIRE( d == 2 );
    }
    THEN( "QuickHull should detect full dimensionality" ) {
      REQUIRE( ok == true );
      REQUIRE( status != QHull::Status::NotFullDimensional );
    }
    THEN( "QuickHull should find 3 vertices" ) {
      REQUIRE( hull.nbVertices() == 3 );
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// Functions for testing class QuickHull in 3D.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "QuickHull< ConvexHullIntegralKernel< 3 > > unit tests", "[quickhull][integral_kernel][3d]" )
{
  typedef ConvexHullIntegralKernel< 3 >    QHKernel;
  typedef QuickHull< QHKernel >            QHull;
  typedef SpaceND< 3, int >                Space;
  typedef Space::Point                     Point;
  typedef QHull::IndexRange                IndexRange;


  GIVEN( "Given an octahedron" ) {
    const int R = 5;
    std::vector<Point> V = { Point( 0,0,0 ) };
    for ( Dimension k = 0; k < 3; ++k ) {
      V.push_back( Point::base( k,  R ) );
      V.push_back( Point::base( k, -R ) );
    }
    QHull hull;
    hull.setInput( V, false );
    hull.setInitialSimplex( IndexRange { 0, 1, 3, 5 } );
    hull.computeConvexHull();
    THEN( "The convex hull is valid and contains every point" ) {
      REQUIRE( hull.check() );
    }
    THEN( "Its convex hull has 6 vertices" ) {
      REQUIRE( hull.nbVertices() == 6 );
    }
    THEN( "Its convex hull has 8 facets" ) {
      REQUIRE( hull.nbFacets() == 8 );
    }
  }
  GIVEN( "Given 100 random point in a ball of radius 50 " ) {
    std::vector<Point> V = randomPointsInBall< Point >( 100, 50 );
    QHull hull;
    hull.setInput( V, false );
    hull.computeConvexHull();
    THEN( "The convex hull is valid and contains every point" ) {
      REQUIRE( hull.check() );
    }
    THEN( "Its convex hull has more facets than vertices" ) {
      REQUIRE( hull.nbVertices() < hull.nbFacets() );
    }
    THEN( "Its convex hull has fewer vertices than input points" ) {
      REQUIRE( hull.nbVertices() < hull.nbPoints() );
    }
  }
}

SCENARIO( "QuickHull< ConvexHullIntegralKernel< 3 > > dimensionality tests", "[quickhull][integral_kernel][3d][not_full_dimensional]" )
{
  typedef ConvexHullIntegralKernel< 3 >    QHKernel;
  typedef QuickHull< QHKernel >            QHull;
  typedef SpaceND< 3, int >                Space;
  typedef Space::Point                     Point;
  typedef AffineGeometry< Point >            Affine;

  GIVEN( "Given 100 aligned points" ) {
    std::vector< Point > V = { Point{ 3, 1, -1 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality" ) {
      CAPTURE( d );
      REQUIRE( d == 1 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 aligned points + another not aligned" ) {
    std::vector< Point > V = { Point{ 3, 2, -1 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    X.push_back( X[ 0 ] + Point(-1,1,-1) );
    std::shuffle( X.begin(), X.end(), g );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality (dimension 2)" ) {
      CAPTURE( d );
      REQUIRE( d == 2 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 points on a lattice plane" ) {
    std::vector< Point > V = { Point{ 3, 1, -1 }, Point{ -2, 2, 1 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality (dimension 2)" ) {
      CAPTURE( d );
      REQUIRE( d == 2 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 points on a lattice plane + a point just outside" ) {
    std::vector< Point > V = { Point{ 3, 1, -1 }, Point{ -2, 2, 1 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    X.push_back( X[ 0 ] + Point(-1,1,-1) );
    std::shuffle( X.begin(), X.end(), g );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect full dimensionality" ) {
      CAPTURE( d );
      REQUIRE( d == 3 );
    }
    THEN( "QuickHull should detect full dimensionality" ) {
      REQUIRE( ok == true );
      REQUIRE( status != QHull::Status::NotFullDimensional );
    }
    THEN( "QuickHull should have more than 3 vertices" ) {
      REQUIRE( hull.nbVertices() > 3 );
    }
  }

}


///////////////////////////////////////////////////////////////////////////////
// Functions for testing class QuickHull in 4D.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "QuickHull< ConvexHullIntegralKernel< 4 > > unit tests", "[quickhull][integral_kernel][4d]" )
{
  typedef ConvexHullIntegralKernel< 4 >    QHKernel;
  typedef QuickHull< QHKernel >            QHull;
  typedef SpaceND< 4, int >                Space;
  typedef Space::Point                     Point;


  GIVEN( "Given an octahedron" ) {
    const int R = 5;
    std::vector<Point> V = { Point( 0,0,0,0 ) };
    for ( Dimension k = 0; k < 4; ++k ) {
      V.push_back( Point::base( k,  R ) );
      V.push_back( Point::base( k, -R ) );
    }
    QHull hull;
    hull.setInput( V, false );
    hull.computeConvexHull();
    THEN( "The convex hull is valid and contains every point" ) {
      REQUIRE( hull.check() );
    }
    THEN( "Its convex hull has 8 vertices" ) {
      REQUIRE( hull.nbVertices() == 8 );
    }
    THEN( "Its convex hull has 16 facets" ) {
      REQUIRE( hull.nbFacets() == 16 );
    }
  }
  GIVEN( "Given 100 random point in a ball of radius 50 " ) {
    std::vector<Point> V = randomPointsInBall< Point >( 100, 50 );
    QHull hull;
    hull.setInput( V, false );
    hull.computeConvexHull();
    THEN( "The convex hull is valid and contains every point" ) {
      REQUIRE( hull.check() );
    }
    THEN( "Its convex hull has fewer vertices than input points" ) {
      REQUIRE( hull.nbVertices() < hull.nbPoints() );
    }
  }
}

SCENARIO( "QuickHull< ConvexHullIntegralKernel< 4 > > dimensionality tests", "[quickhull][integral_kernel][4d][not_full_dimensional]" )
{
  typedef ConvexHullIntegralKernel< 4 >    QHKernel;
  typedef QuickHull< QHKernel >            QHull;
  typedef SpaceND< 4, int >                Space;
  typedef Space::Point                     Point;
  typedef AffineGeometry< Point >            Affine;

  GIVEN( "Given 100 aligned points" ) {
    std::vector< Point > V = { Point{ 3, 1, -1, 2 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality" ) {
      CAPTURE( d );
      REQUIRE( d == 1 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 aligned points + another not aligned" ) {
    std::vector< Point > V = { Point{ 3, 2, -1, 2 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    X.push_back( X[ 0 ] + Point(-1,1,-1,0) );
    std::shuffle( X.begin(), X.end(), g );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality (dimension 2)" ) {
      CAPTURE( d );
      REQUIRE( d == 2 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 points on a lattice 2d plane" ) {
    std::vector< Point > V = { Point{ 3, 1, -1, 2 }, Point{ -2, 2, 1, -1 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality (dimension 2)" ) {
      CAPTURE( d );
      REQUIRE( d == 2 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 points on a lattice plane + a point just outside" ) {
    std::vector< Point > V = { Point{ 3, 1, -1, 2 }, Point{ -2, 2, 1, -1 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    X.push_back( X[ 0 ] + Point(-1,1,-1,0) );
    std::shuffle( X.begin(), X.end(), g );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality (dimension 3)" ) {
      CAPTURE( d );
      REQUIRE( d == 3 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 points on a lattice 3d plane" ) {
    std::vector< Point > V = { Point{ 3, 1, -1, 2 }, Point{ -2, 2, 1, -1 }, Point{ 0, -3, -2, 2 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect not full dimensionality (dimension 3)" ) {
      CAPTURE( d );
      REQUIRE( d == 3 );
    }
    THEN( "QuickHull should detect not full dimensionality" ) {
      REQUIRE( ok == false );
      REQUIRE( status == QHull::Status::NotFullDimensional );
    }
  }

  GIVEN( "Given 100 points on a lattice 3d plane + one exterior point" ) {
    std::vector< Point > V = { Point{ 3, 1, -1, 2 }, Point{ -2, 2, 1, -1 }, Point{ 0, -3, -2, 2 } };
    auto X = makeRandomLatticePointsFromDirVectors( 100, V );
    X.push_back( X[ 0 ] + Point(-1,1,-1,0) );
    std::shuffle( X.begin(), X.end(), g );
    auto I = Affine::affineSubset( X );
    auto d = Affine::affineDimension( X );
    QHull hull;
    hull.setInput( X, false );
    bool ok = hull.computeConvexHull();
    auto status = hull.status();
    THEN( "AffineSubset should detect full dimensionality" ) {
      CAPTURE( d );
      REQUIRE( d == 4 );
    }
    THEN( "QuickHull should detect full dimensionality" ) {
      REQUIRE( ok == true );
      REQUIRE( status != QHull::Status::NotFullDimensional );
    }
    THEN( "QuickHull should have more than 4 vertices" ) {
      REQUIRE( hull.nbVertices() > 4 );
    }
    THEN( "QuickHull should have more than 4 facets" ) {
      REQUIRE( hull.nbFacets() > 4 );
    }
  }

}

TEST_CASE( "QuickHull validates explicit simplex indices and keeps deduplication maps",
           "[quickhull][incremental]" )
{
  using Hull = QuickHull<ConvexHullIntegralKernel<2, int, int64_t>>;
  using Point = Hull::Point;
  const std::vector<Point> input{ Point(2, 0), Point(0, 0), Point(0, 2), Point(2, 0) };
  Hull hull;
  REQUIRE( hull.setInput( input ) );
  REQUIRE( hull.points.size() == 3 );
  for ( std::size_t i = 0; i < input.size(); ++i )
    CHECK( hull.points[hull.input2comp[i]] == input[i] );
  CHECK( hull.input2comp[0] == hull.input2comp[3] );
  // Index 3 is out of range after deduplication. Rejection emits a diagnostic.
  CHECK_FALSE( hull.setInitialSimplex( { 0, 1, 3 } ) );
  CHECK( hull.status() == Hull::Status::NotFullDimensional );
}

TEST_CASE( "QuickHull appends input and computational indices",
           "[quickhull][incremental]" )
{
  using Hull = QuickHull<ConvexHullIntegralKernel<2, int, int64_t>>;
  using Point = Hull::Point;
  using Points = std::vector<Point>;
  const Points input{ Point(4, 0), Point(0, 0), Point(0, 4), Point(4, 0) };
  Hull hull;
  CHECK_FALSE( hull.addPoints( input ) );
  REQUIRE( hull.setInput( input ) );
  REQUIRE( hull.computeConvexHull( Hull::Status::AllCompleted ) );
  const auto original = hull.points;
  const auto originalInputMap = hull.input2comp;
  const auto originalCompMap = hull.comp2input;

  const Points interior{ Point(1, 1), Point(0, 1) };
  REQUIRE( hull.addPoints( interior ) );
  CHECK( hull.points[3] == interior[0] );
  CHECK( hull.points[4] == interior[1] );
  CHECK( hull.input2comp[4] == 3 );
  CHECK( hull.comp2input[4] == 5 );
  CHECK( hull.p2v[3] == Hull::UNASSIGNED );
  CHECK( hull.p2v[4] == Hull::UNASSIGNED );

  const Points extend{ Point(4, 4), Point(1, 1), Point(4, 4) };
  REQUIRE( hull.addPoints( extend, true ) );
  CHECK( hull.status() == Hull::Status::AllCompleted );
  CHECK( hull.points.size() == 6 );
  CHECK( hull.input2comp[6] == 5 );
  CHECK( hull.input2comp[7] == 3 );
  CHECK( hull.input2comp[8] == 5 );
  CHECK( hull.comp2input[5] == 6 );
  CHECK( std::equal( original.begin(), original.end(), hull.points.begin() ) );
  CHECK( std::equal( originalInputMap.begin(), originalInputMap.end(), hull.input2comp.begin() ) );
  CHECK( std::equal( originalCompMap.begin(), originalCompMap.end(), hull.comp2input.begin() ) );
  REQUIRE( hull.addPoints( Points{} ) );
  REQUIRE( hull.check() );
  Points vertices;
  REQUIRE( hull.getVertexPositions( vertices ) );
  std::sort( vertices.begin(), vertices.end() );
  const Points expected{ Point(0, 0), Point(0, 4), Point(4, 0), Point(4, 4) };
  CHECK( vertices == expected );
}

template <unsigned int dim>
void checkQuickHullBatches()
{
  using Hull = QuickHull<ConvexHullIntegralKernel<dim, int, int64_t>>;
  using Point = typename Hull::Point;
  using Points = std::vector<Point>;
  std::mt19937 generator( 946 + dim );
  std::uniform_int_distribution<int> coord( -2, 2 );
  for ( int trial = 0; trial < 8; ++trial )
    {
      Points total( 1 );
      for ( unsigned k = 0; k < dim; ++k )
        {
          Point point;
          point[k] = 1;
          total.push_back( point );
        }
      Hull incremental( typename Hull::Kernel{}, 0, 2 );
      REQUIRE( incremental.setInput( total ) );
      const auto target = trial % 2 ? Hull::Status::FacetsCompleted : Hull::Status::VerticesCompleted;
      REQUIRE( incremental.computeConvexHull( target ) );
      for ( int step = 0; step < 4; ++step )
        {
          Points batch( 30 );
          for ( auto& point : batch )
            for ( auto& x : point ) x = coord( generator );
          total.insert( total.end(), batch.begin(), batch.end() );
          REQUIRE( incremental.addPoints( batch, trial % 2 ) );
          CHECK( incremental.status() == target );
          REQUIRE( incremental.check() );
          Hull reference;
          REQUIRE( reference.setInput( total ) );
          REQUIRE( reference.computeConvexHull() );
          REQUIRE( reference.check() );
          CHECK( incremental.nbFacets() == reference.nbFacets() );
          Hull observed = incremental;
          if ( target == Hull::Status::FacetsCompleted )
            REQUIRE( observed.computeVertices() );
          Points actual, expected;
          REQUIRE( observed.getVertexPositions( actual ) );
          REQUIRE( reference.getVertexPositions( expected ) );
          std::sort( actual.begin(), actual.end() );
          std::sort( expected.begin(), expected.end() );
          CHECK( actual == expected );
        }
    }
}

TEST_CASE( "QuickHull batch updates agree with a single computation through dimension four",
           "[quickhull][incremental]" )
{
  checkQuickHullBatches<2>();
  checkQuickHullBatches<3>();
  checkQuickHullBatches<4>();
}

TEST_CASE( "QuickHull extends a five-dimensional cube across a ridge with a dependent prefix",
           "[quickhull][incremental][ridge]" )
{
  using Hull = QuickHull<ConvexHullIntegralKernel<5, int, int64_t>>;
  using Point = Hull::Point;
  using Affine = AffineGeometry<PointVector<5, int64_t>>;
  std::vector<Point> cube;
  for ( unsigned mask = 0; mask < 32; ++mask )
    {
      Point point;
      for ( Dimension axis = 0; axis < 5; ++axis ) point[axis] = (mask >> axis) & 1;
      cube.push_back( point );
    }

  Hull hull;
  REQUIRE( hull.setInput( cube, false ) ); // Keep the vertex order on the ridge.
  REQUIRE( hull.computeConvexHull() );
  REQUIRE( hull.check() );
  REQUIRE( hull.nbFacets() == 10 );

  const auto facetOnUpperFace = [&]( Dimension axis )
    {
      return std::find_if( hull.facets.cbegin(), hull.facets.cend(),
                           [&]( const Hull::Facet& facet )
                           {
                             return std::all_of( facet.on_set.cbegin(), facet.on_set.cend(),
                                                 [&]( Hull::Index i ) { return hull.points[i][axis] == 1; } );
                           } );
    };
  const auto visible = facetOnUpperFace( 4 );
  const auto hidden = facetOnUpperFace( 3 );
  REQUIRE( visible != hull.facets.cend() );
  REQUIRE( hidden != hull.facets.cend() );
  const Point apex{ 0, 0, 0, 0, 2 };
  REQUIRE( hull.kernel.height( visible->H, apex ) > 0 );
  REQUIRE( hull.kernel.height( hidden->H, apex ) < 0 );
  REQUIRE( std::find( visible->neighbors.begin(), visible->neighbors.end(),
                      hidden - hull.facets.cbegin() ) != visible->neighbors.end() );

  Hull::IndexRange ridge;
  std::set_intersection( visible->on_set.begin(), visible->on_set.end(),
                         hidden->on_set.begin(), hidden->on_set.end(),
                         std::back_inserter( ridge ) );
  REQUIRE( ridge.size() == 8 );
  // The first four ridge vertices have x2 = 0 and lie on the same square.
  auto extendedPoints = cube;
  extendedPoints.push_back( apex );
  Hull::IndexRange prefix{ cube.size(), ridge[0], ridge[1], ridge[2], ridge[3] };
  REQUIRE( Affine::affineSubset( extendedPoints, prefix ).size() == 4 );
  ridge.insert( ridge.begin(), cube.size() );
  REQUIRE( Affine::affineSubset( extendedPoints, ridge ).size() == 5 );

  REQUIRE( hull.addPoints( std::vector<Point>{ apex } ) );
  REQUIRE( hull.check() );
  std::vector<Point> actual;
  REQUIRE( hull.getVertexPositions( actual ) );
  // (0,0,0,0,1) becomes the midpoint between the origin and the apex.
  extendedPoints.erase( extendedPoints.begin() + 16 );
  std::sort( actual.begin(), actual.end() );
  std::sort( extendedPoints.begin(), extendedPoints.end() );
  CHECK( actual == extendedPoints );
}

TEST_CASE( "Four-dimensional facet adjacency finds a non-collinear witness",
           "[quickhull][ridge]" )
{
  using Kernel = ConvexHullIntegralKernel<4, int, int64_t>;
  struct Hull : QuickHull<Kernel>
  {
    using QuickHull<Kernel>::areFacetsNeighbor;
  };
  using Point = Hull::Point;
  Hull hull;
  const auto lo = std::numeric_limits<int>::min();
  const auto hi = std::numeric_limits<int>::max();
  hull.points = { Point(lo, lo, 0, 0), Point(lo, lo, 0, 0), Point(0, 0, 0, 0),
                  Point(hi, hi, 0, 0), Point(hi, lo, 0, 0) };
  hull.facets.resize( 2 );

  // Distinct supporting planes x2 = 0 and x3 = 0 share the (x0,x1)-plane.
  // Unequal indices can still name the same position.
  hull.facets[0].on_set = { 0, 1, 2, 3, 4 };
  hull.facets[1].on_set = { 0, 1, 2, 3 };
  CHECK_FALSE( hull.areFacetsNeighbor( 0, 1 ) );
  hull.facets[1].on_set.push_back( 4 );
  CHECK( hull.areFacetsNeighbor( 0, 1 ) );
}

TEST_CASE( "Cone planes widen products before primitive reduction", "[quickhull][cone]" )
{
  using Kernel = ConvexHullIntegralKernel<2, int64_t, int64_t>;
  using Point = Kernel::CoordinatePoint;
  Kernel kernel;
  const int64_t k = 4000000000LL;
  const std::vector<Point> points{{k,k},{k,k-1},{k-1,k},{k-1,k-1}};
  const auto f1 = kernel.compute(points, {0,1}, 3);
  const auto f2 = kernel.compute(points, {0,2}, 3);
  // x <= k and y <= k. Both intercept products exceed signed 64 bits.
  const auto h = kernel.coneHalfSpace(f1,f2,k,-k);
  CHECK( h.internalNormal() == Point(1,1) );
  CHECK( h.internalIntercept() == 2*k );
  CHECK( kernel.equal(kernel.coneHalfSpace(f1,f2,0,-1),f1) );
  // Moving the apex one unit destroys the common factor.
  CHECK_THROWS_AS( kernel.coneHalfSpace(f1,f2,k,1-k), std::overflow_error );
}

TEST_CASE( "Tangent cube faces extend once across consecutive batches", "[quickhull][cone]" )
{
  using Hull = QuickHull<ConvexHullIntegralKernel<3,int,int64_t>>;
  using Points = std::vector<Hull::Point>;
  Hull hull;
  REQUIRE( hull.setInput(Points{{0,0,0},{1,0,0},{0,1,0},{0,0,1}},false) );
  REQUIRE( hull.computeConvexHull() );
  REQUIRE( hull.addPoints(Points{{1,1,0},{1,0,1},{0,1,1},{1,1,1}}) );
  REQUIRE( hull.check() );
  CHECK( hull.nbFacets() == 6 );
  REQUIRE( hull.addPoints(Points{{2,0,0},{2,1,0},{2,0,1},{2,1,1}}) );
  REQUIRE( hull.check() );
  CHECK( hull.nbFacets() == 6 );
  for (const auto& facet : hull.facets) CHECK( facet.neighbors.size() == 4 );
}

TEST_CASE( "Cone construction also supports lifted and arbitrary precision kernels", "[quickhull][cone]" )
{
  const std::vector<PointVector<2,int>> points = {{0,0},{2,0},{0,2},{2,2},{1,1},{3,1}};
  auto verify = [&](auto kernel) {
    QuickHull<decltype(kernel)> hull(kernel);
    REQUIRE(hull.setInput(points));
    REQUIRE(hull.computeConvexHull());
    REQUIRE(hull.check());
  };
  verify(DelaunayIntegralKernel<2,int,std::int64_t>());
  verify(DelaunayRationalKernel<2,std::int64_t,std::int64_t>(1.0));
  verify(ConvexHullIntegralKernel<2,int,DGtal::BigInteger>());
}
