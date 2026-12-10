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
 * @file testConvexityHelper.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2020/02/01
 *
 * Functions for testing class ConvexityHelper.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <iostream>
#include <vector>
#include <algorithm>
#include <limits>
#include <random>
#include <stdexcept>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/geometry/tools/AffineGeometry.h"
#include "DGtal/geometry/volumes/ConvexityHelper.h"
#include "DGtal/kernel/LatticeSetByIntervals.h"
#include "DGtal/shapes/SurfaceMesh.h"
#include "DGtalCatch.h"
///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;


///////////////////////////////////////////////////////////////////////////////
// Functions for testing class ConvexityHelper in 2D.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "ConvexityHelper< 2 > unit tests",
          "[convexity_helper][lattice_polytope][2d]" )
{
  typedef ConvexityHelper< 2 >    Helper;
  typedef Helper::Point           Point;
  typedef ConvexCellComplex< Point > CvxCellComplex;
  GIVEN( "Given a star { (0,0), (-4,-1), (-3,5), (7,3), (5, -2) } " ) {
    std::vector<Point> V
      = { Point(0,0), Point(-4,-1), Point(-3,5), Point(7,3), Point(5, -2) };
    WHEN( "Computing its lattice polytope" ){
      const auto P = Helper::computeLatticePolytope( V, false, true );
      CAPTURE( P );
      THEN( "The polytope is valid and has 4 non trivial facets" ) {
        REQUIRE( P.nbHalfSpaces() - 4 == 4 );
      }
      THEN( "The polytope is Minkowski summable" ) {
        REQUIRE( P.canBeSummed() );
      }
      THEN( "The polytope contains the input points" ) {
        REQUIRE( P.isInside( V[ 0 ] ) );
        REQUIRE( P.isInside( V[ 1 ] ) );
        REQUIRE( P.isInside( V[ 2 ] ) );
        REQUIRE( P.isInside( V[ 3 ] ) );
        REQUIRE( P.isInside( V[ 4 ] ) );
      }
      THEN( "The polytope contains 58 points" ) {
        REQUIRE( P.count() == 58 );
      }
      THEN( "The interior of the polytope contains 53 points" ) {
        REQUIRE( P.countInterior() == 53 );
      }
      THEN( "The boundary of the polytope contains 5 points" ) {
        REQUIRE( P.countBoundary() == 5 );
      }
    }
  }
  GIVEN( "Given a square with an additional outside vertex " ) {
    std::vector<Point> V
      = { Point(-10,-10), Point(10,-10), Point(-10,10), Point(10,10),
      Point(0,18) };
    WHEN( "Computing its Delaunay cell complex" ){
      CvxCellComplex complex;
      bool ok = Helper::computeDelaunayCellComplex( complex, V, false );
      CAPTURE( complex );
      THEN( "The complex has 2 cells, 6 faces, 5 vertices" ) {
        REQUIRE( ok );
        REQUIRE( complex.nbCells() == 2 );
        REQUIRE( complex.nbFaces() == 6 );
        REQUIRE( complex.nbVertices() == 5 );
      }
      THEN( "The faces of cells are finite" ) {
        bool ok_finite = true;
        for ( CvxCellComplex::Size c = 0; c < complex.nbCells(); ++c ) {
          const auto faces = complex.cellFaces( c );
          for ( auto f : faces )
            ok_finite = ok_finite && ! complex.isInfinite( complex.faceCell( f ) );
        }
        REQUIRE( ok_finite );
      }
      THEN( "The opposite of faces of cells are infinite except two" ) {
        int  nb_finite   = 0;
        for ( CvxCellComplex::Size c = 0; c < complex.nbCells(); ++c ) {
          const auto faces = complex.cellFaces( c );
          for ( auto f : faces ) {
            const auto opp_f = complex.opposite( f );
            nb_finite += complex.isInfinite( complex.faceCell( opp_f ) ) ? 0 : 1;
          }
        }
        REQUIRE( nb_finite == 2 );
      }
    }
  }
  GIVEN( "Given a degenerated polytope { (0,0), (3,-1), (9,-3), (-6,2) } " ) {
    std::vector<Point> V
      = { Point(0,0), Point(3,-1), Point(9,-3), Point(-6,2) };
    WHEN( "Computing its lattice polytope" ){
      const auto P = Helper::computeLatticePolytope( V, false, true );
      CAPTURE( P );
      THEN( "The polytope is valid and has 2 non trivial facets" ) {
        REQUIRE( P.nbHalfSpaces() - 4 == 2 );
      }
      THEN( "The polytope contains 6 points" ) {
        REQUIRE( P.count() == 6 );
      }
      THEN( "The polytope contains no interior points" ) {
        REQUIRE( P.countInterior() == 0 );
      }
    }
    WHEN( "Computing the vertices of its convex hull" ){
      auto X = Helper::computeConvexHullVertices( V, false );
      std::sort( X.begin(), X.end() );
      CAPTURE( X );
      THEN( "The polytope is a segment defined by two points" ) {
        REQUIRE( X.size() == 2 );
        REQUIRE( X[ 0 ] == Point(-6, 2) );
        REQUIRE( X[ 1 ] == Point( 9,-3) );
      }
    }
  }
  GIVEN( "Given a degenerated simplex { (4,0), (7,2), (-5,-6) } " ) {
    std::vector<Point> V
      = { Point(4,0), Point(7,2), Point(-5,-6) };
    WHEN( "Computing its lattice polytope" ){
      const auto P = Helper::computeLatticePolytope( V, false, true );
      CAPTURE( P );
      THEN( "The polytope is valid and has 2 non trivial facets" ) {
        REQUIRE( P.nbHalfSpaces() - 4 == 2 );
      }
      THEN( "The polytope contains 5 points" ) {
        REQUIRE( P.count() == 5 );
      }
      THEN( "The polytope contains no interior points" ) {
        REQUIRE( P.countInterior() == 0 );
      }
    }
    WHEN( "Computing the vertices of its convex hull" ){
      auto X = Helper::computeConvexHullVertices( V, false );
      std::sort( X.begin(), X.end() );
      CAPTURE( X );
      THEN( "The polytope is a segment defined by two points" ) {
        REQUIRE( X.size() == 2 );
        REQUIRE( X[ 0 ] == Point(-5,-6) );
        REQUIRE( X[ 1 ] == Point( 7, 2) );
      }
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// Functions for testing class ConvexityHelper in 3D.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "ConvexityHelper< 3 > unit tests",
          "[convexity_helper][3d]" )
{
  typedef ConvexityHelper< 3 >    Helper;
  typedef Helper::Point           Point;
  typedef Helper::RealPoint       RealPoint;
  typedef Helper::RealVector      RealVector;
  typedef SurfaceMesh< RealPoint, RealVector > SMesh;
  typedef PolygonalSurface< Point > LatticePolySurf;
  typedef ConvexCellComplex< Point > CvxCellComplex;
  GIVEN( "Given an octahedron star { (0,0,0), (-2,0,0), (2,0,0), (0,-2,0), (0,2,0), (0,0,-2), (0,0,2) } " ) {
    std::vector<Point> V
      = { Point(0,0,0), Point(-2,0,0), Point(2,0,0), Point(0,-2,0), Point(0,2,0),
      Point(0,0,-2), Point(0,0,2) };
    WHEN( "Computing its lattice polytope" ){
      const auto P = Helper::computeLatticePolytope( V, false, true );
      CAPTURE( P );
      THEN( "The polytope is valid and has 8 non trivial facets plus 12 edge constraints" ) {
        REQUIRE( P.nbHalfSpaces() - 6 == 20 );
      }
      THEN( "The polytope is Minkowski summable" ) {
        REQUIRE( P.canBeSummed() );
      }
      THEN( "The polytope contains the input points" ) {
        REQUIRE( P.isInside( V[ 0 ] ) );
        REQUIRE( P.isInside( V[ 1 ] ) );
        REQUIRE( P.isInside( V[ 2 ] ) );
        REQUIRE( P.isInside( V[ 3 ] ) );
        REQUIRE( P.isInside( V[ 4 ] ) );
        REQUIRE( P.isInside( V[ 5 ] ) );
        REQUIRE( P.isInside( V[ 6 ] ) );
      }
      THEN( "The polytope contains 25 points" ) {
        REQUIRE( P.count() == 25 );
      }
      THEN( "The interior of the polytope contains 7 points" ) {
        REQUIRE( P.countInterior() == 7 );
      }
      THEN( "The boundary of the polytope contains 18 points" ) {
        REQUIRE( P.countBoundary() == 18 );
      }
    }
    WHEN( "Computing the boundary of its convex hull as a SurfaceMesh" ){
      SMesh smesh;
      bool ok = Helper::computeConvexHullBoundary( smesh, V, false );
      CAPTURE( smesh );
      THEN( "The surface mesh is valid and has 6 vertices, 12 edges and 8 faces" ) {
        REQUIRE( ok );
        REQUIRE( smesh.nbVertices() == 6 );
        REQUIRE( smesh.nbEdges() == 12 );
        REQUIRE( smesh.nbFaces() == 8 );
      }
      THEN( "The surface mesh has the topology of a sphere" ) {
        REQUIRE( smesh.Euler() == 2 );
        REQUIRE( smesh.computeManifoldBoundaryEdges().size() == 0 );
        REQUIRE( smesh.computeNonManifoldEdges().size() == 0 );
      }
    }
    WHEN( "Computing the boundary of its convex hull as a lattice PolygonalSurface" ){
      LatticePolySurf lpsurf;
      bool ok = Helper::computeConvexHullBoundary( lpsurf, V, false );
      CAPTURE( lpsurf );
      THEN( "The polygonal surface is valid and has 6 vertices, 12 edges and 8 faces" ) {
        REQUIRE( ok );
        REQUIRE( lpsurf.nbVertices() == 6 );
        REQUIRE( lpsurf.nbEdges() == 12 );
        REQUIRE( lpsurf.nbFaces() == 8 );
        REQUIRE( lpsurf.nbArcs() == 24 );
      }
      THEN( "The polygonal surface has the topology of a sphere and no boundary" ) {
        REQUIRE( lpsurf.Euler() == 2 );
        REQUIRE( lpsurf.allBoundaryArcs().size() == 0 );
        REQUIRE( lpsurf.allBoundaryVertices().size() == 0 );
      }
    }
    WHEN( "Computing its convex hull as a ConvexCellComplex" ){
      CvxCellComplex complex;
      bool ok = Helper::computeConvexHullCellComplex( complex, V, false );
      CAPTURE( complex );
      THEN( "The convex cell complex is valid and has 6 vertices, 8 faces and 1 finite cell" ) {
        REQUIRE( ok );
        REQUIRE( complex.nbVertices() == 6 );
        REQUIRE( complex.nbFaces() == 8 );
        REQUIRE( complex.nbCells() == 1 );
      }
    }
    WHEN( "Computing the vertices of its convex hull" ){
      const auto X = Helper::computeConvexHullVertices( V, false );
      CAPTURE( X );
      THEN( "The polytope has 6 vertices" )  {
        REQUIRE( X.size() == 6 );
      }
    }
  }
  GIVEN( "Given a cube with an additional outside vertex " ) {
    std::vector<Point> V
      = { Point(-10,-10,-10), Point(10,-10,-10), Point(-10,10,-10), Point(10,10,-10),
      Point(-10,-10,10), Point(10,-10,10), Point(-10,10,10), Point(10,10,10),
      Point(0,0,18) };
    WHEN( "Computing its Delaunay cell complex" ){
      CvxCellComplex complex;
      bool ok = Helper::computeDelaunayCellComplex( complex, V, false );
      CAPTURE( complex );
      THEN( "The complex has 2 cells, 10 faces, 9 vertices" ) {
        REQUIRE( ok );
        REQUIRE( complex.nbCells() == 2 );
        REQUIRE( complex.nbFaces() == 10 );
        REQUIRE( complex.nbVertices() == 9 );
      }
      THEN( "The faces of cells are finite" ) {
        bool ok_finite = true;
        for ( CvxCellComplex::Size c = 0; c < complex.nbCells(); ++c ) {
          const auto faces = complex.cellFaces( c );
          for ( auto f : faces )
            ok_finite = ok_finite && ! complex.isInfinite( complex.faceCell( f ) );
        }
        REQUIRE( ok_finite );
      }
      THEN( "The opposite of faces of cells are infinite except two" ) {
        int  nb_finite   = 0;
        for ( CvxCellComplex::Size c = 0; c < complex.nbCells(); ++c ) {
          const auto faces = complex.cellFaces( c );
          for ( auto f : faces ) {
            const auto opp_f = complex.opposite( f );
            nb_finite += complex.isInfinite( complex.faceCell( opp_f ) ) ? 0 : 1;
          }
        }
        REQUIRE( nb_finite == 2 );
      }
    }
    WHEN( "Computing the vertices of its convex hull" ){
      const auto X = Helper::computeConvexHullVertices( V, false );
      CAPTURE( X );
      THEN( "The polytope has 9 vertices" )  {
        REQUIRE( X.size() == 9 );
      }
    }
  }
  GIVEN( "Given a degenerated 1d polytope { (0,0,1), (3,-1,2), (9,-3,4), (-6,2,-1) } " ) {
    std::vector<Point> V
      = { Point(0,0,1), Point(3,-1,2), Point(9,-3,4), Point(-6,2,-1) };
    WHEN( "Computing its lattice polytope" ){
      const auto P = Helper::computeLatticePolytope( V, false, true );
      CAPTURE( P );
      THEN( "The polytope is valid and has 6 non trivial facets" ) {
        REQUIRE( P.nbHalfSpaces() - 6 == 6 );
      }
      THEN( "The polytope contains 6 points" ) {
        REQUIRE( P.count() == 6 );
      }
      THEN( "The polytope contains no interior points" ) {
        REQUIRE( P.countInterior() == 0 );
      }
    }
    WHEN( "Computing the vertices of its convex hull" ){
      auto X = Helper::computeConvexHullVertices( V, false );
      std::sort( X.begin(), X.end() );
      CAPTURE( X );
      THEN( "The polytope is a segment defined by two points" ) {
        REQUIRE( X.size() == 2 );
        REQUIRE( X[ 0 ] == Point(-6, 2,-1) );
        REQUIRE( X[ 1 ] == Point( 9,-3, 4) );
      }
    }
  }
  GIVEN( "Given a degenerated 1d simplex { (1,0,-1), Point(4,-1,-2), Point(10,-3,-4) } " ) {
    std::vector<Point> V
      = { Point(1,0,-1), Point(4,-1,-2), Point(10,-3,-4) };
    WHEN( "Computing its lattice polytope" ){
      const auto P = Helper::computeLatticePolytope( V, false, true );
      CAPTURE( P );
      THEN( "The polytope is valid and has 6 non trivial facets" ) {
        REQUIRE( P.nbHalfSpaces() - 6 == 6 );
      }
      THEN( "The polytope contains 4 points" ) {
        REQUIRE( P.count() == 4 );
      }
      THEN( "The polytope contains no interior points" ) {
        REQUIRE( P.countInterior() == 0 );
      }
    }
    WHEN( "Computing the vertices of its convex hull" ){
      auto X = Helper::computeConvexHullVertices( V, false );
      std::sort( X.begin(), X.end() );
      CAPTURE( X );
      THEN( "The polytope is a segment defined by two points" ) {
        REQUIRE( X.size() == 2 );
        REQUIRE( X[ 0 ] == Point( 1, 0,-1) );
        REQUIRE( X[ 1 ] == Point(10,-3,-4) );
      }
    }
  }
  GIVEN( "Given a degenerated 2d polytope { (2,1,0), (1,0,1), (1,2,1), (0,1,2), (0,3,2) } " ) {
    std::vector<Point> V
      = { Point(2,1,0), Point(1,0,1), Point(1,2,1), Point(0,1,2), Point(0,3,2) };
    WHEN( "Computing its lattice polytope" ){
      const auto P = Helper::computeLatticePolytope( V, false, false );
      CAPTURE( P );
      THEN( "The constraints describe the hull in its ambient space" ) {
        REQUIRE( P.isValid() );
        for ( const auto& p : V ) CHECK( P.isInside( p ) );
        CHECK( P.isInside( Point( 1, 1, 1 ) ) );
        // Both points are in the bounding box. Only the second is in the plane.
        CHECK_FALSE( P.isInside( Point( 1, 1, 0 ) ) );
        CHECK_FALSE( P.isInside( Point( 2, 2, 0 ) ) );
      }
      THEN( "The polytope contains 7 points" ) {
        REQUIRE( P.count() == 7 );
      }
      THEN( "The polytope contains no interior points" ) {
        REQUIRE( P.countInterior() == 0 );
      }
    }
    WHEN( "Computing the vertices of its convex hull" ){
      auto X = Helper::computeConvexHullVertices( V, false );
      std::sort( X.begin(), X.end() );
      CAPTURE( X );
      THEN( "The polytope is a quad" ) {
        REQUIRE( X.size() == 4 );
        REQUIRE( X[ 0 ] == Point( 0, 1, 2) );
        REQUIRE( X[ 1 ] == Point( 0, 3, 2) );
        REQUIRE( X[ 2 ] == Point( 1, 0, 1) );
        REQUIRE( X[ 3 ] == Point( 2, 1, 0) );
      }
    }
  }
  GIVEN( "Given a degenerated 2d polytope { (2,1,0), (1,0,1), (1,5,1), (0,3,2) } " ) {
    std::vector<Point> V
      = { Point(2,1,0), Point(1,0,1), Point(1,5,1), Point(0,3,2) };
    WHEN( "Computing its lattice polytope" ){
      const auto P = Helper::computeLatticePolytope( V, false, false );
      CAPTURE( P );
      THEN( "The constraints describe the hull in its ambient space" ) {
        REQUIRE( P.isValid() );
        for ( const auto& p : V ) CHECK( P.isInside( p ) );
        CHECK( P.isInside( Point( 1, 1, 1 ) ) );
        // Both points are in the bounding box. Only the second is in the plane.
        CHECK_FALSE( P.isInside( Point( 1, 1, 0 ) ) );
        CHECK_FALSE( P.isInside( Point( 2, 2, 0 ) ) );
      }
      THEN( "The polytope contains 8 points" ) {
        REQUIRE( P.count() == 8 );
      }
      THEN( "The polytope contains no interior points" ) {
        REQUIRE( P.countInterior() == 0 );
      }
    }
    WHEN( "Computing the vertices of its convex hull" ){
      auto X = Helper::computeConvexHullVertices( V, false );
      std::sort( X.begin(), X.end() );
      CAPTURE( X );
      THEN( "The polytope is a quad" ) {
        REQUIRE( X.size() == 4 );
        REQUIRE( X[ 0 ] == Point( 0, 3, 2) );
        REQUIRE( X[ 1 ] == Point( 1, 0, 1) );
        REQUIRE( X[ 2 ] == Point( 1, 5, 1) );
        REQUIRE( X[ 3 ] == Point( 2, 1, 0) );
      }
    }
  }
}


///////////////////////////////////////////////////////////////////////////////
// Functions for testing class ConvexityHelper in 3D.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "ConvexityHelper< 3 > triangle tests",
          "[convexity_helper][triangle][3d]" )
{
  typedef ConvexityHelper< 3 >    Helper;
  typedef Helper::Point           Point;
  typedef Helper::Vector          Vector;
  GIVEN( "Given non degenerated triplets of points" ) {
    Helper::LatticePolytope P;
    Helper::LatticePolytope T;
    Point a, b, c;
    Vector n;
    int nb_total = 0;
    int nb_ok    = 0;
    int nbi_ok   = 0;
    int nb_P = 0, nb_T = 0, nbi_P = 0, nbi_T = 0;
    for ( int i = 0; i < 20; i++ )
      {
	do {
	  a = Point( rand() % 10, rand() % 10, rand() % 10 );
	  b = Point( rand() % 10, rand() % 10, rand() % 10 );
	  c = Point( rand() % 10, rand() % 10, rand() % 10 );
	  n = (b-a).crossProduct(c-a);
	} while ( n == Vector::zero );
	std::vector<Point> V = { a, b, c };
	P = Helper::computeLatticePolytope( V, false, false );
	T = Helper::computeTriangle( a, b, c );
	nb_P  = P.count();
	nb_T  = T.count();
	nbi_P = P.countInterior();
	nbi_T = T.countInterior();
	nb_total += 1;
	nb_ok    += ( nb_P == nb_T ) ? 1 : 0;
	nbi_ok   += ( nbi_P == 0 && nbi_T == 0 ) ? 1 : 0;
	if ( ( nb_ok != nb_total ) || ( nbi_ok != nb_total ) ) break;
      }
    CAPTURE( a ); CAPTURE( b ); CAPTURE( c ); CAPTURE( n );
    CAPTURE( P ); CAPTURE( T );
    CAPTURE( nb_P ); CAPTURE( nb_T ); CAPTURE( nbi_P ); CAPTURE( nbi_T );
    WHEN( "Computing their tightiest polytope or triangle" ) {
      THEN( "They have the same number of inside points" ) {
	REQUIRE( nb_ok == nb_total );
      }
      THEN( "They do not have interior points" ) {
        REQUIRE( nbi_ok == nb_total );
      }
    }
  }

  GIVEN( "Given non degenerated triplets of points" ) {
    typedef Helper::LatticePolytope::UnitSegment UnitSegment;
    Helper::LatticePolytope P;
    Helper::LatticePolytope T;
    Point a, b, c;
    Vector n;
    int nb_total = 0;
    int nb_ok    = 0;
    int nbi_ok   = 0;
    int nb_P = 0, nb_T = 0, nbi_P = 0, nbi_T = 0;
    for ( int i = 0; i < 20; i++ )
      {
	do {
	  a = Point( rand() % 10, rand() % 10, rand() % 10 );
	  b = Point( rand() % 10, rand() % 10, rand() % 10 );
	  c = Point( rand() % 10, rand() % 10, rand() % 10 );
	  n = (b-a).crossProduct(c-a);
	} while ( n == Vector::zero );
	std::vector<Point> V = { a, b, c };
	P  = Helper::computeLatticePolytope( V, false, true );
	T  = Helper::computeTriangle( a, b, c, true );
	for ( Dimension k = 0; k < 3; k++ )
	  {
	    P += UnitSegment( k );
	    T += UnitSegment( k );
	  }
	nb_P  = P.count();
	nb_T  = T.count();
	nbi_P = P.countInterior();
	nbi_T = T.countInterior();
	nb_total += 1;
	nb_ok    += ( nb_P  == nb_T  ) ? 1 : 0;
	nbi_ok   += ( nbi_P == nbi_T ) ? 1 : 0;
	if ( ( nb_ok != nb_total ) || ( nbi_ok != nb_total ) ) break;
      }
    CAPTURE( a ); CAPTURE( b ); CAPTURE( c ); CAPTURE( n );
    CAPTURE( P ); CAPTURE( T );
    CAPTURE( nb_P ); CAPTURE( nb_T ); CAPTURE( nbi_P ); CAPTURE( nbi_T );
    WHEN( "Computing their tightiest polytope or triangle, dilated by a cube" ) {
      THEN( "They have the same number of inside points" ) {
	REQUIRE( nb_ok == nb_total );
      }
      THEN( "They have the same number of interior points" ) {
        REQUIRE( nbi_ok == nb_total );
      }
    }
  }
}


SCENARIO( "ConvexityHelper< 3 > degenerated triangle tests",
          "[convexity_helper][triangle][degenerate][3d]" )
{
  typedef ConvexityHelper< 3 >    Helper;
  typedef Helper::Point           Point;
  typedef Helper::Vector          Vector;
  GIVEN( "Given degenerated triplets of points" ) {
    Helper::LatticePolytope P;
    Helper::LatticePolytope T;
    Point a, b, c;
    Vector n;
    int nb_total = 0;
    int nb_ok    = 0;
    int nbi_ok   = 0;
    int nb_P = 0, nb_T = 0, nbi_P = 0, nbi_T = 0;
    for ( int i = 0; i < 20; i++ )
      {
	do {
	  a = Point( rand() % 10, rand() % 10, rand() % 10 );
	  b = Point( rand() % 10, rand() % 10, rand() % 10 );
	  c = Point( rand() % 10, rand() % 10, rand() % 10 );
	  n = (b-a).crossProduct(c-a);
	} while ( n != Vector::zero );
	std::vector<Point> V = { a, b, c };
	P = Helper::computeLatticePolytope( V, true, false );
	T = Helper::computeTriangle( a, b, c );
	nb_P  = P.count();
	nb_T  = T.count();
	nbi_P = P.countInterior();
	nbi_T = T.countInterior();
	nb_total += 1;
	nb_ok    += ( nb_P == nb_T ) ? 1 : 0;
	nbi_ok   += ( nbi_P == 0 && nbi_T == 0 ) ? 1 : 0;
	if ( ( nb_ok != nb_total ) || ( nbi_ok != nb_total ) ) break;
      }
    CAPTURE( a ); CAPTURE( b ); CAPTURE( c ); CAPTURE( n );
    CAPTURE( P ); CAPTURE( T );
    CAPTURE( nb_P ); CAPTURE( nb_T ); CAPTURE( nbi_P ); CAPTURE( nbi_T );
    WHEN( "Computing their tightiest polytope or triangle" ) {
      THEN( "They have the same number of inside points" ) {
	REQUIRE( nb_ok == nb_total );
      }
      THEN( "They do not have interior points" ) {
        REQUIRE( nbi_ok == nb_total );
      }
    }
  }

  GIVEN( "Given degenerated triplets of points" ) {
    typedef Helper::LatticePolytope::UnitSegment UnitSegment;
    Helper::LatticePolytope P;
    Helper::LatticePolytope T;
    Point a, b, c;
    Vector n;
    int nb_total = 0;
    int nb_ok    = 0;
    int nbi_ok   = 0;
    int nb_P = 0, nb_T = 0, nbi_P = 0, nbi_T = 0;
    for ( int i = 0; i < 20; i++ )
      {
	do {
	  a = Point( rand() % 10, rand() % 10, rand() % 10 );
	  b = Point( rand() % 10, rand() % 10, rand() % 10 );
	  c = Point( rand() % 10, rand() % 10, rand() % 10 );
	  n = (b-a).crossProduct(c-a);
	} while ( n != Vector::zero );
	std::vector<Point> V = { a, b, c };
	P  = Helper::computeLatticePolytope( V, true, true );
	T  = Helper::computeTriangle( a, b, c, true );
	for ( Dimension k = 0; k < 3; k++ )
	  {
	    P += UnitSegment( k );
	    T += UnitSegment( k );
	  }
	nb_P  = P.count();
	nb_T  = T.count();
	nbi_P = P.countInterior();
	nbi_T = T.countInterior();
	nb_total += 1;
	nb_ok    += ( nb_P  == nb_T  ) ? 1 : 0;
	nbi_ok   += ( nbi_P == nbi_T ) ? 1 : 0;
	if ( ( nb_ok != nb_total ) || ( nbi_ok != nb_total ) ) break;
      }
    CAPTURE( a ); CAPTURE( b ); CAPTURE( c ); CAPTURE( n );
    CAPTURE( P ); CAPTURE( T );
    CAPTURE( nb_P ); CAPTURE( nb_T ); CAPTURE( nbi_P ); CAPTURE( nbi_T );
    WHEN( "Computing their tightiest polytope or triangle, dilated by a cube" ) {
      THEN( "They have the same number of inside points" ) {
	REQUIRE( nb_ok == nb_total );
      }
      THEN( "They have the same number of interior points" ) {
        REQUIRE( nbi_ok == nb_total );
      }
    }
  }
}


SCENARIO( "ConvexityHelper< 3 > open segment tests",
          "[convexity_helper][open segment][3d]" )
{
  typedef ConvexityHelper< 3 >    Helper;
  typedef Helper::Point           Point;
// typedef Helper::Vector          Vector;
  typedef Helper::LatticePolytope::UnitSegment UnitSegment;

  auto nb_open_segment_smaller_than_segment = 0;
  auto nb_dilated_open_segment_smaller_than_dilated_segment = 0;
  auto nb_dilated_open_segment_greater_than_interior_dilated_segment = 0;
  const int N = 100;
  const int K = 10;
  for ( auto n = 0; n < N; n++ )
    {
      Point a( rand() % K, rand() % K, rand() % K );
      Point b( rand() % K, rand() % K, rand() % K );
      if ( a == b ) b[ rand() % 3 ] += 1;
      Helper::LatticePolytope CS = Helper::computeSegment( a, b );
      Helper::LatticePolytope OS = Helper::computeOpenSegment( a, b );
      {
	CAPTURE( CS );
	CAPTURE( OS );
	auto cs_in = CS.count();
	auto os_in = OS.count();
	REQUIRE( os_in < cs_in );
	nb_open_segment_smaller_than_segment += ( os_in < cs_in ) ? 1 : 0;
      }
      for ( Dimension k = 0; k < 3; k++ )
	{
	  CS += UnitSegment( k );
	  OS += UnitSegment( k );
	}
      {
	CAPTURE( CS );
	CAPTURE( OS );
	auto cs_in  = CS.count();
	auto cs_int = CS.countInterior();
	auto os_in  = OS.count();
	REQUIRE( os_in  < cs_in );
	REQUIRE( cs_int <= os_in );
	nb_dilated_open_segment_smaller_than_dilated_segment
	  += ( os_in < cs_in ) ? 1 : 0;
	nb_dilated_open_segment_greater_than_interior_dilated_segment
	  += ( cs_int <= os_in ) ? 1 : 0;
      }
    }
  WHEN( "Computing open segments" ) {
      THEN( "They contain less lattice points than closed segments" ) {
	REQUIRE( nb_open_segment_smaller_than_segment == N );
      }
      THEN( "When dilated, they contain less lattice points than dilated closed segments" ) {
	REQUIRE( nb_dilated_open_segment_smaller_than_dilated_segment == N );
      }
      THEN( "When dilated, they contain more lattice points than the interior of dilated closed segments" ) {
	REQUIRE( nb_dilated_open_segment_greater_than_interior_dilated_segment == N );
      }
  }
}


SCENARIO( "ConvexityHelper< 3 > open triangle tests",
          "[convexity_helper][open triangle][3d]" )
{
  typedef ConvexityHelper< 3 >    Helper;
  typedef Helper::Point           Point;
//  typedef Helper::Vector          Vector;
  typedef Helper::LatticePolytope::UnitSegment UnitSegment;

  auto nb_open_triangle_smaller_than_triangle = 0;
  auto nb_dilated_open_triangle_smaller_than_dilated_triangle = 0;
  auto nb_dilated_open_triangle_greater_than_interior_dilated_triangle = 0;
  const int N = 100;
  const int K = 10;
  for ( auto n = 0; n < N; n++ )
    {
      Point a, b, c;
      Dimension d = 0;
      do {
        a = Point( rand() % K, rand() % K, rand() % K );
        b = Point( rand() % K, rand() % K, rand() % K );
        c = Point( rand() % K, rand() % K, rand() % K );
        std::vector< Point > X = { a, b, c };
        d = AffineGeometry<Point>::affineDimension( X );
      } while ( d != 2 );
      CAPTURE( a, b, c );
      Helper::LatticePolytope CS = Helper::computeTriangle( a, b, c, true );
      Helper::LatticePolytope OS = Helper::computeOpenTriangle( a, b, c, true );
      {
	CAPTURE( CS );
	CAPTURE( OS );
	auto cs_in = CS.count();
	auto os_in = OS.count();
	REQUIRE( os_in < cs_in );
	nb_open_triangle_smaller_than_triangle += ( os_in < cs_in ) ? 1 : 0;
      }
      for ( Dimension k = 0; k < 3; k++ )
	{
	  CS += UnitSegment( k );
	  OS += UnitSegment( k );
	}
      {
	CAPTURE( CS );
	CAPTURE( OS );
	auto cs_in  = CS.count();
	auto cs_int = CS.countInterior();
	auto os_in  = OS.count();
	REQUIRE( os_in  < cs_in );
	REQUIRE( cs_int <= os_in );
	nb_dilated_open_triangle_smaller_than_dilated_triangle
	  += ( os_in < cs_in ) ? 1 : 0;
	nb_dilated_open_triangle_greater_than_interior_dilated_triangle
	  += ( cs_int <= os_in ) ? 1 : 0;
      }
    }
  WHEN( "Computing open triangles" ) {
      THEN( "They contain less lattice points than closed triangles" ) {
	REQUIRE( nb_open_triangle_smaller_than_triangle == N );
      }
      THEN( "When dilated, they contain less lattice points than dilated closed triangles" ) {
	REQUIRE( nb_dilated_open_triangle_smaller_than_dilated_triangle == N );
      }
      THEN( "When dilated, they contain more lattice points than the interior of dilated closed triangles" ) {
	REQUIRE( nb_dilated_open_triangle_greater_than_interior_dilated_triangle == N );
      }
  }
}

SCENARIO( "ConvexityHelper< 3 > open triangle unit tests",
          "[convexity_helper][open triangle][3d]" )
{
  typedef ConvexityHelper< 3 >    Helper;
  typedef Helper::Point           Point;
// typedef Helper::Vector          Vector;
  typedef Helper::LatticePolytope::UnitSegment UnitSegment;

  Point a( 0, 0, 0 );
  Point b( 2, 1, 1 );
  Point c( 2, 2, 1 );
  CAPTURE( a, b, c );
  Helper::LatticePolytope CS = Helper::computeTriangle( a, b, c, true );
  Helper::LatticePolytope OS = Helper::computeOpenTriangle( a, b, c, true );
  for ( Dimension k = 0; k < 3; k++ )
    {
      CS += UnitSegment( k );
      OS += UnitSegment( k );
    }
  std::vector< Point > PCS, POS;
  CS.getPoints( PCS );
  OS.getPoints( POS );
  CAPTURE( PCS, POS );
  REQUIRE( PCS.size() == 21 );
  REQUIRE( POS.size() == 3 );
}

TEST_CASE( "ConvexityHelper extracts planar hull vertices in dimension four",
           "[convexity_helper][degenerate][4d]" )
{
  using Helper = DGtal::ConvexityHelper<4>;
  using Point = Helper::Point;
  const Point o{ 4, -3, 5, 7 };
  const Point u{ 2, 1, 0, 0 };
  const Point v{ 0, 1, 2, 0 };
  std::vector<Point> input{ o + v, o, o + Point{ 1, 1, 1, 0 }, o + u, o + v };
  const auto original = input;
  std::vector<Point> expected{ o, o + u, o + v };
  std::sort( expected.begin(), expected.end() );
  auto vertices = Helper::computeConvexHullVertices( input );
  std::sort( vertices.begin(), vertices.end() );
  CHECK( vertices == expected );
  CHECK( input == original );
  std::vector<Point> empty;
  CHECK( Helper::computeConvexHullVertices( empty ).empty() );
}

TEST_CASE( "ConvexityHelper extracts a hull from interval sets with gaps",
           "[convexity_helper][lattice_set]" )
{
  using Helper = DGtal::ConvexityHelper<2>;
  using Point = Helper::Point;
  using LatticeSet = DGtal::LatticeSetByIntervals<Helper::Space>;
  const std::vector<Point> samples{
    Point( 0, 0 ), Point( 1, 0 ), Point( 4, 0 ),
    Point( 0, 2 ), Point( 4, 2 ), Point( 4, 2 ) };
  const LatticeSet packed( samples.begin(), samples.end(), 0 );
  REQUIRE( packed.size() == 5 );
  REQUIRE( packed.extremaAlongAxis().size() == 4 );
  auto vertices = Helper::computeConvexHullVertices( packed );
  auto reference = Helper::computeConvexHullVertices( samples );
  std::sort( vertices.begin(), vertices.end() );
  std::sort( reference.begin(), reference.end() );
  REQUIRE( vertices.size() == 4 );
  CHECK( vertices == reference );

  const auto polytope = Helper::computeLatticePolytope( packed, true );
  REQUIRE( polytope.isValid() );
  CHECK( polytope.canBeSummed() );
  CHECK( polytope.count() == 15 );
  CHECK( polytope.isInside( Point( 2, 0 ) ) );
  CHECK_FALSE( packed.count( Point( 2, 0 ) ) );
  const auto explicitPolytope = Helper::computeLatticePolytope( samples, true, true );
  CHECK( polytope.count() == explicitPolytope.count() );

  const LatticeSet line{ Point( 0, 0 ), Point( 4, 0 ) };
  CHECK( Helper::computeConvexHullVertices( line ).size() == 2 );
  CHECK( Helper::computeLatticePolytope( line ).count() == 5 );
  CHECK( Helper::computeConvexHullVertices( LatticeSet{} ).empty() );
  CHECK_FALSE( Helper::computeLatticePolytope( LatticeSet{} ).isValid() );
}

TEST_CASE( "Integer planar slice hulls handle degeneracies and wide coordinates",
           "[convexity][slice_hull]" )
{
  using Helper = DGtal::ConvexityHelper<3, DGtal::int64_t, DGtal::BigInteger>;
  using Point = Helper::Point;
  using Points = Helper::PointRange;
  const auto lo = std::numeric_limits<DGtal::int64_t>::min();
  const auto hi = std::numeric_limits<DGtal::int64_t>::max();
  const Points rectangle{ Point(lo, 7, lo), Point(hi, 7, lo),
                          Point(hi, 7, hi), Point(lo, 7, hi) };
  auto input = rectangle;
  input.insert( input.end(), { Point(0, 7, 0), rectangle[2], Point(lo, 7, 0) } );
  REQUIRE( Helper::computeConvexHull2D( input, 0, 2 ) == rectangle );
  REQUIRE( Helper::computeConvexHull2D( {}, 0, 2 ).empty() );
  const Points singleton{ rectangle.front() };
  REQUIRE( Helper::computeConvexHull2D( singleton, 0, 2 ) == singleton );
  const Points endpoints{ rectangle.front(), rectangle[1] };
  REQUIRE( Helper::computeConvexHull2D(
             { rectangle[1], Point(0, 7, lo), rectangle.front(), rectangle[1] },
             0, 2 ) == endpoints );
  REQUIRE_THROWS_AS( Helper::computeConvexHull2D( input, 0, 0 ), std::invalid_argument );
  input.emplace_back( 0, 8, 0 );
  REQUIRE_THROWS_AS( Helper::computeConvexHull2D( input, 0, 2 ), std::invalid_argument );
}

template <int Dim>
void checkSliceReduction()
{
  using Helper = DGtal::ConvexityHelper<Dim, int, DGtal::int64_t>;
  using Space = typename Helper::Space;
  using Point = typename Helper::Point;
  using Points = typename Helper::PointRange;
  const auto sorted = []( Points points )
    {
      std::sort( points.begin(), points.end() );
      return points;
    };
  std::mt19937 rng( 713 + Dim );
  std::uniform_int_distribution<int> coordinate( -6, 6 );
  for ( bool fullDimensional : { false, true } )
    {
      Points input;
      for ( int i = 0; i < 100; ++i )
        {
          Point p;
          for ( DGtal::Dimension k = 0; k < Dim; ++k )
            p[k] = !fullDimensional && k >= 2 ? p[0] + 2*p[1] : coordinate( rng );
          input.push_back( p );
        }
      input.push_back( input.front() );
      const auto expected = sorted( Helper::computeConvexHullVertices( input ) );
      REQUIRE_FALSE( expected.empty() );
      DGtal::UnorderedSetByBlock<Point, DGtal::Splitter<Point, DGtal::uint64_t>> blocks;
      blocks.insert( input.begin(), input.end() );
      REQUIRE( sorted( Helper::computeConvexHullVerticesBySlices( blocks ) ) == expected );
      for ( DGtal::Dimension transverse = 1; transverse < Dim; ++transverse )
        {
          REQUIRE( sorted( Helper::convexHullSliceCandidates( blocks, transverse ) )
                   == sorted( Helper::convexHullSliceCandidates( input, transverse, 0 ) ) );
          REQUIRE( sorted( Helper::computeConvexHullVerticesBySlices( blocks, transverse ) )
                   == expected );
        }
      for ( DGtal::Dimension packing = 0; packing < Dim; ++packing )
        {
          const DGtal::LatticeSetByIntervals<Space> packed( input.begin(), input.end(), packing );
          REQUIRE( sorted( Helper::computeConvexHullVerticesBySlices( packed ) ) == expected );
          for ( DGtal::Dimension transverse = 0; transverse < Dim; ++transverse )
            if ( transverse != packing )
              {
                auto fromPoints = Helper::convexHullSliceCandidates( input, transverse, packing );
                auto fromRows = Helper::convexHullSliceCandidates( packed, transverse );
                REQUIRE( sorted( fromPoints ) == sorted( fromRows ) );
                REQUIRE( sorted( Helper::computeConvexHullVerticesBySlices(
                                   input, transverse, packing ) ) == expected );
              }
        }
    }
}

TEST_CASE( "Parallel slice reduction preserves ambient hull vertices",
           "[convexity][slice_hull]" )
{
  checkSliceReduction<2>();
  checkSliceReduction<3>();
  checkSliceReduction<4>();
}


TEST_CASE( "Block slice reduction handles gapped and adjacent 32-bit words",
           "[convexity][slice_hull]" )
{
  using Helper = DGtal::ConvexityHelper<2, int, DGtal::int64_t>;
  using Point = Helper::Point;
  using Points = Helper::PointRange;
  DGtal::UnorderedSetByBlock<Point> blocks;
  REQUIRE( Helper::computeConvexHullVerticesBySlices( blocks ).empty() );
  const Points points{ Point(-32, 0), Point(-25, 0), Point(-1, 0),
                       Point(0, 0), Point(5, 0), Point(31, 0), Point(32, 0),
                       Point(55, 1) };
  blocks.insert( points.begin(), points.end() );
  auto extrema = blocks.blockBitExtrema();
  std::sort( extrema.begin(), extrema.end() );
  const Points expected{ Point(-32, 0), Point(-1, 0), Point(0, 0),
                         Point(31, 0), Point(32, 0), Point(55, 1) };
  REQUIRE( extrema == expected );
  REQUIRE( Helper::computeConvexHullVerticesBySlices( blocks, 1 )
           == Helper::computeConvexHull2D( points, 1, 0 ) );
  REQUIRE_THROWS_AS( Helper::convexHullSliceCandidates( blocks, 0 ),
                     std::invalid_argument );
}

namespace {
template<unsigned D> void checkSmallHulls()
{
  using H = DGtal::ConvexityHelper<D,int,DGtal::int64_t>;
  using P = typename H::Point;
  P a=P::zero, b=a, c=a;
  b[D-1]=4;
  CHECK(H::computeSegment(a,b).count()==5);
  CHECK(H::computeOpenSegment(a,b).count()==3);
  CHECK(H::computeTriangle(b,a,b).count()==5);
  CHECK(H::computeTriangle(a,a,a).count()==1);
  CHECK_FALSE(H::computeOpenTriangle(b,a,b).isValid());
  CHECK_FALSE(H::computeOpenSegment(a,a).isValid());
  if constexpr(D>=2)
    {
      c[D-2]=4;
      if constexpr(D>=4) b[1]=c[1]=-4;
      P p=a;
      p[D-1]=p[D-2]=1;
      if constexpr(D>=4) p[1]=-2;
      for(bool full : {false,true})
        {
          auto closed=H::computeTriangle(a,b,c,full);
          auto open=H::computeOpenTriangle(a,b,c,full);
          CHECK(closed.count()==15);
          CHECK(open.count()==3);
          CHECK(open.isInside(p));
          CHECK_FALSE(open.isInside(a));
          CHECK_FALSE(open.isInside(p+p));
          CHECK(closed.isInside(p+p));
          if constexpr(D>=3) { P q=p; ++q[0]; CHECK_FALSE(closed.isInside(q)); }
        }
    }
}
}
TEST_CASE("Small hulls include affine equations and respect strict bounds","[smallHull]")
{
  checkSmallHulls<2>();
  checkSmallHulls<3>();
  checkSmallHulls<4>();
  checkSmallHulls<5>();
}

TEST_CASE("Coordinate sums preserve projected triangle bounds","[smallHull]")
{
  using H=DGtal::ConvexityHelper<3,int,DGtal::int64_t>;
  using P=H::Point;
  using Poly=H::LatticePolytope;
  const P a(0,0,0), b(4,0,4), c(0,4,4);
  for(unsigned k=0;k<3;++k)
    {
      auto t=H::computeTriangle(a,b,c,true);
      auto u=H::computeOpenTriangle(a,b,c,true);
      auto v=t;
      t+=Poly::UnitSegment(k);
      u+=Poly::UnitSegment(k);
      v+=Poly::StrictUnitSegment(k);
      // The primitive plane normal has coefficient +/-1 on each axis.
      // Only the two translated end triangles can contain lattice points.
      CHECK(t.count()==30);
      CHECK(u.count()==6);
      CHECK(v.count()==0);
    }
}
