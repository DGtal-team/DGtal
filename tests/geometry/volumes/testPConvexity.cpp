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
 * @file testPConvexity.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University Savoie Mont Blanc, France
 *
 * @date 2024/06/21
 *
 * Functions for testing P-convexity.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include <iostream>
#include <vector>
#include <algorithm>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/kernel/domains/HyperRectDomain.h"
#include "DGtal/kernel/sets/DigitalSetBySTLSet.h"
#include "DGtal/topology/KhalimskySpaceND.h"
#include "DGtal/shapes/Shapes.h"
#include "DGtal/geometry/volumes/PConvexity.h"
#include "DGtal/geometry/volumes/DigitalConvexity.h"
#include "DGtalCatch.h"
///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;


///////////////////////////////////////////////////////////////////////////////
// Functions for testing class PConvexity.
///////////////////////////////////////////////////////////////////////////////

SCENARIO( "PConvexity< Z2 > P-convexity tests", "[p_convexity][2d]" )
{
  typedef SpaceND< 2, int >    Space;
  typedef Space::Point         Point;
  typedef PConvexity< Space >  Convexity;

  Convexity pconv;

  std::vector<Point> V1 = { Point(0,0), Point(-1,0), Point(1,0), Point(0,1) };
  REQUIRE( pconv.is0Convex( V1 ) );
  REQUIRE( pconv.isPConvex( V1 ) );
  REQUIRE( pconv.convexityMeasure( V1 ) == 1.0 );
  REQUIRE( pconv.fullConvexityMeasure( V1 ) == 1.0 );
  std::vector<Point> V2 = { Point(-1,0), Point(1,0), Point(0,1) };
  REQUIRE( ! pconv.is0Convex( V2 ) );
  REQUIRE( ! pconv.isPConvex( V2 ) );
  REQUIRE( pconv.convexityMeasure( V2 ) < 1.0 );
  REQUIRE( pconv.fullConvexityMeasure( V2 ) < 1.0 );
  std::vector<Point> V3 = { Point(0,0), Point(-1,0), Point(1,0) };
  REQUIRE( pconv.is0Convex( V3 ) );
  REQUIRE( pconv.isPConvex( V3 ) );
  REQUIRE( pconv.convexityMeasure( V3 ) == 1.0 );
  REQUIRE( pconv.fullConvexityMeasure( V3 ) == 1.0 );
  std::vector<Point> V4 = { Point(0,0), Point(-1,0), Point(1,0), Point(0,1),
    Point(0,-1) };
  REQUIRE( pconv.is0Convex( V4 ) );
  REQUIRE( pconv.isPConvex( V4 ) );
  std::vector<Point> V5 = { Point(-1,0), Point(0,0), Point(3,1) };
  REQUIRE( pconv.is0Convex( V5 ) );
  REQUIRE( ! pconv.isPConvex( V5 ) );
  REQUIRE( pconv.convexityMeasure( V5 ) == 1.0 );
  REQUIRE( pconv.fullConvexityMeasure( V5 ) < 1.0 );
}

SCENARIO( "PConvexity< Z3 > ball tests", "[p_convexity][3d]" )
{
  GIVEN( "Given a 3D digital ball of radius 5 " ) {
    typedef SpaceND<3,int>          Space;
    typedef Space::Point            Point;
    typedef PConvexity< Space >     Convexity;
    typedef HyperRectDomain< Space >         Domain;
    typedef DigitalSetBySTLSet< Domain >     DigitalSet;

    Convexity  pconv;
    Point      lo = Point::diagonal( -7 );
    Point      hi = Point::diagonal(  7 );
    Point      c  = Point::zero;
    Domain     domain( lo, hi );
    DigitalSet ball  ( domain );
    Shapes< Domain >::addNorm2Ball( ball, c, 5 );
    std::vector<Point> V( ball.begin(), ball.end() );
    bool cvx0 = pconv.is0Convex( V );
    bool fcvx = pconv.isPConvex( V );
    THEN( "It is a 0-convex and P-convex by morphological characterization" ) {
      REQUIRE( cvx0 );
      REQUIRE( fcvx );
    }
    THEN( "Then both its convexity measure and its full convexity measure is 1.0" ) {
      REQUIRE( pconv.convexityMeasure( V ) == 1.0 );
      REQUIRE( pconv.fullConvexityMeasure( V ) == 1.0 );
    }
  }
}

SCENARIO( "PConvexity< Z4 > ball tests", "[p_convexity][4d]" )
{
  GIVEN( "Given a 4D digital ball of radius 5 " ) {
    typedef SpaceND<4,int>          Space;
    typedef Space::Point            Point;
    typedef PConvexity< Space >     Convexity;
    typedef HyperRectDomain< Space >         Domain;
    typedef DigitalSetBySTLSet< Domain >     DigitalSet;

    Convexity  conv;
    Point      lo = Point::diagonal( -7 );
    Point      hi = Point::diagonal(  7 );
    Point      c  = Point::zero;
    Domain     domain( lo, hi );
    DigitalSet ball  ( domain );
    Shapes< Domain >::addNorm2Ball( ball, c, 5 );
    std::vector<Point> V( ball.begin(), ball.end() );
    bool cvx0 = conv.is0Convex( V );
    bool fcvx = conv.isPConvex( V );
    THEN( "It is a 0-convex and P-convex by morphological characterization" ) {
      REQUIRE( cvx0 );
      REQUIRE( fcvx );
    }
    THEN( "Then both its convexity measure and its full convexity measure is 1.0" ) {
      REQUIRE( conv.convexityMeasure( V ) == 1.0 );
      REQUIRE( conv.fullConvexityMeasure( V ) == 1.0 );
    }
  }
}


SCENARIO( "DigitalConvexity< Z3 > fully convex and p-convex tetrahedra", "[p_convexity][full_convexity][convex_simplices][3d]" )
{
  typedef KhalimskySpaceND<3,int>          KSpace;
  typedef KSpace::Point                    Point;
  typedef KSpace::Space                    Space;
  typedef HyperRectDomain< Space >         Domain;
  typedef DigitalConvexity< KSpace >       DConvexity;
  typedef PConvexity< Space >              PConvexity;

  Domain     domain( Point( 0, 0, 0 ), Point( 3, 3, 3 ) );
  DConvexity dconv( Point( -1, -1, -1 ), Point( 4, 4, 4 ) );
  PConvexity pconv;

  WHEN( "Computing many tetrahedra in domain (0,0,0)-(4,4,4)." ) {
    const unsigned int nb = 100;
    unsigned int nbsimplex= 0;
    unsigned int nb0      = 0;
    unsigned int nb1      = 0;
    unsigned int nb2      = 0;
    unsigned int nb3      = 0;
    unsigned int nb012_not3 = 0;
    unsigned int nbf      = 0;
    unsigned int nbfg     = 0;
    unsigned int nbffast  = 0;
    unsigned int nbp      = 0;
    unsigned int nb0123   = 0;
    for ( unsigned int i = 0; i < nb; ++i )
      {
        Point a( rand() % 5, rand() % 5, rand() % 5 );
        Point b( rand() % 5, rand() % 5, rand() % 5 );
        Point c( rand() % 5, rand() % 5, rand() % 5 );
        Point d( rand() % 5, rand() % 5, rand() % 5 );
        if ( ! dconv.isSimplexFullDimensional( { a, b, c, d } ) ) continue;
        auto tetra = dconv.makeSimplex( { a, b, c, d } );
        std::vector< Point > X;
        tetra.getPoints( X );
        bool cvx0     = dconv.isKConvex( tetra, 0 );
        bool cvx1     = dconv.isKConvex( tetra, 1 );
        bool cvx2     = dconv.isKConvex( tetra, 2 );
        bool cvx3     = dconv.isKConvex( tetra, 3 );
        bool cvxf     = dconv.isFullyConvex( tetra );
        bool cvxfg    = dconv.isFullyConvex( X, false );
        bool cvxffast = dconv.isFullyConvexFast( X );
        bool cvxp     = pconv.isPConvex( X );
        if ( cvxf != cvxfg || cvxf != cvxffast || cvxf != cvxp ) {
          std::cout << "[" << cvx0 << cvx1 << cvx2 << cvx3 << "] "
                    << "[" << cvxf << "] [" << cvxfg
                    << "] [" << cvxffast << "]"
                    << "] [" << cvxp << "]"
                    << a << b << c << d << std::endl;
        }
        nbsimplex += 1;
        nb0       += cvx0 ? 1 : 0;
        nb1       += cvx1 ? 1 : 0;
        nb2       += cvx2 ? 1 : 0;
        nb3       += cvx3 ? 1 : 0;
        nbf       += cvxf ? 1 : 0;
        nbfg      += cvxfg ? 1 : 0;
        nbffast   += cvxffast ? 1 : 0;
        nbp       += cvxp ? 1 : 0;
        nb0123    += ( cvx0 && cvx1 && cvx2 && cvx3 ) ? 1 : 0;
        nb012_not3+= ( cvx0 && cvx1 && cvx2 && ! cvx3 ) ? 1 : 0;
      }
    THEN( "All valid tetrahedra are 0-convex." ) {
      REQUIRE( nb0 == nbsimplex );
    }
    THEN( "There are less 1-convex, 2-convex and 3-convex than 0-convex." ) {
      REQUIRE( nb1 < nb0 );
      REQUIRE( nb2 < nb0 );
      REQUIRE( nb3 < nb0 );
    }
    THEN( "When the tetrahedron is 0-convex, 1-convex and 2-convex, then it is 3-convex, so fully convex and also P-convex." ) {
      REQUIRE( nb1 <= nb3 );
      REQUIRE( nb2 <= nb3 );
      REQUIRE( nb012_not3 == 0 );
      REQUIRE( nbf == nb0123 );
      REQUIRE( nbf == nbp );
    }
    THEN( "All methods for computing full convexity and P-convexity agree." ) {
      REQUIRE( nbf == nbfg );
      REQUIRE( nbf == nbffast );
      REQUIRE( nbf == nbp );
    }
  }
}

TEST_CASE("Zero convexity counts in the saturated affine lattice", "[p_convexity][rank]")
{
  using S = SpaceND<4,int>;
  using P = S::Point;
  using Points = std::vector<P>;
  using DC = DigitalConvexity<KhalimskySpaceND<4,int>>;
  for (bool safe : {false,true})
    {
      PConvexity<S> pc(safe);
      DC dc(P::diagonal(-20),P::diagonal(20),safe);
      const auto verify = [&](const Points& x, std::size_t count) {
        const bool expected = x.size()==count;
        CHECK(pc.is0Convex(x)==expected);
        CHECK(dc.is0Convex(x)==expected);
        CHECK(pc.convexityMeasure(x)==(count ? double(x.size())/count : 1.0));
        for (Dimension axis=0;axis<4;++axis)
          CHECK(dc.is0Convex(dc.toLatticeSet(x,axis))==expected);
      };
      const P o{4,-3,5,7}, u{2,1,0,0}, v{0,1,2,0}, mid{1,1,1,0};
      verify({},0);
      verify({o},1);
      verify({o,o+u},2);
      // Primitive in the ambient lattice, but its x projection has a gap.
      CHECK_FALSE(pc.isPConvex({o,o+u}));
      CHECK(pc.fullConvexityMeasure({o,o+u})<1.0);
      verify({o,o+2*u},3);
      verify({o,o+u,o+2*u},3);
      // The midpoint belongs to the saturated lattice but not to Zu+Zv.
      verify({o,o+u,o+v},4);
      verify({o,o+u,o+v,o+mid},4);
      Points box;
      for (int x=0;x<5;++x)
        for (int y=0;y<5;++y)
          for (int z=0;z<5;++z)
            box.emplace_back(x,y,z,3+x-y+z);
      verify(box,125);
      box.erase(box.begin()+62);
      verify(box,125);
    }
}

TEST_CASE("Intervals and large primitive segments avoid coordinate overflow", "[p_convexity][rank]")
{
  using S = SpaceND<1,int>;
  PConvexity<S> line;
  const int lo=std::numeric_limits<int>::lowest(), hi=std::numeric_limits<int>::max();
  std::vector<S::Point> ends(2);
  ends[0][0]=lo;
  ends[1][0]=hi;
  CHECK_FALSE(line.is0Convex(ends));
  CHECK(line.convexityMeasure(ends)==2.0/(double(hi)-double(lo)+1.0));
  PConvexity<SpaceND<3,int>> spatial;
  CHECK(spatial.is0Convex({{lo,0,0},{hi,1,0}}));
  CHECK_FALSE(spatial.is0Convex({{lo,0,0},{hi,0,0}}));
  // The translated width exceeds int. The triangle has a long base and
  // exactly one additional lattice point on the next row.
  const std::vector<SpaceND<3,int>::Point> triangle{{lo,0,1},{hi,0,1},{lo,1,1}};
  CHECK_FALSE(spatial.is0Convex(triangle));
  CHECK(spatial.convexityMeasure(triangle)==3.0/(double(hi)-double(lo)+2.0));
}

TEST_CASE("All subsets of a planar three by three grid agree with polytope counting",
          "[p_convexity][rank]")
{
  using S = SpaceND<2,int>;
  using P = S::Point;
  DigitalConvexity<KhalimskySpaceND<2,int>> dc(P(-2,-2),P(2,2));
  PConvexity<S> pc;
  for (unsigned mask=0;mask<512;++mask)
    {
      std::vector<P> x;
      for (int i=0;i<9;++i)
        if (mask & (1u<<i)) x.emplace_back(i%3-1,i/3-1);
      const auto n=x.empty() ? 0 : dc.makePolytope(x).count();
      CHECK(pc.is0Convex(x)==(n==x.size()));
      CHECK(dc.is0Convex(x)==(n==x.size()));
      CHECK(pc.convexityMeasure(x)==(n ? double(x.size())/n : 1.0));
      for (Dimension a=0;a<2;++a)
        CHECK(dc.is0Convex(dc.toLatticeSet(x,a))==(n==x.size()));
    }
}

TEST_CASE("Packed 3D rows retain holes in the cardinality test",
          "[p_convexity][rank][intervals]")
{
  using DC = DigitalConvexity<KhalimskySpaceND<3,int>>;
  using P = DC::Point;
  const DC dc(P::diagonal(-10),P::diagonal(10));
  const PConvexity<SpaceND<3,int>> pc;
  for (bool planar : {false,true})
    {
      std::vector<P> x;
      for (int i=-2;i<=2;++i)
        for (int j=-2;j<=2;++j)
          for (int k=-2;k<=2;++k)
            if (!planar || k==0) x.emplace_back(i,j,k);
      for (bool filled : {true,false})
        {
          if (!filled) x.erase(x.begin()+x.size()/2);
          CHECK(dc.is0Convex(x)==filled);
          CHECK(pc.is0Convex(x)==filled);
          for (Dimension axis=0;axis<3;++axis)
            CHECK(dc.is0Convex(dc.toLatticeSet(x,axis))==filled);
        }
    }
}
