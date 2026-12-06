#include "DGtal/kernel/LatticeSetByIntervals.h"
#include "DGtal/geometry/volumes/ConvexityHelper.h"
#include <stdexcept>

using Helper = DGtal::ConvexityHelper<2,int,std::int64_t>;
using Points = Helper::PointRange;
using Polytope = Helper::LatticePolytope;
using Lines = DGtal::LatticeSetByIntervals<DGtal::SpaceND<2,int>>;

void checkMembership( const Polytope& polytope, const Points& points )
{
  const auto hull = Helper::computeConvexHull2D( points, 0, 1 );
  for ( int x = -5; x <= 12; ++x )
    for ( int y = -5; y <= 8; ++y )
      {
        Points extended = points;
        extended.emplace_back( x, y );
        const bool inside = Helper::computeConvexHull2D( extended, 0, 1 ) == hull;
        if ( polytope.isInside( Helper::Point(x,y) ) != inside )
          throw std::runtime_error( "Incorrect planar half-space representation" );
      }
}

int main()
{
  const std::vector<Points> cases = {
    {}, {{1,2},{1,2}}, {{1,2},{3,4},{5,6}}, {{0,0},{3,0}},
    {{0,0},{0,3},{3,3},{3,0}}, {{0,0},{9,1},{1,1},{1,0},{0,0}},
    {{-3,0},{0,-2},{4,0},{1,5},{0,0}}
  };
  for ( const auto& points : cases )
    {
      if ( Helper::computeConvexHullVertices(points) != Helper::computeConvexHull2D(points,0,1) )
        throw std::runtime_error( "Incorrect planar cycle" );
      for ( bool sum : {false,true} )
        {
          std::vector<Polytope> results;
          results.push_back( Helper::computeLatticePolytope(points,true,sum) );
          for ( unsigned axis : {0u,1u} )
            {
              Lines lines( points.begin(), points.end(), axis );
              if ( Helper::computeConvexHullVertices(lines) != Helper::computeConvexHullVertices(points) )
                throw std::runtime_error( "Inconsistent interval cycle" );
              results.push_back( Helper::computeLatticePolytope(lines,sum) );
            }
          for ( auto& polytope : results )
            {
              if ( points.empty() )
                {
                  if ( polytope.nbHalfSpaces() != 0 ) throw std::runtime_error("Expected empty hull");
                  continue;
                }
              checkMembership( polytope, points );
              if ( !sum ) continue;
              if ( !polytope.canBeSummed() ) throw std::runtime_error("Expected summable hull");
              Points expanded = points;
              for ( auto p : points )
                {
                  ++p[0];
                  expanded.push_back(p);
                }
              polytope += Polytope::UnitSegment(0);
              checkMembership( polytope, expanded );
            }
        }
    }
}
