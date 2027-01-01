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
 * @file geometry/volumes/digitalPolyhedronBuilder3D.cpp
 * @ingroup Examples
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2022/06/20
 *
 * An example file named digitalPolyhedronBuilder3D
 *
 * This file is part of the DGtal library.
 */

namespace DGtal {
/**
   This example shows how to use the fully convex envelope to build a
   digital polyhedron from an arbitrary mesh. It uses
   DigitalConvexity::envelope, DigitalConvexity::relativeEnvelope or
   DigitalConvexity::thinEnvelope depending on the selected model.

   @see \ref dgtal_envelope_sec2

   For instance, you may call it on object "spot.obj" as

\verbatim
digitalPolyhedronBuilder3D ../examples/samples/spot.obj 0.005 7 thin
\endverbatim

   The third parameter specifies whether you want to see vertices (1),
   edges (2) and faces (4), or any combination. Use 0 for counts only.
   Each selected dimension is a single named voxel grid in Polyscope.
   The last parameter selects generic (default), standard, naive or thin.
   Standard and naive use a median digital plane per face. Use a
   triangulated mesh if the rounded vertices do not lie in that plane.

<table>
<tr><td>
\image html spot-h0_005-all.jpg "Digital polyhedral model of 'spot.obj' at gridstep 0.005" width=90%
</td><td>
\image html spot-h0_005-edges.jpg "Digital polyhedral model of 'spot.obj' at gridstep 0.005 (vertices and edges only)" width=90%
</td></tr>
</table>

 \example geometry/volumes/digitalPolyhedronBuilder3D.cpp
 */
} // namespace DGtal {

///////////////////////////////////////////////////////////////////////////////
#include <iostream>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <set>
#include <string>
#include "DGtal/base/Common.h"
#include "DGtal/helpers/StdDefs.h"
#include "DGtal/io/viewers/PolyscopeViewer.h"
#include "DGtal/shapes/Shapes.h"
#include "DGtal/shapes/SurfaceMesh.h"
#include "DGtal/io/readers/SurfaceMeshReader.h"
#include "DGtal/geometry/volumes/DigitalConvexity.h"
#include "ConfigExamples.h"

///////////////////////////////////////////////////////////////////////////////

using namespace std;
using namespace DGtal;
typedef Z3i::Space          Space;
typedef Z3i::Integer        Integer;
typedef Z3i::KSpace         KSpace;
typedef Z3i::Domain         Domain;
typedef Z3i::SCell          SCell;
typedef Space::Point        Point;
typedef Space::RealPoint    RealPoint;
typedef Space::RealVector   RealVector;
typedef Space::Vector       Vector;
typedef std::vector<Point>  PointRange;

// As in standardDigitalPolyhedronBuilder3D, use a median plane through
// the digitized vertices. Skip repeated or collinear leading vertices.
struct MedianPlane
{
  using WidePoint = PointVector<3, DGtal::int64_t>;
  WidePoint normal;
  DGtal::int64_t lower, upper;

  MedianPlane( const PointRange& x, bool naive )
  {
    const WidePoint p( x.front() );
    if ( x.size() >= 2 )
      {
        const auto u = WidePoint( x[ 1 ] ) - p;
        for ( size_t i = 2; i < x.size() && normal == WidePoint::zero; ++i )
          normal = u.crossProduct( WidePoint( x[ i ] ) - p );
        // A face may collapse to a segment after rounding.
        for ( Dimension i = 0; i < 3 && normal == WidePoint::zero; ++i )
          normal = u.crossProduct( WidePoint::base( i ) );
      }
    else normal = WidePoint::base( 0 );
    const DGtal::int64_t width = naive ? normal.normInfinity() : normal.norm1();
    const auto center = normal.dot( p );
    lower = center - width / 2;
    // Symmetric standard slab, half-open naive slab.
    upper = center + ( naive ? ( width - 1 ) / 2 : width / 2 );
  }

  bool operator()( const Point& q ) const
  {
    const auto h = normal.dot( WidePoint( q ) );
    return lower <= h && h <= upper;
  }
};

int main( int argc, char** argv )
{
  trace.info() << "Usage: " << argv[ 0 ] << " <input.obj> <h> <view> [generic|standard|naive|thin]" << std::endl;
  trace.info() << "\tComputes a digital polyhedron from an OBJ file" << std::endl;
  trace.info() << "\t- input.obj: choose your favorite mesh" << std::endl;
  trace.info() << "\t- h [==1]: the digitization gridstep" << std::endl;
  trace.info() << "\t- view [==7]: display vertices(1), edges(2), faces(4), counts only(0)" << std::endl;
  string filename = examplesPath + "samples/lion.obj";
  std::string  fn = argc > 1 ? argv[ 1 ]         : filename; //< vol filename
  double        h = argc > 2 ? atof( argv[ 2 ] ) : 1.0;
  int        view = argc > 3 ? atoi( argv[ 3 ] ) : 7;
  const string model = argc > 4 ? argv[ 4 ] : "generic";
  const bool planar = model == "standard" || model == "naive";
  if ( argc > 5 || ( !planar && model != "generic" && model != "thin" )
       || !std::isfinite( h ) || h <= 0.0 || view < 0 || view > 7 )
    {
      trace.error() << "Invalid model, grid step or view." << endl;
      return 1;
    }
  trace.info() << "Model " << model << endl;
  // Read OBJ file
  std::ifstream input( fn.c_str() );
  DGtal::SurfaceMesh< RealPoint, RealVector > surfmesh;
  bool ok = SurfaceMeshReader< RealPoint, RealVector >::readOBJ( input, surfmesh );
  if ( ! ok )
    {
      trace.error() << "Unable to read obj file : " << fn << std::endl;
      return 1;
    }

  if ( surfmesh.nbVertices() == 0 ) return 1;
  auto vertices = std::vector<Point>( surfmesh.nbVertices() );
  for ( auto v : surfmesh )
    {
      RealPoint p = (1.0 / h) * surfmesh.position( v );
      // For a coordinate bound M, the median plane dot products are
      // bounded by 24 M^3. Keep a margin for the slab offsets.
      const double limit = planar ? 500000.0 : std::numeric_limits<Integer>::max() / 4.0;
      for ( Dimension i = 0; i < 3; ++i )
        if ( !std::isfinite( p[ i ] ) || std::abs( p[ i ] ) > limit )
          {
            trace.error() << "Coordinates too large. Increase the grid step." << endl;
            return 1;
          }
      Point q ( (Integer) round( p[ 0 ] ),
                (Integer) round( p[ 1 ] ),
                (Integer) round( p[ 2 ] ) );
      vertices[ v ] = q;
    }
  Point lo = vertices.front(), up = lo;
  for ( const auto& p : vertices ) { lo = lo.inf( p ); up = up.sup( p ); }
  DigitalConvexity<KSpace> dconv( lo - Point::diagonal( 1 ), up + Point::diagonal( 1 ) );
  std::set< Point > faces_set, edges_set;
  auto faceVertices = surfmesh.allIncidentVertices();
  auto edgeVertices = surfmesh.allEdgeVertices();

  trace.beginBlock( "Computing polyhedron" );
  for ( size_t f = 0; f < surfmesh.nbFaces(); ++f )
    {
      PointRange X;
      for ( auto v : faceVertices[ f ] )
        X.push_back( vertices[ v ] );
      std::sort( X.begin(), X.end() );
      X.erase( std::unique( X.begin(), X.end() ), X.end() );
      if ( X.empty() ) continue;
      PointRange F;
      if ( planar )
        {
          const MedianPlane plane( X, model == "naive" );
          if ( !std::all_of( X.begin(), X.end(), plane ) )
            {
              trace.error() << "Face " << f << " leaves its median plane. Triangulate the mesh." << endl;
              return 1;
            }
          F = dconv.relativeEnvelope( X, plane );
          // Take the union of edge traces relative to their incident faces.
          const auto& ids = faceVertices[ f ];
          for ( size_t i = 0; i < ids.size(); ++i )
            {
              PointRange Y{ vertices[ ids[ i ] ], vertices[ ids[ (i+1) % ids.size() ] ] };
              if ( Y[ 0 ] == Y[ 1 ] ) continue;
              std::sort( Y.begin(), Y.end() );
              const auto E = dconv.relativeEnvelope( Y, F );
              edges_set.insert( E.begin(), E.end() );
            }
        }
      else F = model == "thin" ? dconv.thinEnvelope( X ) : dconv.envelope( X );
      faces_set.insert( F.cbegin(), F.cend() );
    }
  for ( size_t e = 0; !planar && e < surfmesh.nbEdges(); ++e )
    {
      PointRange X =
        { vertices[ edgeVertices[ e ].first  ],
          vertices[ edgeVertices[ e ].second ] };
      if ( X[ 0 ] == X[ 1 ] ) continue;
      std::sort( X.begin(), X.end() );
      const auto E = model == "thin" ? dconv.thinEnvelope( X ) : dconv.envelope( X );
      edges_set.insert( E.cbegin(), E.cend() );
    }
  trace.endBlock();
  std::vector< Point > face_points, edge_points;
  std::vector< Point > vertex_points = vertices;
  std::sort( vertex_points.begin(), vertex_points.end() );
  vertex_points.erase( std::unique( vertex_points.begin(), vertex_points.end() ), vertex_points.end() );
  edges_set.insert( vertex_points.begin(), vertex_points.end() );
  std::set_difference( faces_set.cbegin(), faces_set.cend(),
                       edges_set.cbegin(), edges_set.cend(),
                       std::back_inserter( face_points ) );
  std::set_difference( edges_set.cbegin(), edges_set.cend(),
                       vertex_points.cbegin(), vertex_points.cend(),
                       std::back_inserter( edge_points ) );
  auto total = vertex_points.size() + edge_points.size() + face_points.size();
  trace.info() << "#vertex points=" << vertex_points.size() << std::endl;
  trace.info() << "#edge   points=" << edge_points.size() << std::endl;
  trace.info() << "#face   points=" << face_points.size() << std::endl;
  trace.info() << "#total  points=" << total << std::endl;

  if ( view == 0 ) return 0;
  PolyscopeViewer<Space,KSpace> viewer;
  // Drawing a nonempty range creates one sparse voxel grid per dimension.
  if ( ( view & 0x1 ) && !vertex_points.empty() )
    {
      viewer.drawColor( Color::Black );
      viewer.draw( vertex_points, "0D - Vertices" );
    }
  if ( ( view & 0x2 ) && !edge_points.empty() )
    {
      viewer.drawColor( Color( 100, 100, 100 ) );
      viewer.draw( edge_points, "1D - Edges" );
    }
  if ( ( view & 0x4 ) && !face_points.empty() )
    {
      viewer.drawColor( Color( 200, 200, 200 ) );
      viewer.draw( face_points, "2D - Faces" );
    }

  viewer.show();
  return 0;

}
//                                                                           //
///////////////////////////////////////////////////////////////////////////////
