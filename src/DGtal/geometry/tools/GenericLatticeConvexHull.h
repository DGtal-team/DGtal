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

#pragma once

/**
 * @file GenericLatticeConvexHull.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2025/09/04
 *
 * Header file for module GenericLatticeConvexHull.cpp
 *
 * This file is part of the DGtal library.
 */

#if defined(GenericLatticeConvexHull_RECURSES)
#error Recursive header files inclusion detected in GenericLatticeConvexHull.h
#else // defined(GenericLatticeConvexHull_RECURSES)
/** Prevents recursive inclusion of headers. */
#define GenericLatticeConvexHull_RECURSES

#if !defined GenericLatticeConvexHull_h
/** Prevents repeated inclusion of headers. */
#define GenericLatticeConvexHull_h

//////////////////////////////////////////////////////////////////////////////
// Inclusions
#include <iostream>
#include <limits>
#include <map>
#include <type_traits>
#include <unordered_map>
#include "DGtal/kernel/PointHashFunctions.h"
#include "DGtal/geometry/tools/LatticeConvexHullBySlices.h"
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include <queue>
#include <set>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/geometry/tools/AffineGeometry.h"
#include "DGtal/geometry/tools/AffineLatticeBasis.h"
#include "DGtal/geometry/tools/QuickHull.h"
#include "DGtal/geometry/tools/QuickHullKernels.h"
#include "DGtal/geometry/volumes/BoundedLatticePolytope.h"

namespace DGtal
{
  // Forward declaration.
  template < Dimension dim,
             typename TCoordinateInteger,
             typename TInternalInteger >
  struct GenericLatticeConvexHull;

  namespace detail {
    /// @brief Dispatches a hull of runtime affine rank to a fixed-dimensional algorithm.
    ///
    /// GenericLatticeConvexHull owns a chain of these objects, starting at
    /// K = dim. Given an affine simplex with r + 1 vertices, compute()
    /// forwards its indices to the K - 1 member until K = r, or until the
    /// terminal specialization at K = 1 handles the input. Only the selected
    /// rank computes the hull. When r < dim, the parent supplies saturated
    /// lattice coordinates, so integer points can be counted in dimension r.
    ///
    /// At rank two, a planar hull cycle supplies both vertices and edges.
    /// At rank three, QuickHull operates on slice candidates when the spatial
    /// selector chooses this reduction. Otherwise it uses the projected input.
    /// Higher ranks use QuickHull with the supplied initial simplex.
    ///
    /// The active object retains the projected points and the workspace for
    /// facet and counting queries. It writes the vertex-to-input map, ambient
    /// vertex positions and hull combinatorics into its parent. Facet indices
    /// refer to hull vertices. The same rank dispatch serves later requests
    /// for the intrinsic polytope and for lifted facet inequalities.
    ///
    /// @tparam dim Ambient dimension of the input points.
    /// @tparam TCoordinateInteger Integer type of the hull coordinates.
    /// @tparam TInternalInteger Integer type used for intermediate hull arithmetic.
    /// @tparam K Dimension of this member of the chain (1 through dim).
    /// @see DGtal::GenericLatticeConvexHull
    template < Dimension dim,
               typename TCoordinateInteger,
               typename TInternalInteger,
               Dimension K >
    struct GenericLatticeConvexHullComputers
    {
      typedef ConvexHullIntegralKernel
      < K,TCoordinateInteger,TInternalInteger > Kernel;
      typedef detail::GenericLatticeConvexHullComputers
      < dim, TCoordinateInteger, TInternalInteger, K-1> LowerKernels;
      typedef std::size_t                Size;
      typedef typename Kernel::CoordinatePoint Point;
      typedef typename Point::Coordinate Integer;
      typedef QuickHull< Kernel >        QHull;
      typedef SpaceND< K, Integer >      Space;
      typedef BoundedLatticePolytope< Space > LatticePolytope;
      typedef GenericLatticeConvexHull< dim,
                                        TCoordinateInteger,
                                        TInternalInteger > Computer;
      typedef typename Computer::OutputPoint OutputPoint;
      static const Dimension dimension = K;

      /// Constructor.
      /// @param ptrGenQHull the pointer on the parent computer.
      GenericLatticeConvexHullComputers( Computer* ptrGenQHull )
        : ptr_gen_qhull( ptrGenQHull ), lower_kernels( ptrGenQHull ),
          hull( Kernel(), ptrGenQHull->debug_level )
      {
        clear();
      }

      /// Clears the object as if no computations have been made.
      void clear()
      {
        hull.clear();
        proj_points.clear();
        polytope.clear();
        lower_kernels.clear();
      }

      /// Compute the hull for the affine rank specified by the simplex.
      /// @param[in] I Original input indices of the affine simplex.
      /// @return True on successful computation.
      bool compute( const std::vector< Size >& I )
      {
        if ( I.size() != dimension + 1 )
          return lower_kernels.compute( I );

        auto& ppoints   = ptr_gen_qhull->projected_points;
        auto& positions = ptr_gen_qhull->positions;
        auto& v2p       = ptr_gen_qhull->vertex2point;
        auto& facets    = ptr_gen_qhull->facets;
        ptr_gen_qhull->projectForHull( proj_points, I );

        const auto& points = ptr_gen_qhull->points;
        if ( ! computeProjected( I, v2p, facets ) ) return false;
        positions.resize( v2p.size() );
        for ( Size i = 0; i < positions.size(); i++ )
          positions[ i ] = points[ v2p[ i ] ];
        ppoints.resize( proj_points.size() );
        for ( Size i = 0; i < ppoints.size(); i++ )
          {
            ppoints[ i ] = OutputPoint::zero;
            for ( Dimension j = 0; j < Point::dimension; j++ )
              ppoints[ i ][ j ] = proj_points[ i ][ j ];
          }
        ptr_gen_qhull->affine_dimension = dimension;
        return true;
      }

      /// Recover original indices after sorting, removing duplicates or
      /// slicing. Saturated projection is injective on the affine span.
      /// Index only extreme points and retain the first input occurrence.
      /// @param[in] vertices Distinct projected hull vertices.
      /// @param[out] indices Original input indices in vertex order.
      /// @return True if each vertex has an input representative.
      bool recoverIndices( const std::vector<Point>& vertices, std::vector<Size>& indices ) const
      {
        // Native coordinates have a point hash. Keep the ordered fallback
        // for integer models without hashing support.
        using Lookup = std::conditional_t<std::is_integral_v<Integer>,
                                           std::unordered_map<Point,Size>,
                                           std::map<Point,Size>>;
        Lookup pending;
        indices.resize( vertices.size() );
        for ( Size i = 0; i < vertices.size(); ++i ) pending.emplace( vertices[i], i );
        for ( Size i = 0; i < proj_points.size() && !pending.empty(); ++i )
          {
            const auto it = pending.find( proj_points[i] );
            if ( it == pending.end() ) continue;
            indices[it->second] = i;
            pending.erase(it);
          }
        return pending.empty();
      }

      /// Select by intrinsic dimension, after projection. Use the same
      /// primitives as ConvexityHelper without depending on that class.
      /// @param[in] I Input indices of a full-rank simplex in projected space.
      /// @param[out] indices Input index for each hull vertex.
      /// @param[out] faces Facets expressed as indices into the hull vertex list.
      /// @return True if vertices and facets were recovered.
      bool computeProjected( const std::vector<Size>& I, std::vector<Size>& indices,
                             std::vector<std::vector<Size>>& faces )
      {
        using Slices = LatticeConvexHullBySlices<Point>;
        // in 2D, use dedicated convex hull on a plane.
        if constexpr ( dimension == 2 )
          {
            const auto cycle = Slices::planar(proj_points);
            const Size n = cycle.size();
            if ( n < 3 || !recoverIndices(cycle,indices) ) return false;
            faces.resize(n);
            // Andrew returns counterclockwise order. QuickHull orients
            // each edge with its left normal pointing outwards.
            for ( Size i = 0; i < n; ++i ) faces[i] = { (i+1)%n, i };
            return true;
          }
        // in 3D, may use dedicated convex hull by aggregating 2D slices or quick hull.
        if constexpr ( dimension == 3 )
          if ( auto candidates = Slices::spatial(proj_points) )
            {
              // A supplied simplex may include discarded interior points.
              // The slice cycles are distinct and preserve affine rank.
              if ( !hull.setInput(*candidates,false)
                   || !hull.computeConvexHull(QHull::Status::VerticesCompleted) ) return false;
              std::vector<Point> vertices;
              hull.getVertexPositions(vertices);
              return hull.getFacetVertices(faces) && recoverIndices(vertices,indices);
            }
        // Direct path. Reuse the supplied simplex after deduplication.
        if ( !hull.setInput(proj_points,true) ) return false;
        typename QHull::IndexRange simplex;
        for ( auto i : I ) simplex.push_back(hull.input2comp[i]);
        if ( !hull.setInitialSimplex(simplex)
             || !hull.computeConvexHull(QHull::Status::VerticesCompleted) ) return false;
        hull.getVertex2Point(indices);
        for ( auto& i : indices ) i = hull.comp2input[i];
        return hull.getFacetVertices(faces);
      }

      /// Construct planar supports lazily in intrinsic coordinates.
      /// The same equations serve counting and lifting to ambient space.
      /// @param[out] planes Supporting half-spaces in intrinsic coordinates.
      /// @return True if the facet supports were obtained.
      bool facetHalfSpaces( std::vector<typename QHull::HalfSpace>& planes )
      {
        if constexpr ( dimension != 2 )
          return hull.getFacetHalfSpaces(planes);
        else
          {
            Kernel kernel;
            const auto& indices = ptr_gen_qhull->vertex2point;
            planes.clear();
            planes.reserve(indices.size());
            for ( const auto& edge : ptr_gen_qhull->facets )
              planes.push_back( kernel.compute(proj_points,
                                {indices[edge[0]], indices[edge[1]]}) );
            return !planes.empty();
          }
      }

      /// Appends the lifted facet inequalities for the active rank.
      /// @param[in,out] result Destination for ambient facet inequalities.
      /// @return True if the active rank supplied all required inequalities.
      bool appendAmbientFacets( typename Computer::AmbientHalfSpaces& result )
      {
        if ( ptr_gen_qhull->affine_dimension != dimension )
          return lower_kernels.appendAmbientFacets( result );

        std::vector<typename QHull::HalfSpace> halfSpaces;
        if ( ! facetHalfSpaces( halfSpaces ) || halfSpaces.empty() ) return false;
        for ( const auto& halfSpace : halfSpaces )
          ptr_gen_qhull->appendLiftedFacet( result, halfSpace.internalNormal(),
                                            halfSpace.internalIntercept() );
        return true;
      }

      /// Constructs the polytope that is the F-representation of the convex hull.
      /// @return 'true' iff the constructed polytope is valid.
      bool makePolytope()
      {
        typedef typename LatticePolytope::Domain     Domain;
        typedef typename LatticePolytope::HalfSpace  PolytopeHalfSpace;
        typedef typename QHull::HalfSpace            ConvexHullHalfSpace;
        using Normal = typename Kernel::InternalVector;
        using Affine = AffineGeometry<Normal>;
        if ( ptr_gen_qhull->affine_dimension != dimension )
          { // This kernel is not adapted => go to lower dimension
            return lower_kernels.makePolytope();
          }
        // If polytope is already initialized returns.
        if ( polytope.nbHalfSpaces() > 0 ) return true;
        // Compute domain
        Point l = proj_points[ 0 ];
        Point u = proj_points[ 0 ];
        for ( std::size_t i = 1; i < proj_points.size(); i++ )
          {
            const auto& p = proj_points[ i ];
            l = l.inf( p );
            u = u.sup( p );
          }
        Domain domain( l, u );

        // Initialize polytope
        std::vector< ConvexHullHalfSpace > HS;
        std::vector< PolytopeHalfSpace >   PHS;
        if ( ! facetHalfSpaces( HS ) || HS.empty() ) return false;
        PHS.reserve( HS.size() );
        for ( const auto& H : HS )
          {
            const auto& normal = H.internalNormal();
            const auto primitive = Affine::simplifiedVector( normal );
            Dimension k = 0;
            while ( k < dimension && primitive[k] == 0 ) ++k;
            if ( k == dimension ) return false;
            // Reduce the half-space before narrowing its coefficients.
            const typename Kernel::InternalScalar divisor = normal[k] / primitive[k];
            const typename Kernel::InternalScalar intercept = H.internalIntercept() / divisor;
            Point coefficients;
            for ( Dimension i = 0; i < dimension; ++i )
              coefficients[i] = Computer::asCoordinate( primitive[i] );
            PHS.emplace_back( coefficients, Computer::asCoordinate( intercept ) );
          }
        polytope = LatticePolytope( domain, PHS.cbegin(), PHS.cend(), false, true );
        return polytope.isValid();
      }

      /// Computes the number of integer points lying within the polytope.
      ///
      /// @return the number of integer points lying within the polytope,
      /// or -1 if their was a problem when computing the polytope.
      ///
      /// @note Quite fast: obtained by line intersection, see
      /// BoundedLatticePolytopeCounter
      Integer count()
      {
        if ( ptr_gen_qhull->affine_dimension != dimension )
          { // This kernel is not adapted => go to lower dimension
            return lower_kernels.count();
          }
        // If polytope is not initialized returns error.
        if ( polytope.nbHalfSpaces() == 0 ) return -1;
        return Computer::asCount( polytope.count() );
      }

      /// Computes the number of integer points lying within the interior of the polytope.
      ///
      /// @return the number of integer points lying within the interior of the polytope.
      ///
      /// @note Quite fast: obtained by line intersection, see
      /// BoundedLatticePolytopeCounter
      ///
      /// @note `count() <= countInterior() + countBoundary()` with
      /// equality when the polytope is closed.
      Integer countInterior()
      {
        if ( ptr_gen_qhull->affine_dimension != dimension )
          { // This kernel is not adapted => go to lower dimension
            return lower_kernels.countInterior();
          }
        // If polytope is not initialized returns error.
        if ( polytope.nbHalfSpaces() == 0 ) return -1;
        return Computer::asCount( polytope.countInterior() );
      }

      /// Computes the number of integer points lying on the boundary of the polytope.
      ///
      /// @return the number of integer points lying on the boundary of the polytope.
      ///
      /// @note Quite fast: obtained by line intersection, see
      /// BoundedLatticePolytopeCounter
      ///
      /// @note `count() <= countInterior() + countBoundary()` with
      /// equality when the polytope is closed.
      Integer countBoundary()
      {
        if ( ptr_gen_qhull->affine_dimension != dimension )
          { // This kernel is not adapted => go to lower dimension
            return lower_kernels.countBoundary();
          }
        // If polytope is not initialized returns error.
        if ( polytope.nbHalfSpaces() == 0 ) return -1;
        return Computer::asCount( polytope.countBoundary() );
      }

      /// Computes the number of integer points within the polytope up to
      /// some maximum number \a max.
      ///
      /// @note For instance, a d-dimensional simplex that contains no
      /// integer points in its interior contains only d+1 points. If
      /// there is more, you know that the simplex has a non empty
      /// interior.
      ///
      /// @param[in] max the maximum number of points that are counted,
      /// the method exists when this number of reached.
      ///
      /// @return the number of integer points within the polytope up to .
      ///
      /// @note Quite fast: obtained by line intersection, see
      /// BoundedLatticePolytopeCounter
      Integer countUpTo( Integer max )
      {
        if ( ptr_gen_qhull->affine_dimension != dimension )
          { // This kernel is not adapted => go to lower dimension
            return lower_kernels.countUpTo( max );
          }
        // If polytope is not initialized returns error.
        if ( polytope.nbHalfSpaces() == 0 ) return -1;
        const std::size_t limit = Computer::countLimit( max );
        return Computer::asCount( polytope.countUpTo( limit ) );
      }


      Computer*            ptr_gen_qhull; ///< the pointer on the parent computer
      LowerKernels         lower_kernels; ///< the computers of lower dimension
      QHull                hull; ///< Internal workspace. Unused at rank two and indexed by candidates after slicing.
      std::vector< Point > proj_points; ///< the projected points, as points in lower dimension
      LatticePolytope      polytope; ///< the polytope corresponding to the convex hull
    };


    /// @brief Terminal specialization for segments, singletons and empty input.
    ///
    /// For affine rank one, the minimum and maximum saturated coordinates
    /// identify the endpoints. The difference plus one gives the lattice
    /// point count. The two endpoint inequalities can be lifted on demand.
    /// A nonempty input of rank zero contributes one vertex and one lattice
    /// point. An empty input contributes neither.
    ///
    /// @tparam dim Ambient dimension of the input points.
    /// @tparam TCoordinateInteger Integer type of the hull coordinates.
    /// @tparam TInternalInteger Integer type used for intermediate hull arithmetic.
    template < Dimension dim,
               typename TCoordinateInteger,
               typename TInternalInteger >
    struct GenericLatticeConvexHullComputers< dim, TCoordinateInteger, TInternalInteger, 1>
    {
      typedef ConvexHullIntegralKernel
      < 1,TCoordinateInteger,TInternalInteger > Kernel;
      typedef Kernel                     Type;
      typedef std::size_t                Size;
      typedef typename Kernel::CoordinatePoint Point;
      typedef typename Point::Coordinate Integer;
      typedef SpaceND<1, Integer>        Space;
      typedef GenericLatticeConvexHull< dim,
                                        TCoordinateInteger,
                                        TInternalInteger > Computer;
      typedef typename Computer::OutputPoint OutputPoint;
      static const Dimension             dimension = 1;

      /// Constructor.
      /// @param ptrGenQHull the pointer on the parent computer.
      GenericLatticeConvexHullComputers( Computer* ptrGenQHull )
        : ptr_gen_qhull( ptrGenQHull )
      {
        clear();
      }

      /// Clears the object as if no computations have been made.
      void clear()
      {
        proj_points.clear();
        nb_in_hull = 0;
      }

      /// Compute the hull for the affine rank specified by the simplex.
      /// @param[in] I Original input indices of the affine simplex.
      /// @return True on successful computation.
      bool compute( const std::vector< Size >& I )
      {
        typedef std::size_t Index;
        auto& aff_dim   = ptr_gen_qhull->affine_dimension;
        const auto& points = ptr_gen_qhull->points;
        auto& ppoints   = ptr_gen_qhull->projected_points;
        auto& positions = ptr_gen_qhull->positions;
        auto& v2p       = ptr_gen_qhull->vertex2point;

        if ( I.size() != dimension + 1 )
          {
            if ( ! points.empty() )
              {
                aff_dim = 0;
                ptr_gen_qhull->initializeLatticeBasis( I );
                ppoints.assign( points.size(), OutputPoint::zero );
                positions.push_back( points.front() );
                v2p.push_back( 0 );
                nb_in_hull = 1;
              }
            return true;
          }
        ptr_gen_qhull->projectForHull( proj_points, I );
        // Compute convex hull by looking at extremal points
        Index left  = 0;
        Index right = 0;
        for ( Index i = 1; i < proj_points.size(); i++ )
          {
            if ( proj_points[ i ][ 0 ] < proj_points[ left ][ 0 ] )
              left = i;
            else if ( proj_points[ i ][ 0 ] > proj_points[ right ][ 0 ] )
              right = i;
          }
        ppoints.resize( proj_points.size() );
        for ( Size i = 0; i < ppoints.size(); i++ )
          {
            ppoints[ i ]      = OutputPoint::zero;
            ppoints[ i ][ 0 ] = proj_points[ i ][ 0 ];
          }
        v2p.resize( 2 );
        v2p[ 0 ] = left;
        v2p[ 1 ] = right;
        positions.resize( 2 );
        positions[ 0 ] = points[ v2p[ 0 ] ];
        positions[ 1 ] = points[ v2p[ 1 ] ];
        const Integer lo = proj_points[left][0];
        const Integer hi = proj_points[right][0];
        if constexpr ( std::numeric_limits<Integer>::is_bounded )
          if ( lo <= 0 && hi >= std::numeric_limits<Integer>::max() + lo )
            throw std::overflow_error( "GenericLatticeConvexHull: lattice count out of range" );
        nb_in_hull = hi - lo + 1;
        aff_dim = dimension;
        return true;
      }

      /// Appends the endpoint inequalities of a segment.
      /// @param[in,out] result Destination for ambient facet inequalities.
      /// @return True if the active rank supplied all required inequalities.
      bool appendAmbientFacets( typename Computer::AmbientHalfSpaces& result )
      {
        if ( ptr_gen_qhull->affine_dimension == 0 ) return true;
        if ( ptr_gen_qhull->affine_dimension != dimension ) return false;
        using Normal = typename Kernel::InternalVector;
        Normal normal = Normal::base( 0 );
        const auto& endpoints = ptr_gen_qhull->vertex2point;
        const typename Kernel::InternalScalar low = proj_points[endpoints[0]][0];
        const typename Kernel::InternalScalar high = proj_points[endpoints[1]][0];
        ptr_gen_qhull->appendLiftedFacet( result, normal, high );
        normal[0] = -1;
        ptr_gen_qhull->appendLiftedFacet( result, normal, -low );
        return true;
      }

      /// Does nothing for this 1-dimensional specialization.
      bool makePolytope()
      {
        return true;
      }

      /// Computes the number of integer points lying within the polytope.
      ///
      /// @return the number of integer points lying within the polytope,
      /// or -1 if their was a problem when computing the polytope.
      Integer count() const
      {
        return nb_in_hull;
      }

      /// Computes the number of integer points lying within the interior of the polytope.
      ///
      /// @return the number of integer points lying within the interior of the polytope.
      Integer countInterior()
      {
        return nb_in_hull >= 2 ? nb_in_hull - 2 : 0;
      }

      /// Computes the number of integer points lying on the boundary of the polytope.
      ///
      /// @return the number of integer points lying on the boundary of the polytope.
      Integer countBoundary()
      {
        return nb_in_hull >= 2 ? 2 : nb_in_hull;
      }

      /// Computes the number of integer points within the polytope up to
      /// some maximum number \a max.
      ///
      /// @note For instance, a d-dimensional simplex that contains no
      /// integer points in its interior contains only d+1 points. If
      /// there is more, you know that the simplex has a non empty
      /// interior.
      ///
      /// @param[in] max the maximum number of points that are counted,
      /// the method exists when this number of reached.
      ///
      /// @return the number of integer points within the polytope up to .
      Integer countUpTo( Integer max )
      {
        return nb_in_hull < max ? nb_in_hull : max;
      }

      Computer*            ptr_gen_qhull; ///< the pointer on the parent computer
      std::vector< Point > proj_points; ///< the projected points, as points in lower dimension
      Integer              nb_in_hull; ///< the number of lattice points in the convex hull.
    };
  }

  /////////////////////////////////////////////////////////////////////////////
  // template class GenericLatticeConvexHull

  /// @brief Lattice hulls in arbitrary affine dimension.
  ///
  /// Reduced inputs use saturated lattice coordinates before algorithm
  /// selection. Rank two uses Andrew's scan. Rank three uses automatic
  /// slice reduction when appropriate. Higher ranks use QuickHull.
  /// Vertex numbering can depend on this choice. Use vertex2point for
  /// original indices. Projected points retain input order and multiplicity.
  /// See @ref dgtal_quickhull_generic_coordinates.
  ///
  /// @tparam dim the dimension of the space of processed points.
  ///
  /// @tparam TCoordinateInteger the integer type that represents
  /// coordinates of lattice points, a model of concepts::CInteger.
  ///
  /// @tparam TInternalInteger the integer type that is used for
  /// internal computations of above/below plane tests, a model of
  /// concepts::CInteger. Must be at least as precise as
  /// TCoordinateInteger.
  template < Dimension dim,
             typename TCoordinateInteger  = DGtal::int64_t,
             typename TInternalInteger = DGtal::int64_t >
  struct GenericLatticeConvexHull
  {
    typedef ConvexHullIntegralKernel< dim,
                                      TCoordinateInteger,
                                      TInternalInteger > Kernel;
    typedef typename Kernel::CoordinatePoint     Point;
    typedef typename Kernel::CoordinateScalar    Integer;
    typedef typename Kernel::InternalScalar      InternalInteger;
    typedef Point                                OutputPoint;
    typedef PointVector<dim, InternalInteger>    InternalPoint;
    typedef AffineLatticeBasis<InternalPoint>    LatticeBasis;
    using AmbientPolytope = BoundedLatticePolytope<SpaceND<dim, Integer>>;
    using AmbientHalfSpaces = std::vector<typename AmbientPolytope::HalfSpace>;
    typedef std::size_t                Index;
    typedef std::size_t                Size;
    typedef std::vector< Index >       IndexRange;
    typedef detail::GenericLatticeConvexHullComputers
    < dim, TCoordinateInteger, TInternalInteger, dim > GenericComputers;

    static const Size  dimension  = Point::dimension;


    // ----------------------- standard services --------------------------
  public:
    /// @name Standard services (construction, initialization, accessors)
    /// @{

    /// Default constructor
    /// @param[in] K_ a kernel for computing facet geometries.
    /// @param[in] dbg the trace level, from 0 (no) to 3 (very verbose).
    GenericLatticeConvexHull( const Kernel& K_ = Kernel(), int dbg = 0 )
      : kernel( K_ ), debug_level( dbg ), generic_computers( this )
    {
      clear();
    }

    /// Clears the object as if no computations have been made.
    void clear()
    {
      generic_computers.clear();
      points.clear();
      projected_points.clear();
      affine_dimension  = -1;
      positions.clear();
      facets.clear();
      vertex2point.clear();
      affine_basis       = AffineBasis< OutputPoint >();
      projected_dilation = 1;
      affine_lattice_basis.reset();
      polytope_computed  = false;
    }
    /// @}

    // -------------------------- Convex hull services ----------------------------
  public:

    /// @name convex hull services
    /// @{

    /// Computes the lattice hull in its affine span.
    ///
    /// @tparam InputPoint a model of point that is convertible to
    /// Point datatype.
    ///
    /// @param[in] input_points the range of input points.
    ///
    /// @return true if the hull computation succeeds.
    /// @throws std::overflow_error if a coordinate or a line count cannot
    /// be represented in the output integer type.
    template < typename InputPoint >
    bool compute( const std::vector< InputPoint >& input_points )
    {
      return computeKnownSimplex( input_points, AffineGeometry<InternalPoint>::affineSubset( input_points ) );
    }

    /// Computes the hull using a previously found maximal affine simplex.
    /// @tparam InputPoint a model of point that is convertible to
    /// Point datatype.
    /// @param[in] input_points the input points.
    /// @param[in] indices indices into input_points. They must identify affinely
    /// independent points spanning the whole input, and be empty for empty input.
    /// @return true if the hull computation succeeds.
    template <typename InputPoint>
    bool compute( const std::vector<InputPoint>& input_points, const IndexRange& indices )
    {
      clear();
      if ( indices.size() > dimension + 1 || indices.empty() != input_points.empty() )
        return false;
      for ( const auto i : indices )
        if ( i >= input_points.size() ) return false;
      // Check the supplied witnesses before constructing the affine lattice.
      // A dependent simplex would otherwise fail during projection, or go
      // unnoticed when the slice algorithm discards those witnesses.
      std::vector<InternalPoint> witnesses;
      witnesses.reserve(indices.size());
      for ( const auto i : indices )
        {
          InternalPoint p;
          for ( Dimension j = 0; j < dimension; ++j )
            p[j] = InternalInteger(input_points[i][j]);
          witnesses.push_back(p);
        }
      if ( !witnesses.empty() &&
           AffineGeometry<InternalPoint>::affineSubset(witnesses).size()!=indices.size() )
        return false;
      return computeKnownSimplex(input_points,indices);
    }

  private:
    /// Both entry points have already established affine independence.
    /// @tparam InputPoint a model of point that is convertible to
    /// Point datatype.
    /// @param[in] input_points the input points.
    /// @param[in] indices indices into input_points. They must identify affinely
    /// independent points spanning the whole input, and be empty for empty input.
    /// @return true if the hull computation succeeds.
    template <typename InputPoint>
    bool computeKnownSimplex( const std::vector<InputPoint>& input_points, const IndexRange& indices )
    {
      clear();
      points.resize( input_points.size() );
      for ( Size i = 0; i < points.size(); ++i )
        for ( Dimension j = 0; j < dimension; ++j )
          points[i][j] = asCoordinate( InternalInteger( input_points[i][j] ) );
      const bool ok = generic_computers.compute( indices );
      if ( ! ok ) clear();
      if ( ( ! ok ) || ( debug_level >= 1 ) )
        {
          std::cout << "Generic Convex hull #V=" << positions.size()
                    << " #F=" << facets.size() << "\n";
          for ( Size i = 0; i < facets.size(); i++ )
            {
              std::cout << "F_" << i << " = (";
              for ( auto v : facets[ i ] ) std::cout << " " << v;
              std::cout << " )\n";
            }
          for ( Size i = 0; i < positions.size(); i++ )
            std::cout << "V_" << i
                      << " pi(x)=" << projected_points[ vertex2point[ i ] ]
                      << " -> x=" << positions[ i ] << "\n";
        }
      return ok;
    }

  public:
    /// Exports closed half-spaces whose intersection is the hull in ambient coordinates.
    /// Affine-hull equations are encoded by pairs of opposite inequalities.
    /// @param[out] result the half-spaces, replaced on success and cleared on failure.
    /// @return true for a successfully computed nonempty hull.
    /// @throws std::overflow_error if a coefficient cannot be represented.
    bool getAmbientHalfSpaces( AmbientHalfSpaces& result )
    {
      result.clear();
      if ( ! isValid() ) return false;
      AmbientHalfSpaces constraints;
      if ( ! generic_computers.appendAmbientFacets( constraints ) ) return false;
      if ( affine_lattice_basis )
        appendAffineEquations( constraints );
      result.swap( constraints );
      return true;
    }

    /// Builds the ambient bounded lattice polytope from the hull.
    /// @return the closed hull, or an empty polytope if the hull is empty or unavailable.
    /// @note Only a singleton is marked Minkowski summable by this method.
    AmbientPolytope makeAmbientPolytope()
    {
      AmbientHalfSpaces constraints;
      if ( ! getAmbientHalfSpaces( constraints ) ) return AmbientPolytope();
      Point lower = positions.front();
      Point upper = lower;
      for ( const auto& vertex : positions )
        {
          lower = lower.inf( vertex );
          upper = upper.sup( vertex );
        }
      using Domain = typename AmbientPolytope::Domain;
      return AmbientPolytope( Domain( lower, upper ), constraints.cbegin(),
                              constraints.cend(), affine_dimension == 0, true );
    }

    /// Computes the number of integer points lying within the polytope.
    ///
    /// @return the number of integer points lying within the polytope,
    /// or -1 if their was a problem when computing the polytope.
    ///
    /// @note Since 2.3, uses saturated lattice coordinates when the affine
    /// dimension is reduced, so counting is exact within the supported
    /// integer range. Full-dimensional hulls use the ambient lattice directly.
    /// Before 2.3, a reduced projection could change the lattice being counted.
    /// A projected dilation of 1 alone did not guarantee an exact count.
    ///
    /// @note Quite fast: obtained by line intersection, see
    /// BoundedLatticePolytopeCounter
    Integer count()
    {
      if ( ! polytope_computed )
        polytope_computed = generic_computers.makePolytope();
      if ( ! polytope_computed ) return -1;
      return generic_computers.count();
    }

    /// Counts integer points in the relative interior for positive affine dimension.
    /// A singleton contributes no interior points.
    ///
    /// @return the number of integer points lying within the interior of the polytope.
    ///
    /// @note Since 2.3, uses saturated lattice coordinates when the affine
    /// dimension is reduced, so counting is exact within the supported
    /// integer range. Full-dimensional hulls use the ambient lattice directly.
    /// Before 2.3, a reduced projection could change the lattice being counted.
    /// A projected dilation of 1 alone did not guarantee an exact count.
    ///
    /// @note Quite fast: obtained by line intersection, see
    /// BoundedLatticePolytopeCounter
    ///
    /// @note `count() <= countInterior() + countBoundary()` with
    /// equality when the polytope is closed.
    Integer countInterior()
    {
      if ( ! polytope_computed )
        polytope_computed = generic_computers.makePolytope();
      if ( ! polytope_computed ) return -1;
      return generic_computers.countInterior();
      }

    /// Counts integer points on the relative boundary for positive affine dimension.
    /// A singleton contributes one boundary point.
    ///
    /// @return the number of integer points lying on the boundary of the polytope.
    ///
    /// @note Since 2.3, uses saturated lattice coordinates when the affine
    /// dimension is reduced, so counting is exact within the supported
    /// integer range. Full-dimensional hulls use the ambient lattice directly.
    /// Before 2.3, a reduced projection could change the lattice being counted.
    /// A projected dilation of 1 alone did not guarantee an exact count.
    ///
    /// @note Quite fast: obtained by line intersection, see
    /// BoundedLatticePolytopeCounter
    ///
    /// @note `count() <= countInterior() + countBoundary()` with
    /// equality when the polytope is closed.
    Integer countBoundary()
    {
      if ( ! polytope_computed )
        polytope_computed = generic_computers.makePolytope();
      if ( ! polytope_computed ) return -1;
      return generic_computers.countBoundary();
    }

    /// Computes the number of integer points within the polytope up to
    /// some maximum number \a max.
    ///
    /// @note For instance, a d-dimensional simplex that contains no
    /// integer points in its interior contains only d+1 points. If
    /// there is more, you know that the simplex has a non empty
    /// interior.
    ///
    /// @param[in] max the maximum number of points that are counted,
    /// the method exists when this number of reached.
    ///
    /// @return the number of integer points within the polytope up to .
    ///
    /// @note Since 2.3, uses saturated lattice coordinates when the affine
    /// dimension is reduced, so counting is exact within the supported
    /// integer range. Full-dimensional hulls use the ambient lattice directly.
    /// Before 2.3, a reduced projection could change the lattice being counted.
    /// A projected dilation of 1 alone did not guarantee an exact count.
    ///
    /// @note Quite fast: obtained by line intersection, see
    /// BoundedLatticePolytopeCounter
    Integer countUpTo( Integer max )
    {
      if ( max <= 0 ) return 0;
      if ( ! polytope_computed )
        polytope_computed = generic_computers.makePolytope();
      if ( ! polytope_computed ) return -1;
      return generic_computers.countUpTo( max );
    }


    /// @}

    // ----------------------- Interface --------------------------------------
  public:
    /// @name Interface
    /// @{

    /// Writes/Displays the object on an output stream.
    /// @param out the output stream where the object is written.
    void selfDisplay ( std::ostream & out ) const
    {
      out << "[GenericLatticeConvexHull"
          << " dim=" << dimension
          << " #in=" << points.size()
          << " aff_dim=" << affine_dimension
          << " #V=" << positions.size()
          << " #F=" << facets.size()
          << "]";
    }

    /// Checks the validity/consistency of the object.
    /// @return 'true' if the object has made a convex hull computation, 'false' otherwise.
    bool isValid() const
    {
      return affine_dimension >= 0;
    }
    /// @}

    // ------------------------ public data --------------------------
  public:
    /// @name public data
    /// @{

  public:
    /// The main quickhull kernel that is used for convex hull computations.
    Kernel kernel;
    /// debug_level from 0:no to 2:verbose
    int debug_level;
    /// The delegate computation kernel that can take care of all kind
    /// of convex hulls, full dimensional or degenerated.
    GenericComputers generic_computers;

    /// the set of input points, indexed as in the input
    std::vector< OutputPoint > points;
    /// The projected input points, in input order. For reduced hulls,
    /// coordinates after the affine rank are zero.
    std::vector< OutputPoint > projected_points;
    /// The affine dimension of the input set.
    int64_t                    affine_dimension;
    /// The positions of the vertices (a subset of the input points).
    std::vector< OutputPoint > positions;
    /// The range giving for each facet the indices of its vertices.
    std::vector< IndexRange >  facets;
    /// Original input indices of the vertices. Use these instead of workspace indices.
    IndexRange                 vertex2point;
    /// Compatibility field. Saturated projection has dilation 1.
    Integer                    projected_dilation;
    /// An echelon basis of the affine span. Use affine_lattice_basis
    /// to recompose reduced projected coordinates.
    AffineBasis< OutputPoint > affine_basis;
    /// The saturated coordinate map for a nonempty hull of reduced dimension.
    /// Full-dimensional hulls use the original coordinates.
    std::optional<LatticeBasis> affine_lattice_basis;
    /// When 'true', the polytope has been computed.
    bool                       polytope_computed { false };
    /// @}

  private:
    template <Dimension, typename, typename, Dimension>
    friend struct detail::GenericLatticeConvexHullComputers;

    /// Converts an internal coordinate while checking for narrowing.
    static Integer asCoordinate( const InternalInteger& value )
    {
      if constexpr ( std::numeric_limits<Integer>::is_bounded )
        if ( value < InternalInteger( std::numeric_limits<Integer>::lowest() )
             || value > InternalInteger( std::numeric_limits<Integer>::max() ) )
          throw std::overflow_error( "GenericLatticeConvexHull: coordinate out of range" );
      return Integer( value );
    }

    /// Inserts an inequality after removing the common factor of its normal.
    /// Each intercept is attained by an ambient lattice point of the hull.
    static void appendPrimitiveHalfSpace( AmbientHalfSpaces& result,
                                          const InternalPoint& normal,
                                          const InternalInteger& intercept )
    {
      const auto primitive = AffineGeometry<InternalPoint>::simplifiedVector( normal );
      Dimension k = 0;
      while ( k < dimension && primitive[k] == 0 ) ++k;
      if ( k == dimension )
        throw std::logic_error( "GenericLatticeConvexHull: zero half-space normal" );
      const InternalInteger divisor = normal[k] / primitive[k];
      Point coefficients;
      for ( Dimension j = 0; j < dimension; ++j )
        coefficients[j] = asCoordinate( primitive[j] );
      result.emplace_back( coefficients, asCoordinate( intercept / divisor ) );
    }

    /// Lifts a reduced inequality a*y <= b using y = C*(x-o).
    template <typename ReducedNormal>
    void appendLiftedFacet( AmbientHalfSpaces& result, const ReducedNormal& a,
                            InternalInteger intercept ) const
    {
      InternalPoint normal = InternalPoint::zero;
      if ( affine_lattice_basis )
        {
          const auto& lattice = *affine_lattice_basis;
          for ( Dimension i = 0; i < ReducedNormal::dimension; ++i )
            normal += a[i] * lattice.coordinateRows()[i];
          intercept += normal.dot( lattice.origin() );
        }
      else
        for ( Dimension i = 0; i < ReducedNormal::dimension; ++i )
          normal[i] = a[i];
      appendPrimitiveHalfSpace( result, normal, intercept );
    }

    /// Adds independent rows of I - B*C as equalities through the origin.
    void appendAffineEquations( AmbientHalfSpaces& result ) const
    {
      using Affine = AffineGeometry<InternalPoint>;
      const auto& lattice = *affine_lattice_basis;
      const auto rank = lattice.dimension();
      std::vector<InternalPoint> independent;
      for ( Dimension j = 0; j < dimension && independent.size() < dimension - rank; ++j )
        {
          auto normal = InternalPoint::base( j );
          for ( std::size_t i = 0; i < rank; ++i )
            normal -= lattice.basis()[i][j] * lattice.coordinateRows()[i];
          if ( ! Affine::addIfIndependent( independent, normal, 0.0 ) ) continue;
          const InternalInteger intercept = normal.dot( lattice.origin() );
          appendPrimitiveHalfSpace( result, normal, intercept );
          appendPrimitiveHalfSpace( result, -normal, -intercept );
        }
    }

    /// Converts the polytope count to the public integer return type.
    static Integer asCount( std::size_t value )
    {
      if constexpr ( std::numeric_limits<Integer>::is_bounded
                     && std::numeric_limits<Integer>::digits
                        < std::numeric_limits<std::size_t>::digits )
        if ( value > static_cast<std::size_t>( std::numeric_limits<Integer>::max() ) )
          throw std::overflow_error( "GenericLatticeConvexHull: lattice count out of range" );
      return Integer( value );
    }

    /// Checks that the requested limit fits the polytope counter.
    static std::size_t countLimit( const Integer& max )
    {
      if constexpr ( ! std::numeric_limits<Integer>::is_bounded
                     || std::numeric_limits<Integer>::digits
                        > std::numeric_limits<std::size_t>::digits )
        if ( max > Integer( std::numeric_limits<std::size_t>::max() ) )
          throw std::overflow_error( "GenericLatticeConvexHull: count limit out of range" );
      return static_cast<std::size_t>( max );
    }

    /// Builds both affine bases from the already selected simplex.
    void initializeLatticeBasis( const IndexRange& simplex )
    {
      std::vector<OutputPoint> vertices;
      vertices.reserve( simplex.size() );
      for ( const auto i : simplex ) vertices.push_back( points[i] );
      using InternalBasis = AffineBasis<InternalPoint>;
      const InternalBasis basis( vertices, InternalBasis::Type::ECHELON_REDUCED );
      affine_lattice_basis.emplace( basis );
      std::vector<OutputPoint> directions( basis.basis().size() );
      for ( Size i = 0; i < directions.size(); ++i )
        for ( Dimension j = 0; j < dimension; ++j )
          directions[i][j] = asCoordinate( basis.basis()[i][j] );
      affine_basis = AffineBasis<OutputPoint>( vertices.front(), directions,
                                               AffineBasis<OutputPoint>::Type::ECHELON_REDUCED,
                                               true );
    }

    /// Projects into Z^r for reduced hulls and uses the identity in full rank.
    template <typename ProjectedPoint>
    void projectForHull( std::vector<ProjectedPoint>& projected, const IndexRange& simplex )
    {
      projected.resize( points.size() );
      if constexpr ( ProjectedPoint::dimension == dimension )
        {
          for ( Size i = 0; i < points.size(); ++i ) projected[i] = points[i];
        }
      else
        {
          initializeLatticeBasis( simplex );
          for ( Size i = 0; i < points.size(); ++i )
            {
              const auto y = affine_lattice_basis->coordinates(
                AffineGeometry<InternalPoint>::transform( points[i] ) );
              for ( Dimension j = 0; j < ProjectedPoint::dimension; ++j )
                projected[i][j] = asCoordinate( y[j] );
            }
        }
    }

  };

  /// Overloads 'operator<<' for displaying objects of class 'GenericLatticeConvexHull'.
  ///
  /// @tparam dim the dimension of the space of processed points.
  ///
  /// @tparam TCoordinateInteger the integer type that represents
  /// coordinates of lattice points, a model of concepts::CInteger.
  ///
  /// @tparam TInternalInteger the integer type that is used for
  /// internal computations of above/below plane tests, a model of
  /// concepts::CInteger. Must be at least as precise as
  /// TCoordinateInteger.
  ///
  /// @param out the output stream where the object is written.
  /// @param object the object of class 'GenericLatticeConvexHull' to write.
  /// @return the output stream after the writing.
  template < Dimension dim,
             typename TCoordinateInteger,
             typename TInternalInteger >
  std::ostream&
  operator<< ( std::ostream & out,
               const GenericLatticeConvexHull< dim, TCoordinateInteger, TInternalInteger > & object )
  {
    object.selfDisplay( out );
    return out;
  }

} // namespace DGtal

///////////////////////////////////////////////////////////////////////////////
// Includes inline functions.
//                                                                           //
///////////////////////////////////////////////////////////////////////////////

#endif // !defined GenericLatticeConvexHull_h

#undef GenericLatticeConvexHull_RECURSES
#endif // else defined(GenericLatticeConvexHull_RECURSES)
