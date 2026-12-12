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
 * @file ConvexityHelper.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2020/12/20
 *
 * Header file for module ConvexityHelper.cpp
 *
 * This file is part of the DGtal library.
 */

#if defined(ConvexityHelper_RECURSES)
#error Recursive header files inclusion detected in ConvexityHelper.h
#else // defined(ConvexityHelper_RECURSES)
/** Prevents recursive inclusion of headers. */
#define ConvexityHelper_RECURSES

#if !defined ConvexityHelper_h
/** Prevents repeated inclusion of headers. */
#define ConvexityHelper_h

//////////////////////////////////////////////////////////////////////////////
// Inclusions
#include <iostream>
#include <optional>
#include <string>
#include <vector>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/CInteger.h"
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/kernel/UnorderedSetByBlock.h"
#include "DGtal/geometry/tools/QuickHull.h"
#include "DGtal/geometry/volumes/BoundedLatticePolytope.h"
#include "DGtal/geometry/volumes/BoundedRationalPolytope.h"
#include "DGtal/geometry/volumes/ConvexCellComplex.h"
#include "DGtal/shapes/PolygonalSurface.h"

namespace DGtal
{

  template <typename TSpace> class LatticeSetByIntervals;


    namespace detail {

    /// Indicates which integer type should be used by ConvexityHelper,
    /// depending on the integral type of each point coordinate and if
    /// computations should be guaranteed or not.
    ///
    /// @tparam TIntegerCoordinate the integral type of each point
    /// coordinate.
    ///
    /// @tparam safe when 'true' chooses the safest type for
    /// computations, otherwise it privileges speed.
    template < typename TIntegerCoordinate, bool safe >
    struct ConvexityHelperInternalInteger {
      typedef TIntegerCoordinate Type;
    };

    /// Indicates which integer type should be used by ConvexityHelper,
    /// depending on the integral type of each point coordinate and if
    /// computations should be guaranteed or not.
    ///
    /// Specialization for integer coordinate int32_t and safe computations.
    template < >
    struct ConvexityHelperInternalInteger< DGtal::int32_t, true > {
      typedef DGtal::BigInteger Type;
    };

    /// Indicates which integer type should be used by ConvexityHelper,
    /// depending on the integral type of each point coordinate and if
    /// computations should be guaranteed or not.
    ///
    /// Specialization for integer coordinate int32_t and fast computations.
    template < >
    struct ConvexityHelperInternalInteger< DGtal::int32_t, false > {
      typedef DGtal::int64_t Type;
    };

    /// Indicates which integer type should be used by ConvexityHelper,
    /// depending on the integral type of each point coordinate and if
    /// computations should be guaranteed or not.
    ///
    /// Specialization for integer coordinate int64_t and safe computations.
    template < >
    struct ConvexityHelperInternalInteger< DGtal::int64_t, true > {
      typedef DGtal::BigInteger Type;
    };

    /// Indicates which integer type should be used by ConvexityHelper,
    /// depending on the integral type of each point coordinate and if
    /// computations should be guaranteed or not.
    ///
    /// Specialization for integer coordinate int64_t and fast computations.
    template < >
    struct ConvexityHelperInternalInteger< DGtal::int64_t, false > {
      typedef DGtal::int64_t Type;
    };

    /// Indicates which integer type should be used by ConvexityHelper,
    /// depending on the integral type of each point coordinate and if
    /// computations should be guaranteed or not.
    ///
    /// Specialization for integer coordinate BigInteger.
    ///
    /// @tparam safe when 'true' chooses the safest type for
    /// computations, otherwise it privileges speed.
    template < bool safe >
    struct ConvexityHelperInternalInteger< DGtal::BigInteger, safe > {
      typedef DGtal::BigInteger Type;
    };

    }  // namespace detail

  /////////////////////////////////////////////////////////////////////////////
  // template class ConvexityHelper
  /**
     Description of template class 'ConvexityHelper' <p> \brief Aim:
     Provides a set of functions to facilitate the computation of
     convex hulls and polytopes, as well as shortcuts to build cell
     complex representing a Delaunay complex.

     @tparam dim the dimension of the space where points and further objects live.

     @tparam TInteger the integral type used to define the digital
     space, a model of concepts::CInteger. It sets the coordinate type
     of input lattice points as well as output integral convex hulls
     and lattice polytopes.

     @tparam TInternalInteger the integer type that is used for
     internal computations of above/below plane tests, a model of
     concepts::CInteger. Must be at least as precise as
     TCoordinateInteger.

     @see \ref moduleQuickHull
  */
  template < int dim,
             typename TInteger = DGtal::int32_t,
             typename TInternalInteger = DGtal::int64_t >
  struct ConvexityHelper {
    BOOST_STATIC_ASSERT( dim > 1 );
    // Integer must be a model of the concept CInteger.
    BOOST_CONCEPT_ASSERT(( concepts::CInteger<TInteger> ));
    // Integer must be a model of the concept CInteger.
    BOOST_CONCEPT_ASSERT(( concepts::CInteger<TInternalInteger> ));

    static const Dimension dimension = dim;

    typedef TInteger                         Integer;
    typedef TInternalInteger                 InternalInteger;
    typedef SpaceND< dim, Integer >          Space;
    typedef typename Space::Point            Point;
    typedef typename Space::Vector           Vector;
    typedef typename Space::RealPoint        RealPoint;
    typedef typename Space::RealVector       RealVector;
    typedef std::size_t                      Size;
    typedef std::size_t                      Index;
    typedef std::vector< Index >             IndexRange;
    typedef std::vector< Point >             PointRange;
    typedef ConvexHullIntegralKernel< dim, Integer, InternalInteger >
    LatticeConvexHullKernel;
    typedef ConvexHullRationalKernel< dim, Integer, InternalInteger >
    RealConvexHullKernel;
    typedef DelaunayIntegralKernel< dim, Integer, InternalInteger >
    LatticeDelaunayKernel;
    typedef DelaunayRationalKernel< dim, Integer, InternalInteger >
    RealDelaunayKernel;
    typedef BoundedLatticePolytope< Space >  LatticePolytope;
    typedef BoundedRationalPolytope< Space > RationalPolytope;

    // ----------------- lattice convex hull services -------------------------
  public:
    /// @name Lattice convex hull services
    /// @{

    // todo
    // static
    // std::tuple< IndexRange, std::vector< IndexRange >, PointRange, Dimension >

    /// Computes the closed convex hull as a bounded lattice polytope
    /// in ambient coordinates, including hulls of reduced affine dimension.
    /// In 2D the same selection as computeConvexHullVertices supplies the
    /// ordered boundary. Its edge constraints and bounding box suffice for
    /// axis-aligned Minkowski sums, even when these sums were not requested.
    /// In 3D the bounding box selects direct QuickHull, sorted slices or
    /// a grid of line extrema followed by slice scans and QuickHull.
    /// See @ref dgtal_quickhull_selection for the selection rules.
    /// @throws std::overflow_error if a primitive planar constraint does not
    /// fit the polytope integer type.
    ///
    /// @param[in] input_points the range of input lattice points.
    /// @param[in] remove_duplicates set to true if the input has duplicates.
    /// @param[in] make_minkowski_summable requests additional constraints
    /// for axis-aligned Minkowski sums where supported. Query
    /// BoundedLatticePolytope::canBeSummed before performing these sums.
    ///
    /// @return the ambient H-representation, or an empty polytope on
    /// empty input or hull computation failure.
    static
    LatticePolytope
    computeLatticePolytope( const PointRange& input_points,
                            bool remove_duplicates = true,
                            bool make_minkowski_summable = false );

    /// Computes the ambient lattice polytope from the two global extrema
    /// of each nonempty line of an interval set. The extrema are distinct
    /// and generate the same convex hull as the complete input.
    /// @tparam TSpace the space of the interval set, with the helper's point type.
    /// @param[in] input_points the interval set.
    /// @param[in] make_minkowski_summable requests additional constraints
    /// for axis-aligned Minkowski sums where supported.
    /// @return the ambient H-representation, or an empty polytope on
    /// empty input or hull computation failure.
    template <typename TSpace>
    static LatticePolytope
    computeLatticePolytope( const LatticeSetByIntervals<TSpace>& input_points,
                            bool make_minkowski_summable = false );

    /// Returns the distinct hull vertices, including lower-dimensional cases.
    /// In 2D Andrew's scan follows line reduction or lexicographic sorting.
    /// The cycle starts at the lexicographic minimum and runs counterclockwise.
    /// In 3D the bounding box selects direct QuickHull, sorted slices or
    /// a grid of line extrema followed by slice scans and QuickHull.
    /// See @ref dgtal_quickhull_selection for the selection rules.
    /// @param input_points Input lattice points.
    /// @param remove_duplicates Enable deduplication for QuickHull in higher
    /// dimensions. The planar scan always handles duplicates.
    /// @return Hull vertices, or an empty range on empty input or failure.
    static
    PointRange
    computeConvexHullVertices( const PointRange& input_points,
                               bool remove_duplicates = true );


    /// Computes the ambient hull vertices using only the two global extrema
    /// of each nonempty line of an interval set.
    /// @tparam TSpace the space of the interval set, with the helper's point type.
    /// @param[in] input_points the interval set.
    /// @return the hull vertices, or an empty range on empty input or failure.
    template <typename TSpace>
    static PointRange
    computeConvexHullVertices( const LatticeSetByIntervals<TSpace>& input_points );

    /// Computes the 2D hull in a single coordinate slice, retaining the
    /// original ambient coordinates. Returns vertices in counterclockwise
    /// order in (x,y), beginning at the lexicographic minimum in that plane.
    /// Empty inputs, singletons and segments produce zero, one and two points.
    /// @param input_points The points in a single slice.
    /// @param x,y The two varying coordinates.
    /// @throws std::invalid_argument for invalid axes or distinct slices.
    static PointRange computeConvexHull2D( const PointRange& input_points,
                                           Dimension x = 0, Dimension y = 1 )
      requires (dim >= 2);

    /// Keeps the hull vertices of each coordinate slice. Coordinates other
    /// than x and y form the slice key. The union of the returned points
    /// generates the same ambient convex hull as the input.
    /// @param input_points A point cloud, possibly with duplicates.
    /// @param x,y Distinct valid axes spanning the slices.
    static PointRange convexHullSliceCandidates( const PointRange& input_points,
                                                 Dimension x = 0, Dimension y = 1 )
      requires (dim >= 2);

    /// Computes slice candidates from packed rows without enumerating their
    /// points. One axis is the packing axis. By default the other is the
    /// widest transverse axis (ties use the lowest axis index).
    /// @tparam TSpace The interval set space, with the helper's point type.
    /// @param input_points The packed point cloud.
    template <typename TSpace>
    static PointRange convexHullSliceCandidates( const LatticeSetByIntervals<TSpace>& input_points )
      requires (dim >= 2);

    /// Computes slice candidates from packed rows with an explicit second axis.
    /// @tparam TSpace The interval set space, with the helper's point type.
    /// @param input_points The packed point cloud.
    /// @param transverse The slicing axis other than the packing axis.
    template <typename TSpace>
    static PointRange convexHullSliceCandidates( const LatticeSetByIntervals<TSpace>& input_points,
                                                 Dimension transverse )
      requires (dim >= 2);

    /// Computes global hull vertices after planar slice reduction.
    /// In dimension 2 the planar scan already gives the final vertices.
    /// @param input_points A point cloud, possibly with duplicates.
    /// @param x,y Distinct valid axes spanning the slices.
    static PointRange computeConvexHullVerticesBySlices( const PointRange& input_points,
                                                         Dimension x = 0, Dimension y = 1 )
      requires (dim >= 2);

    /// Computes global hull vertices from an interval set using the packing
    /// axis and the widest transverse axis for the planar reduction.
    /// @tparam TSpace The interval set space, with the helper's point type.
    /// @param input_points The packed point cloud.
    template <typename TSpace>
    static PointRange computeConvexHullVerticesBySlices( const LatticeSetByIntervals<TSpace>& input_points )
      requires (dim >= 2);

    /// Reduces the input by scanning the extreme occupied bits of each
    /// block and taking their hull within each coordinate slice.
    /// @tparam TWord The word type of the standard DGtal::Splitter.
    /// @tparam THash,TEqual,TAllocator The block map policies.
    /// @param input_points A block set using the standard axial splitter.
    /// @param transverse The other slicing axis. If absent, uses the widest
    /// axis transverse to the word packing axis (axis 0).
    /// @throws std::invalid_argument if the specified axis is invalid.
    template <typename TWord, typename THash, typename TEqual, typename TAllocator>
    static PointRange convexHullSliceCandidates(
      const UnorderedSetByBlock<Point, Splitter<Point, TWord>, THash, TEqual, TAllocator>& input_points,
      std::optional<Dimension> transverse = std::nullopt )
      requires (dim >= 2);

    /// Computes the global hull vertices from an axial block set.
    /// @tparam TWord The word type of the standard DGtal::Splitter.
    /// @tparam THash,TEqual,TAllocator The block map policies.
    /// @param input_points A block set using the standard axial splitter.
    /// @param transverse The other slicing axis, or no value for automatic selection.
    template <typename TWord, typename THash, typename TEqual, typename TAllocator>
    static PointRange computeConvexHullVerticesBySlices(
      const UnorderedSetByBlock<Point, Splitter<Point, TWord>, THash, TEqual, TAllocator>& input_points,
      std::optional<Dimension> transverse = std::nullopt )
      requires (dim >= 2);

    /// Extract the indexed boundary of a full-dimensional lattice hull.
    /// In 2D consecutive extreme vertices define oriented edges. In 3D
    /// automatic slice selection may reduce the input before QuickHull.
    /// In higher dimensions QuickHull processes the original input.
    /// @param[out] vertices Positions of extreme points.
    /// @param[out] faces Vertex indices per geometric facet (cyclic in 3D).
    /// @param[in] input_points Lattice points, distinct if deduplication is off.
    /// @param[in] remove_duplicates Permit duplicate input points.
    /// @param[out] neighbors Optional facet indices across ridges, in no
    /// particular order. Entry i corresponds to faces[i].
    /// @return True on success. Outputs are empty on failure, including
    /// lower affine rank. Output ranges must be distinct from the input.
    static bool computeConvexHullFacets(
      PointRange& vertices, std::vector<IndexRange>& faces,
      const PointRange& input_points, bool remove_duplicates = true,
      std::vector<IndexRange>* neighbors = nullptr );

    /// Computes a surface mesh representation of the boundary of the
    /// convex hull of the given lattice points.
    ///
    /// @note Since it builds a surface, this method is thus 3D.
    ///
    /// @tparam TSurfaceMesh any model of surface that can be
    /// initialized with a range of input positions (cast as real
    /// coordinates) and a range of index ranges giving for each face
    /// its range of incident vertices. For instance, you may use
    /// class SurfaceMesh.
    ///
    /// @param[out] mesh the output surface mesh that represents the
    /// boundary of the convex hull of the given range of points.
    ///
    /// @param[in] input_points the range of input lattice points.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return 'true' if the input points were full dimensional and
    /// the output mesh is correct, otherwise return 'false'.
    template < typename TSurfaceMesh >
    static
    bool
    computeConvexHullBoundary( TSurfaceMesh&               mesh,
                               const PointRange& input_points,
                               bool remove_duplicates = true );

    /// Computes a polygonal surface representation of the boundary of the
    /// convex hull of the given lattice points.
    ///
    /// @note Since it builds a surface, this method is thus 3D.
    ///
    /// @param[out] polysurf the output polygonal surface that
    /// represents the boundary of the convex hull of the given range
    /// of points. Its euler characteristic should be 0 in even
    /// dimension, 2 in odd dimension.
    ///
    /// @param[in] input_points the range of input lattice points.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return 'true' if the input points were full dimensional and
    /// the output surface is correct, otherwise return 'false'.
    static
    bool
    computeConvexHullBoundary( PolygonalSurface< Point >&  polysurf,
                               const PointRange& input_points,
                               bool remove_duplicates = true );

    /// Computes a cell complex representing the convex hull of the
    /// given lattice points, formed of one maximal dimension cell and
    /// as many cells of codimension 1 as the number of facets of the
    /// convex hull.
    ///
    /// @param[out] cell_complex the output cell complex that
    /// represents the convex hull of the given lattice points.
    ///
    /// @param[in] input_points the range of input lattice points.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return 'true' if the input points were full dimensional and
    /// the output complex is correct, otherwise return 'false'.
    static
    bool
    computeConvexHullCellComplex( ConvexCellComplex< Point >& cell_complex,
                                  const PointRange& input_points,
                                  bool remove_duplicates = true );

    /// Computes the lattice polytope enclosing a range of at most
    /// dimension+1 distinct points.
    ///
    /// @note Called internally by ConvexityHelper::computeLatticePolytope.
    ///
    /// @note This function works for arbitrary full dimensional
    /// simplex. If the set of points is not full dimensional, it is
    /// able to build a non full dimensional simplex for dimensions <=
    /// 3.
    ///
    /// @param input_points a range of points, with at most
    /// dimension+1 distinct points.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return the tightiest bounded lattice polytope
    /// (i.e. H-representation) including the given range of points,
    /// or an empty polytope if the given range of points was not full
    /// dimensional and dimension was greater than 3.
    static
    LatticePolytope
    computeSimplex( const PointRange& input_points,
                    bool remove_duplicates = true );

    /// Compatibility entry point for building an ambient half-space representation.
    /// Uses the saturated affine coordinates of GenericLatticeConvexHull
    /// and supports arbitrary affine rank.
    /// @param[in] input_points the input points. The reference is kept
    /// for compatibility and the points are not modified.
    /// @return the closed hull, or an empty polytope on empty input or failure.
    /// @deprecated Use ConvexityHelper::computeLatticePolytope.
    [[deprecated("Use computeLatticePolytope instead")]]
    static
    LatticePolytope
    computeDegeneratedLatticePolytope( PointRange& input_points );

    /// Compatibility entry point for computeConvexHullVertices.
    /// @param[in] input_points the points, left unchanged.
    /// @return the vertices of the convex hull, at any affine rank.
    /// @deprecated Use ConvexityHelper::computeConvexHullVertices.
    [[deprecated("Use computeConvexHullVertices instead")]]
    static
    PointRange
    computeDegeneratedConvexHullVertices( PointRange& input_points );

    /// Computes the closed triangle, including its segment and point degeneracies
    /// in any ambient dimension of at least two.
    /// @param a First lattice vertex.
    /// @param b Second lattice vertex.
    /// @param c Third lattice vertex.
    /// @param make_minkowski_summable Include supports for coordinate segment sums.
    /// @return The closed convex hull in ambient coordinates.
    /// @throws std::overflow_error if a primitive constraint cannot be stored.
    /// @see @ref hc_polytopes
    static LatticePolytope
    computeTriangle( const Point& a, const Point& b, const Point& c,
                     bool make_minkowski_summable = false );

    /// Computes the triangle without its edges and vertices
    /// in any ambient dimension of at least two.
    /// @param a First lattice vertex.
    /// @param b Second lattice vertex.
    /// @param c Third lattice vertex.
    /// @param make_minkowski_summable Include supports for coordinate segment sums.
    /// @return A polytope with strict boundary constraints. Affinely dependent
    /// inputs return the default invalid polytope. A valid open polytope
    /// may contain no lattice points.
    /// @throws std::overflow_error if a primitive constraint cannot be stored.
    /// @see @ref hc_polytopes
    static LatticePolytope
    computeOpenTriangle( const Point& a, const Point& b, const Point& c,
                     bool make_minkowski_summable = false );

    /// Computes the summable closed segment, including a singleton
    /// in any ambient dimension of at least two.
    /// @param a First lattice vertex.
    /// @param b Second lattice vertex.
    /// @return The closed convex hull in ambient coordinates.
    /// @throws std::overflow_error if a primitive constraint cannot be stored.
    /// @see @ref hc_polytopes
    static LatticePolytope
    computeSegment( const Point& a, const Point& b );

    /// Computes the segment without its endpoints
    /// in any ambient dimension of at least two.
    /// @param a First lattice vertex.
    /// @param b Second lattice vertex.
    /// @return A polytope with strict boundary constraints. Affinely dependent
    /// inputs return the default invalid polytope. A valid open polytope
    /// may contain no lattice points.
    /// @throws std::overflow_error if a primitive constraint cannot be stored.
    /// @see @ref hc_polytopes
    static LatticePolytope
    computeOpenSegment( const Point& a, const Point& b );

    /// @deprecated Use computeTriangle in every dimension.
    [[deprecated("Use computeTriangle instead")]]
    static LatticePolytope
    compute3DTriangle(const Point& a, const Point& b, const Point& c, bool summable=false)
    { return computeTriangle(a,b,c,summable); }

    /// @deprecated Use computeOpenTriangle in every dimension.
    [[deprecated("Use computeOpenTriangle instead")]]
    static LatticePolytope
    compute3DOpenTriangle(const Point& a, const Point& b, const Point& c, bool summable=false)
    { return computeOpenTriangle(a,b,c,summable); }

    /// @deprecated Use computeTriangle in every dimension.
    [[deprecated("Use computeTriangle instead")]]
    static LatticePolytope
    computeDegeneratedTriangle(const Point& a, const Point& b, const Point& c)
    { return computeTriangle(a,b,c,true); }

    /// @}

    // ----------------- lattice Delaunay services -------------------------
  public:
    /// @name Lattice Delaunay services
    /// @{

    /// Computes the Delaunay cell complex associated to the given
    /// range of input points.
    ///
    /// @param[out] cell_complex the output cell complex that
    /// represents the Delaunay complex of the given lattice points.
    ///
    /// @param[in] input_points the range of input lattice points.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return 'true' if the input points were full dimensional and
    /// the output complex is correct, otherwise return 'false'.
    ///
    /// @note The Delaunay cell complex may not be simplicial if some
    /// points are cospherical.
    static
    bool
    computeDelaunayCellComplex( ConvexCellComplex< Point >& cell_complex,
                                const PointRange& input_points,
                                bool remove_duplicates = true );

    /// @}

    // ----------------- rational convex hull services -------------------------
  public:
    /// @name Rational convex hull services
    /// @{

    /// Computes and returns a halfspace representation of the tightiest rational
    /// polytope enclosing all the given input real points.
    ///
    /// @param[in] input_points the range of input real points.
    ///
    /// @param[in] denominator the denominator used in all rational
    /// approximations of points with real value coordinates, the
    /// higher the more precise.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @param[in] make_minkowski_summable Other constraints are added
    /// so that we can perform axis aligned Minkowski sums on this
    /// polytope. Useful for checking full convexity (see
    /// moduleDigitalConvexity).
    ///
    /// @return the tightiest bounded lattice polytope
    /// (i.e. H-representation) including the given range of points,
    /// or an empty polytope if the given range of points was not full
    /// dimensional.
    static
    RationalPolytope
    computeRationalPolytope( const std::vector< RealPoint >& input_points,
                             Integer denominator,
                             bool remove_duplicates = true,
                             bool make_minkowski_summable = false );

    /// Computes a surface mesh representation of the boundary of the
    /// rational polytope that approximates the convex hull of the given real points.
    ///
    /// @note Since it builds a surface, this method is thus 3D.
    ///
    /// @tparam TSurfaceMesh any model of surface that can be
    /// initialized with a range of input positions (cast as real
    /// coordinates) and a range of index ranges giving for each face
    /// its range of incident vertices. For instance, you may use
    /// class SurfaceMesh.
    ///
    /// @param[out] mesh the output surface mesh that represents the
    /// boundary of the convex hull of the given range of points.
    ///
    /// @param[in] input_points the range of input real points.
    ///
    /// @param[in] precision the scaling factor that is used to
    /// multiply each real coordinate before rounding it to an
    /// integer, a kind of common denominator if you think of the
    /// result as a rational number.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return 'true' if the input points were full dimensional and
    /// the output mesh is correct, otherwise return 'false'.
    template < typename TSurfaceMesh >
    static
    bool
    computeConvexHullBoundary( TSurfaceMesh&               mesh,
                               const std::vector< RealPoint >& input_points,
                               double precision = 1024.0,
                               bool remove_duplicates = true );

    /// Computes a polygonal surface representation of the boundary of the
    /// rational polytope that approximates the convex hull of the given real points.
    ///
    /// @note Since it builds a surface, this method is thus 3D.
    ///
    /// @param[out] polysurf the output polygonal surface mesh that represents the
    /// boundary of the convex hull of the given range of points.
    ///
    /// @param[in] input_points the range of input real points.
    ///
    /// @param[in] precision the scaling factor that is used to
    /// multiply each real coordinate before rounding it to an
    /// integer, a kind of common denominator if you think of the
    /// result as a rational number.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return 'true' if the input points were full dimensional and
    /// the output mesh is correct, otherwise return 'false'.
    static
    bool
    computeConvexHullBoundary( PolygonalSurface< RealPoint > & polysurf,
                               const std::vector< RealPoint >& input_points,
                               double precision = 1024.0,
                               bool remove_duplicates = true );

    /// Computes a cell complex representing the convex hull of the
    /// given real points, formed of one maximal dimension cell and
    /// as many cells of codimension 1 as the number of facets of the
    /// convex hull.
    ///
    /// @param[out] cell_complex the output cell complex that
    /// represents the convex hull of the given real points.
    ///
    /// @param[in] input_points the range of input real points.
    ///
    /// @param[in] precision the scaling factor that is used to
    /// multiply each real coordinate before rounding it to an
    /// integer, a kind of common denominator if you think of the
    /// result as a rational number.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return 'true' if the input points were full dimensional and
    /// the output complex is correct, otherwise return 'false'.
    static
    bool
    computeConvexHullCellComplex( ConvexCellComplex< RealPoint >& cell_complex,
                                  const std::vector< RealPoint >& input_points,
                                  double precision = 1024.0,
                                  bool remove_duplicates = true );

    /// @}


    // ----------------- real Delaunay services -------------------------
  public:
    /// @name Real Delaunay services
    /// @{

    /// Computes the Delaunay cell complex associated to the given
    /// range of input real points.
    ///
    /// @param[out] cell_complex the output cell complex that
    /// represents the Delaunay complex of the given lattice points.
    ///
    /// @param[in] input_points the range of input real points.
    ///
    /// @param[in] precision the scaling factor that is used to
    /// multiply each real coordinate before rounding it to an
    /// integer, a kind of common denominator if you think of the
    /// result as a rational number.
    ///
    /// @param[in] remove_duplicates should be set to 'true' if the
    /// input data has duplicates.
    ///
    /// @return 'true' if the input points were full dimensional and
    /// the output complex is correct, otherwise return 'false'.
    ///
    /// @note The Delaunay cell complex may not be simplicial if some
    /// points are cospherical.
    static
    bool
    computeDelaunayCellComplex( ConvexCellComplex< RealPoint >& cell_complex,
                                const std::vector< RealPoint >& input_points,
                                double precision = 1024.0,
                                bool remove_duplicates = true );

    /// @}

    // ----------------- utility services -------------------------
  public:
    /// @name Utility services
    /// @{

    /// @tparam QHull any QuickHull concrete type.
    /// @param[in] hull a computed QuickHull object
    ///
    /// @param[out] cell_vertices the vector giving for each cell the
    /// indices of its vertices.
    ///
    /// @param[out] r2f the map giving for each ridge (i.e. the pair
    /// of cells defining each face) the index of its corresponding
    /// face.
    ///
    /// @param[out] face_vertices the vector giving for each face the
    /// indices of its vertices.
    ///
    /// @pre `hull.status() >= Status::VerticesCompleted` and
    /// `hull.status() <= Status::AllCompleted`
    template < typename QHull >
    static
    void
    computeFacetAndRidgeVertices( const QHull& hull,
                                  std::vector< IndexRange >& cell_vertices,
                                  std::map< typename QHull::Ridge, Index >& r2f,
                                  std::vector< IndexRange >& face_vertices );

    /// @}

  private:
    /// Final hull stages. Explicit slice calls also use these to avoid
    /// selecting a second reduction on the already reduced candidates.
    static PointRange directVertices( const PointRange&, bool );
    static LatticePolytope directPolytope( const PointRange&, bool, bool );

    /// @param[in] cycle Distinct planar hull vertices in counterclockwise order.
    /// @return Closed intersection of the bounding box and edge half-planes.
    static LatticePolytope planarPolytope( const PointRange& cycle ) requires (dim == 2);

    /// Builds the ambient representation for a reduced-rank hull,
    /// preserving the specialized summable segment representations.
    /// @param[in] input_points the input lattice points.
    /// @return the closed hull, or an empty polytope on empty input or failure.
    /// @param[in] simplex a known maximal simplex in input indices, or null.
    static LatticePolytope computeReducedLatticePolytope(
      const PointRange& input_points, const IndexRange* simplex = nullptr );

  }; // class ConvexityHelper


} // namespace DGtal

///////////////////////////////////////////////////////////////////////////////
// Includes inline functions.
#include "ConvexityHelper.ih"

//                                                                           //
///////////////////////////////////////////////////////////////////////////////

#endif // !defined ConvexityHelper_h

#undef ConvexityHelper_RECURSES
#endif // else defined(ConvexityHelper_RECURSES)
