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

// Interval implementation of the peeling criteria of Jacques-Olivier Lachaud.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <type_traits>
#include <stdexcept>
#include <vector>
#include "DGtal/kernel/domains/HyperRectDomain.h"
#include "DGtal/kernel/LatticeSetByIntervals.h"
#include "DGtal/geometry/volumes/ConvexityHelper.h"
#include "DGtal/geometry/volumes/BoundedLatticePolytopeCounter.h"

/// @file EnvelopeByIntervalPeeling.h
namespace DGtal
{
  namespace detail::interval_peeling
  {

    /// Return all vertices, including for embedded lower-dimensional hulls.
    /// @tparam Space Ambient lattice space.
    /// @tparam Internal Integer type for convex hull calculations.
    /// @param set Packed point set.
    /// @return Its distinct convex hull vertices.
    template <class Space, class Internal>
    auto vertices( const LatticeSetByIntervals<Space> & set )
    {
      if constexpr ( Space::dimension == 1 )
        return set.extremaAlongAxis();
      else
        return ConvexityHelper<Space::dimension, typename Space::Integer,
                               Internal>::computeConvexHullVertices( set );
    }

    /// Project a point onto the remaining coordinate axes.
    /// @tparam LowerPoint Result point type in one fewer dimension.
    /// @tparam Point Ambient point type.
    /// @param p Point to project.
    /// @param axis Valid coordinate index to drop.
    /// @return Remaining coordinates in their original order.
    template <class LowerPoint, class Point>
    LowerPoint dropAxis( const Point & p, Dimension axis )
    {
      LowerPoint q;
      for ( Dimension i = 0, j = 0; i < Point::dimension; ++i )
        if ( i != axis )
          q[ j++ ] = p[ i ];
      return q;
    }

    /// Project complete fibres. If the packing axis survives, unite their
    /// intervals. If it disappears, each nonempty fibre contributes one point.
    /// @tparam LowerSpace Space in one fewer dimension.
    /// @tparam Space Ambient lattice space.
    /// @param set Packed point set.
    /// @param i Valid coordinate index to omit.
    /// @return The projected set, with coincident images merged.
    template <class LowerSpace, class Space>
    auto project( const LatticeSetByIntervals<Space> & set, Dimension i )
    {
      using LowerSet = LatticeSetByIntervals<LowerSpace>;
      using Q        = typename LowerSpace::Point;
      const auto a   = set.axis();
      LowerSet result( a == i ? 0 : a - ( i < a ) );
      if ( a == i )
      {
        for ( const auto & entry : set.data() )
          result.insert( dropAxis<Q>( entry.first, i ) );
      }
      else
      {
        typename LowerSet::Container rows;
        for ( const auto & [ key, intervals ] : set.data() )
          rows[ dropAxis<Q>( key, i ) ].add( intervals );
        for ( auto & [ key, row ] : rows )
          result.setRow( key, std::move( row ) );
      }
      return result;
    }

    /// Retain a projection and its hull while its point set is unchanged.
    /// @tparam Space Ambient lattice space.
    /// @tparam Internal Integer type for convex hull calculations.
    template <class Space, class Internal>
    struct Node
    {
      using Point                  = typename Space::Point;
      using Set                    = LatticeSetByIntervals<Space>;
      static constexpr Dimension d = Space::dimension;
      using Lower                  = SpaceND<d - 1, typename Space::Integer>;
      using Child = std::conditional_t<( d > 1 ), Node<Lower, Internal>, int>;

      /// Current point set at this node.
      Set rows;
      /// Sorted hull vertices, populated on demand.
      std::optional<std::vector<Point>> cachedVertices;
      /// Child i represents projection along axis i, materialized on demand.
      std::vector<Child> children;

      /// Compute the hull on first use and after invalidation.
      /// @return Reference to the sorted vertices, valid until the cache is
      /// invalidated.
      const std::vector<Point> & hull()
      {
        if ( !cachedVertices )
        {
          cachedVertices = vertices<Space, Internal>( rows );
          std::sort( cachedVertices->begin(), cachedVertices->end() );
        }
        return *cachedVertices;
      }

      /// A neighbour preserves the projected point. Otherwise the projection
      /// must itself admit removal. Decreasing indices avoid repeated axes.
      /// @param p Candidate point in the current set. The caller checks ambient
      /// extremality separately.
      /// @param k Exclusive upper bound on the axes examined at this node.
      /// @return Whether all required projected vertices can be deleted.
      /// @param lifted If supplied, set when p has a singleton fibre.
      /// @param test Optional projected extremality test for the forward pass.
      template <class Test = std::nullptr_t>
      bool projectionsPermit( const Point & p, Dimension k,
                              bool * lifted = nullptr, Test test = nullptr )
      {
        if constexpr ( d > 1 )
        {
          for ( Dimension i = 0; i < k; ++i )
          {
            auto unit = Point::base( i );
            if ( rows.contains( p - unit ) || rows.contains( p + unit ) )
              continue;
            if ( children.empty() )
              children.resize( k );
            auto & child = children[ i ];
            if ( child.rows.empty() )
              child.rows = project<Lower>( rows, i );
            auto q = dropAxis<typename Lower::Point>( p, i );
            if ( lifted )
              *lifted = true;
            if constexpr ( std::is_same_v<Test, std::nullptr_t> )
            {
              const auto & v = child.hull();
              if ( !std::binary_search( v.begin(), v.end(), q ) )
                return false;
            }
            else if ( !test( child, i, q ) )
              return false;
            if ( !child.projectionsPermit( q, i ) )
              return false;
          }
        }
        return true;
      }

      /// Remove p and propagate the deletion only through cached projections
      /// that lose their last preimage. Full convexity makes each fibre
      /// contiguous.
      /// @param p Current vertex whose deletion has already been accepted.
      void eraseVertex( const Point & p )
      {
        rows.erase( p );
        cachedVertices.reset();
        if constexpr ( d > 1 )
        {
          for ( Dimension i = 0; i < children.size(); ++i )
          {
            auto & child = children[ i ];
            if ( child.rows.empty() )
              continue;
            auto unit = Point::base( i );
            if ( !rows.contains( p - unit ) && !rows.contains( p + unit ) )
              child.eraseVertex( dropAxis<typename Lower::Point>( p, i ) );
          }
        }
      }
    };
  } // namespace detail::interval_peeling

  /// Fully convex peeling with packed rows. Uses the same parallel deletion
  /// criterion as EnvelopeByPeeling. The make() driver adds distance priority.
  /// As in the reference implementation, all geometric intermediates must fit
  /// in the chosen integer types. Intended for dimension >= 2.
  /// Input points are protected. A nonempty fibre of the current fully convex
  /// envelope occupies one interval, and deleting a vertex can only shorten it
  /// or remove a singleton fibre.
  /// @tparam Space Ambient lattice space.
  /// @tparam Internal Integer type for convex hull calculations.
  template <class Space, class Internal = DGtal::int64_t>
  class EnvelopeByIntervalPeeling
  {
    public:
    using Point                  = typename Space::Point;
    using Integer                = typename Space::Integer;
    using PointRange             = std::vector<Point>;
    using Set                    = LatticeSetByIntervals<Space>;
    static constexpr Dimension d = Space::dimension;
    static_assert( d >= 2 );

    /// Construct an empty envelope.
    EnvelopeByIntervalPeeling() = default;
    /// Initialize the protected input and the cube-dilated hull.
    /// @param x Input points, possibly empty or repeated.
    explicit EnvelopeByIntervalPeeling( const PointRange & x )
    {
      init( x );
    }
    /// Construct the initial envelope from a point range.
    /// @tparam It Iterator over lattice points.
    /// @param b First point (included).
    /// @param e End of the point range (excluded).
    template <class It>
    EnvelopeByIntervalPeeling( It b, It e )
    {
      init( b, e );
    }
    /// Replace the input and rebuild the initial envelope.
    /// @param x Input points, possibly empty or repeated.
    void init( const PointRange & x )
    {
      init( x.begin(), x.end() );
    }

    /// Initialize from the lattice points of conv(X) + [-1/2,1/2]^d.
    /// @tparam It Iterator over lattice points.
    /// @param b First point (included).
    /// @param e End of the point range (excluded).
    /// @post Earlier projections are discarded and the initial cube-dilated
    /// hull is ready for peeling.
    template <class It>
    void init( It b, It e )
    {
      PointRange x( b, e );
      std::sort( x.begin(), x.end() );
      x.erase( std::unique( x.begin(), x.end() ), x.end() );
      Set packed = computeCubeDilatedHullRows( x );
      facetNormals.clear();
      input     = std::move( x );
      root      = {};
      root.rows = std::move( packed );
    }
    /// @return Read-only reference to the sorted, distinct protected input
    /// points.
    const PointRange & inputPoints() const
    {
      return input;
    }
    /// @return Read-only view of the current packed envelope. Subsequent passes
    /// update its rows.
    const Set & envelopeIntervals() const
    {
      return root.rows;
    }
    /// @param p Query point.
    /// @return Whether p is protected by the input.
    bool isInInput( const Point & p ) const
    {
      return std::binary_search( input.begin(), input.end(), p );
    }
    /// @param p Query point.
    /// @return Whether p is in the current envelope.
    bool isInEnvelope( const Point & p ) const
    {
      return root.rows.contains( p );
    }
    /// @return A new vector of the current envelope points in lexicographic
    /// order.
    PointRange envelopePoints() const
    {
      auto r = root.rows.toPointRange();
      std::sort( r.begin(), r.end() );
      return r;
    }

    private:
    /// Integral normals of the final parallel hull for long tangent directions.
    using FacetNormal = std::array<std::int64_t, d>;
    /// Same input reduction as ConvexityHelper::computeConvexHullVertices.
    /// Keep the hull alive until parallelPeeling() has decided whether to stop.
    std::size_t parallelPeelingWithFacets()
    {
      static_assert( d == 3 || d == 4 );
      if ( root.cachedVertices || root.rows.empty() )
        return parallelPeeling();
      facetNormals.clear();
      auto points = root.rows.extremaAlongAxis();
      if constexpr ( d == 3 )
        points = detail::LatticeConvexHullBySlices<Point>::spatialExtrema(
        points, root.rows.axis() );
      using H = QuickHull<
      typename ConvexityHelper<d, Integer, Internal>::LatticeConvexHullKernel>;
      H hull;
      auto finish = [ & ]( PointRange & v, auto exportNormals )
      {
        std::sort( v.begin(), v.end() );
        root.cachedVertices = std::move( v );
        auto removed        = parallelPeeling();
        if ( !removed )
        {
          exportNormals();
        }
        return removed;
      };
      auto save = [ & ]( const auto & n )
      {
        FacetNormal row{};
        for ( Dimension j = 0; j < d; ++j )
        {
          // The hull is contained in the original doubled-coordinate domain.
          // This cap keeps both support differences and all dot products in
          // int64.
          if ( n[ j ] < -1000000000 || n[ j ] > 1000000000 )
            return;
          row[ j ] = static_cast<std::int64_t>( n[ j ] );
        }
        facetNormals.push_back( row );
      };
      if ( hull.setInput( points, false ) &&
           hull.computeConvexHull( H::Status::VerticesCompleted ) )
      {
        PointRange v;
        hull.getVertexPositions( v );
        return finish( v,
                       [ & ]
                       {
                         std::vector<typename H::HalfSpace> hs;
                         hull.getFacetHalfSpaces( hs );
                         facetNormals.reserve( hs.size() );
                         for ( const auto & h : hs )
                           save( h.internalNormal() );
                       } );
      }
      if ( hull.status() != H::Status::NotFullDimensional )
        throw std::runtime_error( "parallel hull computation failed" );
      using Reduced = GenericLatticeConvexHull<d, Integer, Internal>;
      Reduced reduced;
      bool ok;
      if ( const auto & simplex = hull.affineSimplex(); simplex )
      {
        std::vector<std::size_t> original;
        for ( auto j : *simplex )
          original.push_back( hull.comp2input[ j ] );
        ok = reduced.compute( points, original );
      }
      else
        ok = reduced.compute( points );
      if ( !ok )
        throw std::runtime_error( "reduced hull computation failed" );
      auto v = reduced.positions;
      return finish( v,
                     [ & ]
                     {
                       typename Reduced::AmbientHalfSpaces hs;
                       try
                       {
                         if ( reduced.getAmbientHalfSpaces( hs ) )
                           for ( const auto & h : hs )
                             save( h.N );
                       }
                       catch ( const std::overflow_error & )
                       {
                         facetNormals.clear();
                       }
                     } );
    }

    public:
    /// Select all unprotected hull vertices having a nonvertex neighbour along
    /// each axis. A neighbour may be on either side. Apply the deletions
    /// together, so each witness survives the pass.
    /// @return Number removed, or zero when this criterion admits no further
    /// deletion.
    std::size_t parallelPeeling()
    {
      const auto & v = root.hull();
      auto survives  = [ & ]( const Point & p )
      {
        return root.rows.contains( p ) &&
               !std::binary_search( v.begin(), v.end(), p );
      };
      PointRange deleted;
      for ( const auto & p : v )
      {
        if ( isInInput( p ) )
          continue;
        Dimension i = 0;
        for ( ; i < d; ++i )
        {
          auto unit = Point::base( i );
          if ( !survives( p + unit ) && !survives( p - unit ) )
            break;
        }
        if ( i == d )
          deleted.push_back( p );
      }
      // Each parallel deletion has a surviving neighbour along every axis.
      // All cached projections therefore remain valid.
      for ( const auto & p : deleted )
        root.rows.erase( p );
      if ( !deleted.empty() )
        root.cachedVertices.reset();
      return deleted.size();
    }

    /// Remove the first admissible vertex in comparator order.
    /// @tparam Compare Strict weak ordering on points.
    /// @param cmp Vertex priority, lexicographic by default.
    /// @return One if a point was removed, otherwise zero.
    template <class Compare = std::less<Point>>
    std::size_t sequentialPeeling( const Compare & cmp = Compare() )
    {
      return sequentialPeeling( cmp, nullptr );
    }

    /// Remove a single vertex and optionally report it to the caller.
    /// @tparam Compare Strict weak ordering of the candidate vertices.
    /// @param cmp Vertex priority.
    /// @param[out] removed Optional output, written only on successful removal.
    /// @return Number of committed deletions (zero or one).
    template <class Compare>
    std::size_t sequentialPeeling( const Compare & cmp, Point * removed )
    {
      auto v = root.hull();
      if constexpr ( !std::is_same_v<Compare, std::less<Point>> )
        std::stable_sort( v.begin(), v.end(), cmp );
      for ( const auto & p : v )
      {
        if ( !isInInput( p ) && root.projectionsPermit( p, d ) )
        {
          if ( removed )
            *removed = p;
          root.eraseVertex( p );
          return 1;
        }
      }
      return 0;
    }
    /// Use decreasing distance to the initial convex hull. Break ties with
    /// @a cmp, then lexicographically. Return the result in natural point
    /// order.
    /// @param b Beginning of the input range.
    /// @param e End of the input range.
    /// @param cmp Strict weak ordering of points at the same distance.
    /// @param forward Use local extremality tests and reusable certificates.
    template <class It, class Compare = std::less<Point>>
    static PointRange make( It b, It e, const Compare & cmp = {},
                            bool forward = false );

    /// Use tangent combinations when at least this many points remain
    /// after parallel peeling. This heuristic never affects the result.
    static constexpr std::size_t tangentThreshold = 512;

    private:
    /// Visit the fixed candidate order, reusing still valid witnesses.
    template <class Priority>
    void peelForward( const Priority & priority, bool lexicographic );
    /// @param n Signed coordinate in the doubled grid.
    /// @return \f$\lceil n/2\rceil\f$, including for negative odd n.
    static Integer ceilHalf( Integer n )
    {
      return n / 2 + ( n % 2 > 0 );
    }
    /// Compute the lattice points of the cube-dilated convex hull and pack each
    /// nonempty axial section into one closed integer interval.
    /// @param x Input lattice points.
    /// @return Packed representation of
    /// \f$(\mathrm{conv}(x)+[-1/2,1/2]^d)\cap\mathbb Z^d\f$, empty for empty
    /// input.
    /// @throws std::overflow_error If a bounded coordinate fails the doubling
    /// range check.
    /// @details Let E contain the two extrema of each nonempty input fibre (one
    /// for a singleton). Every omitted point lies between its extrema, even if
    /// the input fibre has gaps. Hence conv(E) = conv(x). For cube corners
    /// \f$V=\{-1,1\}^d\f$, the doubled hull is
    /// \f[ P=\mathrm{conv}\{2p+v:p\in E,\ v\in
    /// V\}=2\,\mathrm{conv}(x)+[-1,1]^d. \f] An integer point z belongs to the
    /// requested sum exactly when 2z belongs to P. Only even transverse
    /// coordinates need to be scanned. Convexity makes each section an
    /// interval; if its integer sites form [b,e), the original axial sites form
    /// [ceil(b/2),ceil(e/2)). For example, [-5,4) gives the stored closed
    /// interval [-2,1].
    static Set computeCubeDilatedHullRows( const PointRange & x )
    {
      if ( x.empty() )
        return Set{};
      // Find the original bounding box. The first longest axis becomes the
      // packing axis.
      Point lo = x.front(), hi = lo;
      for ( const auto & p : x )
      {
        lo = lo.inf( p );
        hi = hi.sup( p );
      }
      Dimension a = 0;
      for ( Dimension j = 0; j < d; ++j )
      {
        if constexpr ( std::numeric_limits<Integer>::is_bounded )
          if ( lo[ j ] <= std::numeric_limits<Integer>::lowest() / 2 ||
               hi[ j ] >= std::numeric_limits<Integer>::max() / 2 )
            throw std::overflow_error(
            "doubled cube coordinates exceed supported range" );
        if ( hi[ j ] - lo[ j ] > hi[ a ] - lo[ a ] )
          a = j;
      }
      Set corners( a );
      // Endpoints suffice for the convex hull of each input fibre.
      Set packedInput( x.begin(), x.end(), a );
      for ( const auto & p : packedInput.extremaAlongAxis() )
      {
        // After processing j axes, offsets contains the 2^j partial corner
        // translations.
        PointRange offsets{ 2 * p };
        for ( Dimension j = 0; j < d; ++j )
        {
          auto n = offsets.size();
          for ( std::size_t k = 0; k < n; ++k )
          {
            auto plus = offsets[ k ] + Point::base( j );
            offsets[ k ][ j ] -= 1;
            offsets.push_back( plus );
          }
        }
        corners.insert( offsets.begin(), offsets.end() );
      }
      // One convex hull of all translated corners represents the entire doubled
      // sum.
      auto poly = ConvexityHelper<d, Integer, Internal>::computeLatticePolytope(
      corners, false );
      BoundedLatticePolytopeCounter<Space> counter( poly );
      Set result( a );
      // Original lattice rows correspond to even transverse coordinates in
      // the doubled polytope. [b,e) contains the even sites 2t precisely
      // when ceil(b/2) <= t < ceil(e/2), also for negative b and e.
      // A half-unit expansion reaches no integer beyond the original integer
      // bounds. Fix the packing coordinate to zero to enumerate each transverse
      // line once.
      lo[ a ] = hi[ a ] = 0;
      for ( const auto & q : HyperRectDomain<Space>( lo, hi ) )
      {
        auto [ b, e ] = counter.intersectionIntervalAlongAxis( 2 * q, a );
        auto begin = ceilHalf( b ), end = ceilHalf( e );
        if ( begin < end )
        {
          typename Set::Intervals row;
          // IntegralIntervals stores both endpoints inclusively.
          row.insert( begin, end - 1 );
          result.setRow( q, std::move( row ) );
        }
      }
      return result;
    }

    /// Facet normals collected on the last parallel pass for large sets.
    std::vector<FacetNormal> facetNormals;
    /// Sorted distinct protected input.
    PointRange input;
    /// Ambient envelope and its lazily maintained projection tree.
    detail::interval_peeling::Node<Space, Internal> root;
  };
} // namespace DGtal

#include "DGtal/geometry/volumes/EnvelopeByIntervalPeeling.ih"
