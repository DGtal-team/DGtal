#pragma once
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
 * @file EnvelopeByPeeling.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2026/01/28
 *
 * This file is part of the DGtal library.
 */

#include <set>
#include <functional>
#include <limits>
#include <stdexcept>
#include "DGtal/geometry/volumes/ConvexityHelper.h"

namespace DGtal
{
  namespace detail
  {
    /// Recursive vertex and coordinate-projection test for a fully convex
    /// lattice set. A surviving axial neighbour preserves the projected point.
    /// If its fibre is a singleton, the image must itself be peelable. Child i
    /// only examines axes below i.
    /// @tparam dim Current ambient dimension.
    /// @tparam TInteger Signed coordinate type.
    template <int dim, typename TInteger>
    struct PeelingPredicate
    {
      typedef TInteger Integer;
      typedef SpaceND<dim, Integer> Space;
      typedef typename Space::Point Point;
      typedef SpaceND<Space::dimension - 1, Integer> PSpace;
      typedef typename PSpace::Point PPoint;
      typedef PeelingPredicate<Space::dimension - 1, Integer> Child;

      /// Construct an empty predicate with no active projection axes.
      PeelingPredicate() = default;
      /// Build the predicate from sorted distinct points.
      /// @tparam PointIterator Iterator over lattice points.
      /// @param itb First point (included).
      /// @param ite End of the point range (excluded).
      /// @param k Consider axes with indices strictly below k (at most the
      /// dimension).
      template <typename PointIterator>
      PeelingPredicate( PointIterator itb, PointIterator ite,
                        DGtal::Dimension k = Point::dimension )
      {
        init( itb, ite, k );
      }

      /// Build the predicate from a point vector.
      /// @param X Sorted distinct points.
      /// @param k Consider axes with indices strictly below k (at most the
      /// dimension).
      PeelingPredicate( const std::vector<Point> & X,
                        DGtal::Dimension k = Point::dimension )
      {
        init( X.cbegin(), X.cend(), k );
      }
      /// Rebuild hull vertices and the lower-dimensional predicates for the
      /// given axes.
      /// @tparam PointIterator Iterator over lattice points.
      /// @param itb First point (included).
      /// @param ite End of the point range (excluded).
      /// @param k Consider axes with indices strictly below k (at most the
      /// dimension).
      /// @pre The range is sorted and contains distinct points.
      template <typename PointIterator>
      void init( PointIterator itb, PointIterator ite,
                 DGtal::Dimension k = Point::dimension )
      {
        max_k  = k;
        points = std::vector<Point>( itb, ite );
        vertices.clear();
        if ( points.empty() )
          return;
        if ( points.size() == 1 )
        {
          vertices.insert( points[ 0 ] );
          return;
        }
        auto V =
        ConvexityHelper<Space::dimension, Integer,
                        DGtal::int64_t>::computeConvexHullVertices( points,
                                                                    false );

        vertices = std::set<Point>( V.cbegin(), V.cend() );
        peelables.resize( k );
        for ( Dimension i = 0; i < k; i++ )
        {
          auto Xi = project( points, i );
          peelables[ i ].init( Xi.cbegin(), Xi.cend(), i );
        }
      }

      /// @param x Query point.
      /// @return Whether x belongs to the stored point set.
      bool isInside( const Point & x ) const
      {
        return std::binary_search( points.cbegin(), points.cend(), x );
      }
      /// @param x Point in the current set.
      /// @return Whether the vertex and projection tests allow removal of x.
      bool isPeelable( const Point & x ) const
      {
        if ( points.empty() )
          return false;
        if ( points.size() == 1 )
          return true;
        if ( !vertices.count( x ) )
          return false;
        // Check projections
        for ( DGtal::Dimension i = 0; i < max_k; i++ )
        {
          Point xm = x;
          xm[ i ] -= 1;
          Point xp = x;
          xp[ i ] += 1;
          if ( isInside( xm ) || isInside( xp ) )
            continue;
          bool pi = peelables[ i ].isPeelable( project( x, i ) );
          if ( pi == false )
            return false;
        }
        return true;
      }

      /// @param X Input points.
      /// @param i Axis to omit.
      /// @return Sorted distinct projected points.
      static std::vector<PPoint> project( const std::vector<Point> & X,
                                          DGtal::Dimension i )
      {
        std::set<PPoint> P;
        for ( const auto & x : X )
          P.insert( project( x, i ) );
        return std::vector<PPoint>( P.cbegin(), P.cend() );
      }

      /// @param x Input point.
      /// @param i Axis to omit.
      /// @return The point obtained by deleting coordinate i.
      static PPoint project( const Point & x, DGtal::Dimension i )
      {
        PPoint y;
        DGtal::Dimension j = 0;
        DGtal::Dimension k = 0;
        while ( j < i )
          y[ j++ ] = x[ k++ ];
        k++;
        while ( j < PPoint::dimension )
          y[ j++ ] = x[ k++ ];
        return y;
      }

      /// Upper bound (exclusive) on the projection axes examined at this node.
      DGtal::Dimension max_k = 0;
      /// Sorted points of the current projection.
      std::vector<Point> points;
      /// Vertices of the current projection.
      std::set<Point> vertices;
      /// Lower-dimensional projection predicates.
      std::vector<Child> peelables;
    };

    /// Terminal projection predicate. Only the two endpoints (one for a
    /// singleton) are candidates for removal.
    /// @tparam TInteger Signed coordinate type.
    template <typename TInteger>
    struct PeelingPredicate<1, TInteger>
    {
      typedef TInteger Integer;
      typedef SpaceND<1, Integer> Space;
      typedef typename Space::Point Point;

      /// Construct an empty endpoint predicate.
      PeelingPredicate() = default;
      /// Build an endpoint predicate from sorted distinct points.
      /// @tparam PointIterator Iterator over lattice points.
      /// @param itb First point (included).
      /// @param ite End of the point range (excluded).
      /// @param k Axis bound, unused in dimension one.
      template <typename PointIterator>
      PeelingPredicate( PointIterator itb, PointIterator ite,
                        DGtal::Dimension k = 0 )
      {
        init( itb, ite, k );
      }
      /// Build an endpoint predicate.
      /// @param X Sorted distinct points.
      /// @param k Axis bound, unused in dimension one.
      PeelingPredicate( const std::vector<Point> & X, DGtal::Dimension k = 0 )
      {
        init( X.cbegin(), X.cend(), k );
      }

      /// Replace the stored line and record its endpoints.
      /// @tparam PointIterator Iterator over lattice points.
      /// @param itb First point (included).
      /// @param ite End of the point range (excluded).
      /// The axis bound is unused in dimension one.
      /// @pre The input is sorted and contains distinct points.
      template <typename PointIterator>
      void init( PointIterator itb, PointIterator ite,
                 DGtal::Dimension /* k */ = 0 )
      {
        points = std::vector<Point>( itb, ite );
        vertices.clear();
        if ( points.empty() )
          return;
        vertices.insert( points.front() );
        vertices.insert( points.back() );
      }

      /// @param x Query point.
      /// @return Whether x belongs to the stored point set.
      bool isInside( const Point & x ) const
      {
        return std::binary_search( points.cbegin(), points.cend(), x );
      }
      /// @param x Point in the current set.
      /// @return Whether the vertex and projection tests allow removal of x.
      bool isPeelable( const Point & x ) const
      {
        return vertices.count( x ) != 0;
      }

      /// Sorted points of the current projection.
      std::vector<Point> points;
      /// Vertices of the current projection.
      std::set<Point> vertices;
    };

  } // namespace detail
  /// Construct a fully convex lattice envelope by peeling the cube-dilated
  /// convex hull. Input points are protected throughout. Batch deletion uses
  /// axial neighbours; sequential deletion additionally tests coordinate
  /// projections. The sequential order can influence the resulting envelope.
  /// @tparam TSpace Ambient lattice space of dimension at least two.
  /// @tparam TInternalInteger Arithmetic type of the Convexity alias. The
  /// active peeler explicitly uses int64_t for hull predicates.
  template <typename TSpace, typename TInternalInteger = DGtal::int64_t>
  struct EnvelopeByPeeling
  {
    static_assert(TSpace::dimension>=2);
    typedef TSpace Space;
    typedef TInternalInteger InternalInteger;
    static const DGtal::Dimension dimension = Space::dimension;
    typedef EnvelopeByPeeling<TSpace, TInternalInteger> Self;
    typedef typename Space::Integer Integer;
    typedef typename Space::Point Point;
    typedef typename Space::Vector Vector;
    typedef detail::PeelingPredicate<dimension, Integer> Peeler;
    typedef std::vector<Point> PointRange;
    typedef DGtal::ConvexityHelper<dimension, Integer, InternalInteger>
    Convexity;

    /// Run parallel passes to stability followed by sequential deletions to
    /// stability.
    /// @tparam PointIterator Iterator over lattice points.
    /// @param itb First point (included).
    /// @param ite End of the point range (excluded).
    /// @param comp Sequential removal order.
    /// @return The final envelope in lexicographic order.
    template <typename PointIterator, class Compare = std::less<Point>>
    static PointRange make( PointIterator itb, PointIterator ite,
                            const Compare & comp = {} )
    {
      Self envelope( itb, ite );
      while ( envelope.parallelPeeling() )
      {
      }
      while ( envelope.sequentialPeeling( comp ) )
      {
      }
      return envelope.envelopePoints();
    }

    /// Construct an empty object for subsequent initialization.
    EnvelopeByPeeling() = default;
    /// Initialize the envelope before any peeling.
    /// @param X Input points, in arbitrary order.
    explicit EnvelopeByPeeling( const std::vector<Point> & X )
    {
      init( X );
    }
    /// Initialize from an iterator range.
    /// @tparam PointIterator Iterator over lattice points.
    /// @param itb First point (included).
    /// @param ite End of the point range (excluded).
    template <typename PointIterator>
    EnvelopeByPeeling( PointIterator itb, PointIterator ite )
    {
      init( itb, ite );
    }

    /// Replace the protected input and rebuild its cube-dilated hull.
    /// @param X Input points, in arbitrary order.
    void init( const std::vector<Point> & X )
    {
      init( X.cbegin(), X.cend() );
    }

    /// Sort and deduplicate the protected input, then build the initial fully
    /// convex envelope.
    /// @tparam PointIterator Iterator over lattice points.
    /// @param itb First point (included).
    /// @param ite End of the point range (excluded).
    template <typename PointIterator>
    void init( PointIterator itb, PointIterator ite )
    {
      myInitialPoints = std::vector<Point>( itb, ite );
      std::sort( myInitialPoints.begin(), myInitialPoints.end() );
      auto itr = std::unique( myInitialPoints.begin(), myInitialPoints.end() );
      myInitialPoints.erase( itr, myInitialPoints.end() );
      myDilatedPointSet.clear();
      if ( myInitialPoints.empty() )
        return;
      for ( const auto & p : myInitialPoints )
        for ( const auto x : p )
          if constexpr ( std::numeric_limits<Integer>::is_bounded )
            if ( x <= std::numeric_limits<Integer>::lowest() / 2 ||
                 x >= std::numeric_limits<Integer>::max() / 2 )
              throw std::overflow_error(
              "doubled cube coordinates exceed supported range" );
      // The reference method explicitly enumerates the doubled polytope.
      PointRange corners;
      for ( const auto & p : myInitialPoints )
        corners.push_back( 2 * p );
      for ( Dimension i = 0; i < dimension; ++i )
      {
        const auto n = corners.size();
        for ( std::size_t j = 0; j < n; ++j )
        {
          corners.push_back( corners[ j ] + Point::base( i ) );
          corners[ j ] -= Point::base( i );
        }
      }
      auto polytope = Convexity::computeLatticePolytope( corners, true, false );
      PointRange doubled;
      polytope.getPoints( doubled );
      for ( const auto & p : doubled )
        if ( std::all_of( p.begin(), p.end(),
                          []( auto x ) { return x % 2 == 0; } ) )
          myDilatedPointSet.insert( p / 2 );
    }
    /// @return Read-only reference to the sorted, distinct protected input
    /// points.
    const PointRange & inputPoints() const
    {
      return myInitialPoints;
    }
    /// @return A new vector of the current envelope points in lexicographic
    /// order.
    PointRange envelopePoints() const
    {
      return PointRange( myDilatedPointSet.cbegin(), myDilatedPointSet.cend() );
    }

    /// @param p Query point.
    /// @return Whether p is protected by the input.
    bool isInInput( const Point & p ) const
    {
      return std::binary_search( myInitialPoints.cbegin(),
                                 myInitialPoints.cend(), p );
    }
    /// @param p Query point.
    /// @return Whether p is in the current envelope.
    bool isInEnvelope( const Point & p ) const
    {
      return myDilatedPointSet.count( p ) != 0;
    }

    /// Select all unprotected hull vertices having a nonvertex neighbour along
    /// each axis. A neighbour may be on either side. Apply the deletions
    /// together, so each witness survives the pass.
    /// @return Number removed, or zero when this criterion admits no further
    /// deletion.
    std::size_t parallelPeeling()
    {
      myPeeler.init( myDilatedPointSet.cbegin(), myDilatedPointSet.cend() );
      const auto & Z = myPeeler.vertices;
      PointRange P;
      P.reserve( Z.size() );
      for ( auto z : Z )
      {
        if ( isInInput( z ) )
          continue;
        bool peelable = true;
        for ( DGtal::Dimension i = 0; i < dimension; i++ )
        {
          const Point zp = z + Point::base( i );
          if ( ( Z.count( zp ) == 0 ) && isInEnvelope( zp ) )
            continue;
          const Point zm = z - Point::base( i );
          if ( ( Z.count( zm ) == 0 ) && isInEnvelope( zm ) )
            continue;
          peelable = false;
          break;
        }
        if ( peelable )
          P.push_back( z );
      }
      for ( auto p : P )
        myDilatedPointSet.erase( p );
      return P.size();
    }

    /// Examine current vertices in priority order and remove the first
    /// unprotected peelable vertex.
    /// @tparam Comparator Strict weak ordering on points.
    /// @param comp Vertex priority, lexicographic by default.
    /// @return One if a point was removed, otherwise zero.
    template <typename Comparator = std::less<Point>>
    std::size_t sequentialPeeling( const Comparator & comp = Comparator() )
    {
      myPeeler.init( myDilatedPointSet.cbegin(), myDilatedPointSet.cend() );
      PointRange V( myPeeler.vertices.cbegin(), myPeeler.vertices.cend() );
      std::stable_sort( V.begin(), V.end(), comp );
      for ( auto p : V )
      {
        if ( myPeeler.isPeelable( p ) && !isInInput( p ) )
        {
          myDilatedPointSet.erase( p );
          return 1;
        }
      }
      return 0;
    }

    private:
    /// Predicate rebuilt from the current set at the start of each pass.
    Peeler myPeeler;
    /// Sorted distinct input points protected from deletion.
    std::vector<Point> myInitialPoints;
    /// Current envelope, including all protected points.
    std::set<Point> myDilatedPointSet;
  };

} // namespace DGtal
