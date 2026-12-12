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
 * @file LatticeConvexHullBySlices.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2026/12/01
 *
 * @brief Two-dimensional convex hull reduction of integer point clouds.
 */

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <iterator>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>
#include <boost/multiprecision/cpp_int.hpp>
#include "DGtal/base/Common.h"

namespace DGtal::detail
{
  /**
   * @brief Computes planar hull vertices in one or several parallel slices.
   *
   * A slice fixes every coordinate except the two chosen axes. Its hull
   * vertices retain their ambient coordinates. Every discarded point lies
   * in the convex hull of its own slice, so collecting the slice vertices
   * preserves the convex hull of the entire cloud.
   *
   * A bounded 3D grid can enumerate line extrema in slice order directly.
   * Otherwise a lexicographic sort groups slices and orders points within them.
   * For fixed-width signed coordinates, stable radix passes start with
   * the least significant key. Andrew's lower and upper chains then
   * take linear time in the number of sorted points.
   *
   * @tparam TPoint The ambient integer point type, of dimension at least two.
   */
  template <typename TPoint>
  struct LatticeConvexHullBySlices
  {
    using Point = TPoint;
    using Integer = typename Point::Coordinate;
    using PointRange = std::vector<Point>;
    using Iterator = typename PointRange::const_iterator;
    using Exact = boost::multiprecision::cpp_int;
    static constexpr auto dimension = Point::dimension;

    /// @param x,y The two varying coordinates of a slice.
    /// @throws std::invalid_argument if the axes coincide or are out of range.
    static void checkAxes( Dimension x, Dimension y )
    {
      if ( x >= dimension || y >= dimension || x == y )
        throw std::invalid_argument( "Convex hull slices require two distinct valid axes" );
    }

    /// Selects the transverse axis with the largest coordinate span.
    /// @param points The input cloud or its extrema along the packing axis.
    /// @param packing The valid axis to exclude.
    /// @return The widest remaining axis, with ties (including empty input)
    /// resolved by choosing the smallest index.
    static Dimension widestTransverseAxis( const PointRange& points, Dimension packing )
    {
      Dimension best = packing == 0 ? 1 : 0;
      if ( points.empty() ) return best;
      Point lo = points.front(), hi = lo;
      for ( const auto& p : points )
        for ( Dimension k = 0; k < dimension; ++k )
          if ( k != packing )
            {
              lo[k] = std::min( lo[k], p[k] );
              hi[k] = std::max( hi[k], p[k] );
            }
      for ( Dimension k = best + 1; k < dimension; ++k )
        if ( k != packing && Exact( hi[k] ) - lo[k] > Exact( hi[best] ) - lo[best] )
          best = k;
      return best;
    }

    /// Groups points by their fixed coordinates and scans each planar
    /// hull.  This method tries to send as few as possible points to
    /// the convex hull algorithm, by removing points lying in between
    /// others. It is called for dense set of points.
    ///
    /// @param points The input cloud, taken by value for in-place sorting.
    /// @param x,y The planar coordinates, in lexicographic sort order.
    /// @param packedRows True when points are distinct and already ordered
    /// by (x,y) within each slice, as for interval extrema with packing axis y.
    /// @param singleSlice True to reject inputs with multiple slice keys.
    /// @return The distinct vertices of each slice, in slice-key order.
    /// Each planar cycle starts at its lexicographic minimum and runs
    /// counterclockwise in (x,y). Singleton and segment hulls have one and
    /// two vertices, respectively.
    /// @throws std::invalid_argument for invalid axes or a violated
    /// single-slice requirement.
    static PointRange reduce( PointRange points, Dimension x, Dimension y,
                              bool packedRows = false, bool singleSlice = false )
    {
      checkAxes( x, y );
      if ( points.size() < 2 ) return points;
      std::array<Dimension, dimension> order{};
      std::size_t frozen = 0;
      for ( Dimension k = 0; k < dimension; ++k )
        if ( k != x && k != y ) order[frozen++] = k;
      order[frozen] = x;
      order[frozen + 1] = y;
      const auto sameSlice = [&]( const Point& a, const Point& b )
        {
          for ( std::size_t k = 0; k < frozen; ++k )
            if ( a[order[k]] != b[order[k]] ) return false;
          return true;
        };
      if ( singleSlice &&
           !std::all_of( points.cbegin(), points.cend(),
                         [&]( const Point& p ) { return sameSlice( points.front(), p ); } ) )
        throw std::invalid_argument( "Points do not belong to one coordinate slice" );

      sort( points, order, packedRows ? frozen : order.size() );
      if ( !packedRows )
        points.erase( std::unique( points.begin(), points.end() ), points.end() );

      // Process sorted points (which may belong to one or several slices).
      PointRange result;
      for ( auto first = points.cbegin(); first != points.cend(); )
        {
          auto last = std::next( first );
          while ( last != points.cend() && sameSlice( *first, *last ) ) ++last;
          if ( last - first <= 2 )
            result.insert( result.end(), first, last );
          else if constexpr ( std::is_integral_v<Integer> && std::is_signed_v<Integer> && sizeof(Integer) <= 8 )
            {
              // choose integer depending on the size of the slice.
              if ( narrowSlice( first, last, x, y ) )
                appendHull<std::int64_t>( result, first, last, x, y );
              else
                appendHull<Exact>( result, first, last, x, y );
            }
          else
            // input uses big integers in exact arithmetic.
            appendHull<Exact>( result, first, last, x, y );
          first = last;
        }
      return result;
    }

    /// Select a final QuickHull input from ordered interval
    /// endpoints, in the case of 3D input points.
    ///
    /// @param[in] ends Distinct line extrema in transverse lexicographic order.
    /// @param[in] packing Axis along which the intervals are stored.
    /// @return The endpoints or their slice vertices, with the same convex hull.
    /// The line reduction is already available. Stable grouping on the
    /// frozen axis preserves the order within each slice, including ties.
    static PointRange spatialExtrema( PointRange ends, Dimension packing )
      requires (dimension == 3)
    {
      // In 3D, if the number of points is < 64, process directly with them.
      if ( ends.size() < 64 ) return ends;
      // Otherwise, computes the widest 2D box including the given axis \a packing.
      const Dimension x = widestTransverseAxis(ends, packing);
      const Dimension z = 3 - x - packing;
      Point low = ends.front(), high = low;
      for ( const auto& p : ends )
        {
          low = low.inf(p);
          high = high.sup(p);
        }
      // Computes its size S = W0 * W1
      const Exact lines = (Exact(high[x]) - low[x] + 1) * (Exact(high[z]) - low[z] + 1);
      // If S is large (points are scattered), process with points
      if ( lines > Exact(50) * ends.size() ) return ends;
      // Otherwise tries to remove interior points before processing with convex hull.
      return reduce( std::move(ends), x, packing, true );
    }

    /// Selects a reduction for a 3D cloud, optionally fixing the slice axes.
    /// @param[in] points Input lattice points, possibly repeated.
    /// @param[in] axes Ordered in-plane axes (x,y). When supplied, always
    /// compute these slices and preserve the ordering of reduce().
    /// @return Distinct slice vertices, or nullopt to pass the original
    /// range directly to QuickHull without copying it.
    ///
    /// By default y is the longest axis and z the shortest remaining axis.
    /// This minimizes the number S of possible lines indexed by (z,x).
    /// Ties favor xy slices on isotropic inputs. The thresholds are empirical.
    /// Automatic calls skip slicing below 64 points or above 50*n lines.
    /// At most min(n,2^20) lines are indexed directly for fixed-width signed
    /// coordinates. Remaining slice calls use the general ordered scan.
    /// Exact span arithmetic prevents overflow even across the full signed range.
    static std::optional<PointRange> spatial(
      const PointRange& points,
      std::optional<std::array<Dimension,2>> axes = std::nullopt )
      requires (dimension == 3)
    {
      if ( axes ) checkAxes( (*axes)[0], (*axes)[1] );
      if ( points.empty() ) return PointRange{};
      // process directly to convex hull computation for a small number of points.
      if ( !axes && points.size() < 64 ) return std::nullopt;
      Point low = points.front(), high = low;
      for ( const auto& p : points )
        {
          low = low.inf(p);
          high = high.sup(p);
        }
      std::array<Exact,3> width;
      for ( Dimension k = 0; k < 3; ++k )
        width[k] = Exact(high[k]) - low[k] + 1;
      std::array<Dimension,3> order{2,0,1};
      std::stable_sort( order.begin(), order.end(),
                        [&]( Dimension a, Dimension b ) { return width[a] < width[b]; } );
      const Dimension x = axes ? (*axes)[0] : order[1];
      const Dimension y = axes ? (*axes)[1] : order[2];
      const Dimension z = 3 - x - y;
      // compute the size S = W0 * W1 (widest 2d projection of the bounding box)
      const Exact lines = width[z] * width[x];
      // if points are too scattered, process directly to convex hull computation
      if ( !axes && lines > Exact(50) * points.size() ) return std::nullopt;
      // otherwise, either reduce the number of points before convex hull computation
      if constexpr ( std::is_integral_v<Integer> && std::is_signed_v<Integer>
                     && sizeof(Integer) <= 8 )
        if ( lines <= points.size() && lines <= (1u << 20) )
          return gridSlices( points, low, x, y, z, width[x].template convert_to<std::size_t>(),
                             lines.template convert_to<std::size_t>() );
      return reduce( points, x, y );
    }

    /// Select a planar algorithm for an unordered integer cloud (2D case).
    /// A short transverse span permits direct indexing of line extrema.
    /// Each discarded point lies between two retained points on its line.
    /// Restore the canonical counterclockwise cycle after exchanging axes.
    /// @param[in] points Planar lattice points in arbitrary order, possibly
    /// empty, repeated or collinear. The input is preserved.
    /// @return Distinct extreme points in counterclockwise order, starting
    /// at the lexicographic minimum, without repeating the first vertex.
    /// Empty input yields an empty range. A singleton yields its only point.
    /// A segment yields its two endpoints in lexicographic order.
    static PointRange planar( const PointRange& points ) requires (dimension == 2)
    {
      if ( points.size() < 3 ) return reduce( points, 0, 1 );
      if constexpr ( std::is_integral_v<Integer> && std::is_signed_v<Integer>
                     && sizeof(Integer) <= 8 )
        {
          Point lo = points.front(), hi = lo;
          for ( const auto& p : points )
            for ( Dimension k = 0; k < 2; ++k )
              {
                lo[k] = std::min( lo[k], p[k] );
                hi[k] = std::max( hi[k], p[k] );
              }
          const auto span = [&]( Dimension k ) {
            return std::uint64_t(hi[k]) - std::uint64_t(lo[k]);
          };
          const Dimension x = span(1) < span(0) ? 1 : 0;
          const Dimension y = 1 - x;
          // Compare before adding one, including at full 64-bit span.
          if ( span(x) < points.size() && span(x) < (1u << 20) )
            {
              struct Line {
                Integer low = std::numeric_limits<Integer>::max();
                Integer high = std::numeric_limits<Integer>::lowest();
              };
              // add point to its line.
              std::vector<Line> lines( span(x) + 1 );
              for ( const auto& p : points )
                {
                  auto& line = lines[std::uint64_t(p[x]) - std::uint64_t(lo[x])];
                  line.low = std::min( line.low, p[y] );
                  line.high = std::max( line.high, p[y] );
                }
              // compute all extrema
              PointRange extrema;
              extrema.reserve( std::min( points.size(), 2 * lines.size() ) );
              for ( std::size_t i = 0; i < lines.size(); ++i )
                {
                  const auto& line = lines[i];
                  if ( line.low > line.high ) continue;
                  Point p;
                  p[x] = Integer( std::int64_t(lo[x]) + std::int64_t(i) );
                  p[y] = line.low;
                  // there may be one or two extrema per line.
                  extrema.push_back( p );
                  if ( line.low != line.high )
                    {
                      p[y] = line.high;
                      extrema.push_back( p );
                    }
                }
              // get convex hull
              auto hull = reduce( std::move(extrema), x, y, true );
              if ( x == 1 )
                {
                  std::reverse( hull.begin(), hull.end() );
                  std::rotate( hull.begin(), std::min_element(hull.begin(), hull.end()), hull.end() );
                }
              return hull;
            }
        }
      // For short sparse inputs, comparison sorting avoids radix histograms.
      if ( points.size() <= 64 && !std::is_sorted(points.begin(), points.end()) )
        {
          auto sorted = points;
          std::sort( sorted.begin(), sorted.end() );
          return reduce( std::move(sorted), 0, 1 );
        }
      return reduce( points, 0, 1 );
    }

  private:
    /// Reduce each y-line to its endpoints, including lines with gaps.
    /// Every omitted point is a convex combination within the same slice.
    /// Traversing the grid in (z,x) order supplies distinct sorted endpoints
    /// to Andrew's scan. Time is O(n + count), auxiliary space O(count).
    /// The caller bounds count before any conversion to machine indices.
    static PointRange gridSlices( const PointRange& points, const Point& low,
                                  Dimension x, Dimension y, Dimension z,
                                  std::size_t width, std::size_t count )
      requires (dimension == 3)
    {
      struct Line {
        Integer first = std::numeric_limits<Integer>::max();
        Integer last = std::numeric_limits<Integer>::lowest();
      };
      std::vector<Line> grid(count);
      for ( const auto& p : points )
        {
          const auto row = std::uint64_t(p[z]) - std::uint64_t(low[z]);
          const auto col = std::uint64_t(p[x]) - std::uint64_t(low[x]);
          auto& line = grid[row * width + col];
          line.first = std::min(line.first, p[y]);
          line.last = std::max(line.last, p[y]);
        }
      PointRange ends;
      ends.reserve( std::min(points.size(), 2 * count) );
      for ( std::size_t i = 0; i < count; ++i )
        {
          const auto& line = grid[i];
          if ( line.first > line.last ) continue;
          Point p;
          p[z] = Integer(std::int64_t(low[z]) + std::int64_t(i / width));
          p[x] = Integer(std::int64_t(low[x]) + std::int64_t(i % width));
          p[y] = line.first;
          ends.push_back(p);
          if ( line.first != line.last )
            {
              p[y] = line.last;
              ends.push_back(p);
            }
        }
      return reduce( std::move(ends), x, y, true );
    }

    /// Sorts by the given coordinate order. When radix sorting packed
    /// rows, only the leading keys are needed. Stable passes preserve
    /// the preexisting order of the trailing coordinates within each group.
    /// @pre The input is nonempty and the trailing keys are already
    /// in order within each group if fewer than dimension keys are used.
    static void sort( PointRange& points, const std::array<Dimension, dimension>& order,
                      std::size_t keys )
    {
      const auto less = [&]( const Point& a, const Point& b )
        {
          for ( const auto k : order )
            {
              if ( a[k] < b[k] ) return true;
              if ( b[k] < a[k] ) return false;
            }
          return false;
        };
      if ( std::is_sorted( points.begin(), points.end(), less ) ) return;
      // radix sort if it fits 64 bit integers.
      if constexpr ( std::is_integral_v<Integer> && std::is_signed_v<Integer> && sizeof(Integer) <= 8 )
        {
          using Unsigned = std::make_unsigned_t<Integer>;
          PointRange buffer( points.size() );
          while ( keys != 0 )
            {
              const auto axis = order[--keys];
              auto lo = points.front()[axis], hi = lo;
              for ( const auto& p : points )
                {
                  lo = std::min( lo, p[axis] );
                  hi = std::max( hi, p[axis] );
                }
              // Shifting the origin to the minimum preserves order and
              // avoids radix passes over unused high bytes.
              const auto key = [&]( const Integer& coordinate )
                { return Unsigned( Unsigned(coordinate) - Unsigned(lo) ); };
              for ( unsigned shift = 0; (key(hi) >> shift) != 0; shift += 8 )
                {
                  std::array<std::size_t, 256> offsets{};
                  const auto digit = [&]( const Point& p )
                    { return (key(p[axis]) >> shift) & 255U; };
                  for ( const auto& p : points ) ++offsets[digit(p)];
                  std::size_t start = 0;
                  for ( auto& count : offsets )
                    {
                      const auto next = start + count;
                      count = start;
                      start = next;
                    }
                  for ( auto& p : points ) buffer[offsets[digit(p)]++] = std::move( p );
                  points.swap( buffer );
                  if ( shift + 8 >= std::numeric_limits<Unsigned>::digits ) break;
                }
            }
        }
      else
        // std::sort otherwise.
        std::sort( points.begin(), points.end(), less );
    }

    /// Tests whether both planar spans fit in a signed 32-bit integer.
    /// In that case differences and orientation products fit in int64_t.
    /// @pre The nonempty slice is sorted lexicographically by (x,y).
    static bool narrowSlice( Iterator first, Iterator last, Dimension x, Dimension y )
    {
      auto low = (*first)[y], high = low;
      for ( auto it = first + 1; it != last; ++it )
        {
          low = std::min( low, (*it)[y] );
          high = std::max( high, (*it)[y] );
        }
      // Unsigned subtraction represents the nonnegative spans even when
      // the coordinates straddle zero or approach the signed limits.
      const auto span = []( Integer a, Integer b )
        { return std::uint64_t(a) - std::uint64_t(b); };
      constexpr auto limit = std::numeric_limits<std::int32_t>::max();
      return span( (*(last - 1))[x], (*first)[x] ) <= limit && span( high, low ) <= limit;
    }

    /// Appends the two monotone chains, removing intermediate collinear
    /// points and trimming their shared endpoints.
    /// @tparam Wide Exact working integer type for differences and products.
    /// @pre The slice has at least three distinct points sorted by (x,y).
    template <typename Wide>
    static void appendHull( PointRange& out, Iterator first, Iterator last,
                            Dimension x, Dimension y )
    {
      // standard determinant computation in 2d to test whether b is
      // not to the left of c from the point of view of a.
      const auto nonLeft = [&]( const Point& a, const Point& b, const Point& c )
        {
          const Wide abx = Wide(b[x]) - Wide(a[x]);
          const Wide aby = Wide(b[y]) - Wide(a[y]);
          const Wide acx = Wide(c[x]) - Wide(a[x]);
          const Wide acy = Wide(c[y]) - Wide(a[y]);
          return abx * acy <= aby * acx;
        };
      const auto push = [&]( const Point& p, std::size_t base )
        {
          while ( out.size() >= base + 2 && nonLeft( out[out.size() - 2], out.back(), p ) )
            out.pop_back();
          out.push_back( p );
        };
      const auto base = out.size();
      for ( auto it = first; it != last; ++it ) push( *it, base );
      const auto upperBase = out.size() - 1;
      for ( auto it = last - 1; it != first; ) push( *--it, upperBase );
      out.pop_back(); // the first point closes both chains
    }
  };
}
