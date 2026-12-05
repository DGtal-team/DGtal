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
 * @brief Two-dimensional convex hull reduction of integer point clouds.
 */

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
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
   * A lexicographic sort groups slices and orders points within them.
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

    /// Groups points by their fixed coordinates and scans each planar hull.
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

      PointRange result;
      for ( auto first = points.cbegin(); first != points.cend(); )
        {
          auto last = std::next( first );
          while ( last != points.cend() && sameSlice( *first, *last ) ) ++last;
          if ( last - first <= 2 )
            result.insert( result.end(), first, last );
          else if constexpr ( std::is_integral_v<Integer> && std::is_signed_v<Integer> && sizeof(Integer) <= 8 )
            {
              if ( narrowSlice( first, last, x, y ) )
                appendHull<std::int64_t>( result, first, last, x, y );
              else
                appendHull<Exact>( result, first, last, x, y );
            }
          else
            appendHull<Exact>( result, first, last, x, y );
          first = last;
        }
      return result;
    }

  private:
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
