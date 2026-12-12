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
 * @file LatticeSetByIntervals.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5807), University of Savoie, France
 *
 * @date 2020/04/24
 *
 * Header class for class LatticeSetByIntervals.
 */

#if defined(LatticeSetByIntervals_RECURSES)
#error Recursive header files inclusion detected in LatticeSetByIntervals.h
#else // defined(LatticeSetByIntervals_RECURSES)
/** Prevents recursive inclusion of headers. */
#define LatticeSetByIntervals_RECURSES

#if !defined LatticeSetByIntervals_h
/** Prevents repeated inclusion of headers. */
#define LatticeSetByIntervals_h

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/CUnsignedNumber.h"
#include "DGtal/kernel/CBoundedNumber.h"
#include "DGtal/kernel/CSpace.h"
#include "DGtal/kernel/PointVector.h"
#include "DGtal/kernel/IntegralIntervals.h"

namespace DGtal
{

  /////////////////////////////////////////////////////////////////////////////
  // template class LatticeSetByIntervals
  /**
     Description of template class 'LatticeSetByIntervals' <p> \brief Aim:

     A class that represents a set of lattice points using intervals
     along a given axis. Each row key has zero coordinate along that axis.
     Only nonempty rows are stored.

     @tparam TSpace any model of concepts::CSpace, for instance any SpaceND like Z2i::Space, Z3i::Space.
  */
  template < typename TSpace >
  class LatticeSetByIntervals
  {
  public:
    BOOST_CONCEPT_ASSERT(( concepts::CSpace< TSpace > ));

    typedef TSpace Space;
    using Self      = LatticeSetByIntervals< Space >;
    using Point     = typename Space::Point;
    using Vector    = typename Space::Vector;
    using Integer   = typename Space::Integer;
    using PointRange= std::vector< Point >;
    using Intervals = IntegralIntervals< Integer >;
    using Interval  = typename Intervals::Interval;
    using Container = std::map< Point, Intervals >;
    using RowIterator      = typename Container::iterator;
    using RowConstIterator = typename Container::const_iterator;
    using LatticeSetByInterval = std::map< Point, Interval >;
    using Size      = std::size_t;
    using size_type = Size;
    static const Dimension dimension = Space::dimension;

    using key_type = Point;
    using value_type = Point;
    using difference_type = std::ptrdiff_t;

    /// Compares points lexicographically, with the packing coordinate last.
    class key_compare
    {
      friend class LatticeSetByIntervals;
      Dimension myAxis;

      explicit key_compare( Dimension axis ) : myAxis( axis ) {}

    public:
      /// @param a,b the points to compare.
      /// @return true if @a a precedes @a b in row order.
      bool operator()( const Point& a, const Point& b ) const
      {
        for ( Dimension k = 0; k < dimension; ++k )
          {
            if ( k == myAxis ) continue;
            if ( a[k] < b[k] ) return true;
            if ( b[k] < a[k] ) return false;
          }
        return a[myAxis] < b[myAxis];
      }
    };

    using value_compare = key_compare;

    /// Bidirectional C++20 iterator over points, in row order.
    /// Dereferencing reconstructs a point by value.
    /// @warning A mutation may invalidate iterators. In particular, an
    /// interval edit can invalidate other iterators into the edited row.
    class const_iterator
    {
      friend class LatticeSetByIntervals;
      const Self* mySet = nullptr;
      RowConstIterator myRow{};
      typename Intervals::const_iterator myCoordinate{};

      const_iterator( const Self* set, RowConstIterator row,
                      typename Intervals::const_iterator coordinate = {} )
        : mySet( set ), myRow( row ), myCoordinate( std::move( coordinate ) ) {}

    public:
      using iterator_concept = std::bidirectional_iterator_tag;
      using iterator_category = std::input_iterator_tag;
      using value_type = Point;
      using difference_type = std::ptrdiff_t;
      using reference = Point;
      using pointer = void;

      /// Constructs an iterator with no associated set.
      const_iterator() = default;

      /// @pre This iterator is dereferenceable.
      /// @return the point at this position.
      Point operator*() const
      {
        Point p = myRow->first;
        p[mySet->myAxis] = *myCoordinate;
        return p;
      }

      /// Advances to the next point or to the end of the set.
      /// @pre This iterator is dereferenceable.
      /// @return a reference to this iterator.
      const_iterator& operator++()
      {
        ++myCoordinate;
        if ( myCoordinate == myRow->second.end() )
          {
            ++myRow;
            if ( myRow != mySet->myData.end() ) myCoordinate = myRow->second.begin();
            else myCoordinate = {};
          }
        return *this;
      }

      /// Advances by one point and returns the previous position.
      /// @pre This iterator is dereferenceable.
      const_iterator operator++(int) { auto previous = *this; ++*this; return previous; }

      /// Moves to the previous point, including from end() on a nonempty set.
      /// @pre This iterator has a predecessor.
      /// @return a reference to this iterator.
      const_iterator& operator--()
      {
        if ( myRow == mySet->myData.end() || myCoordinate == myRow->second.begin() )
          {
            --myRow;
            myCoordinate = myRow->second.end();
          }
        --myCoordinate;
        return *this;
      }

      /// Moves back by one point and returns the previous position.
      /// @pre This iterator has a predecessor.
      const_iterator operator--(int) { auto previous = *this; --*this; return previous; }

      /// @param other the iterator to compare with this iterator.
      /// @return true if both designate the same position or are both singular.
      bool operator==( const const_iterator& other ) const
      {
        return mySet == other.mySet && ( !mySet ||
          ( myRow == other.myRow && myCoordinate == other.myCoordinate ) );
      }
    };

    using iterator = const_iterator;
    using const_reverse_iterator = std::reverse_iterator<const_iterator>;
    using reverse_iterator = const_reverse_iterator;

    /// @return the comparator for the current packing axis.
    key_compare key_comp() const { return key_compare( myAxis ); }
    /// @return the same comparator as key_comp().
    value_compare value_comp() const { return key_comp(); }

    /// @return an iterator to the first point, or end() if empty.
    iterator begin() const { return rowBegin( myData.begin() ); }
    /// @return the past-the-end iterator.
    iterator end() const { return iterator( this, myData.end() ); }
    /// @return the same iterator as begin().
    const_iterator cbegin() const { return begin(); }
    /// @return the same iterator as end().
    const_iterator cend() const { return end(); }
    /// @return a reverse iterator to the last point, or rend() if empty.
    reverse_iterator rbegin() const { return reverse_iterator( end() ); }
    /// @return the past-the-end iterator for reverse traversal.
    reverse_iterator rend() const { return reverse_iterator( begin() ); }
    /// @return the same iterator as rbegin().
    const_reverse_iterator crbegin() const { return rbegin(); }
    /// @return the same iterator as rend().
    const_reverse_iterator crend() const { return rend(); }

    /// @param p the point to look up.
    /// @return true if the set contains @a p.
    bool contains( Point p ) const
    {
      const Integer x = p[myAxis];
      p[myAxis] = 0;
      const auto row = myData.find( p );
      return row != myData.end() && row->second.contains( x );
    }

    /// @param p the point to look up.
    /// @return 1 if @a p is present, or 0 otherwise.
    Size count( const Point& p ) const { return contains( p ) ? 1 : 0; }

    /// @param p the point to look up.
    /// @return an iterator to @a p, or end() if it is absent.
    iterator find( Point p ) const
    {
      const Integer x = p[myAxis];
      p[myAxis] = 0;
      const auto row = myData.find( p );
      if ( row == myData.end() ) return end();
      const auto coordinate = row->second.find( x );
      return coordinate == row->second.end() ? end() : iterator( this, row, coordinate );
    }

    /// @param p the query point.
    /// @return the first position not less than @a p under key_comp(), or end().
    iterator lower_bound( Point p ) const
    {
      const Integer x = p[myAxis];
      p[myAxis] = 0;
      auto row = myData.lower_bound( p );
      if ( row == myData.end() || myData.key_comp()( p, row->first ) )
        return rowBegin( row );
      const auto coordinate = row->second.lower_bound( x );
      // If the axial search exhausts this row, the next row has the answer.
      return coordinate == row->second.end() ? rowBegin( ++row )
                                            : iterator( this, row, coordinate );
    }

    /// @param p the query point.
    /// @return the first position strictly greater than @a p, or end().
    iterator upper_bound( const Point& p ) const { return equal_range( p ).second; }

    /// @param p the query point.
    /// @return the half-open range of positions equivalent to @a p.
    std::pair<iterator, iterator> equal_range( const Point& p ) const
    {
      const auto first = lower_bound( p );
      auto last = first;
      if ( last != end() && *last == p ) ++last;
      return { first, last };
    }

    //------------------- standard services (construction, move) -------------------
  public:
    /// @name Standard services (construction, move, clear)
    /// @{

    /// Constructor from axis.
    /// @param axis the row axis chosen for stacking the points.
    /// @throws std::invalid_argument if the axis is outside [0, dimension).
    LatticeSetByIntervals( Dimension axis = 0 )
      : myAxis( checkedAxis( axis ) ), myData() {}

    /// Copy constructor
    /// @param other any other object.
    LatticeSetByIntervals( const Self & other ) = default;

    /// Move constructor
    /// @param other any other object.
    LatticeSetByIntervals( Self&& other ) = default;

    /// Assignment.
    /// @param other any other object.
    /// @return a reference to this object
    Self& operator=( const Self & other ) = default;

    /// Move Assignment.
    /// @param other any other object.
    /// @return a reference to this object
    Self& operator=( Self&& other ) = default;

    /// Constructor from range of points
    /// @tparam PointIterator any model of input iterator on points.
    /// @param it,itE the range of point
    /// @param axis the row axis chosen for stacking the points.
    /// @throws std::invalid_argument if the axis is outside [0, dimension).
    template <typename PointIterator>
    LatticeSetByIntervals( PointIterator it, PointIterator itE, Dimension axis = 0 )
      : myAxis( checkedAxis( axis ) )
    {
      for ( ; it != itE; ++it ) insert( *it );
    }

    /// Constructs a set from a list of points.
    /// @param points the points to insert.
    /// @param axis the packing axis.
    /// @throws std::invalid_argument if the axis is invalid.
    LatticeSetByIntervals( std::initializer_list<Point> points, Dimension axis = 0 )
      : LatticeSetByIntervals( points.begin(), points.end(), axis ) {}

    /// Constructor from lattice set of interval (often a lattice set
    /// representation for a polytope, since there is at most one
    /// interval per row).
    ///
    /// @param aSet any lattice set represented by one interval per row.
    /// @param axis the row axis chosen for stacking the points in \a aSet.
    /// @throws std::invalid_argument if the axis is invalid, a key is not
    /// projected along it, or an interval has reversed endpoints.
    LatticeSetByIntervals( const LatticeSetByInterval& aSet, Dimension axis )
      : myAxis( checkedAxis( axis ) )
    {
      for ( const auto& [key, interval] : aSet )
        {
          if ( key[ myAxis ] != 0 || interval.second < interval.first )
            throw std::invalid_argument( "LatticeSetByIntervals: invalid input row" );
          Intervals row;
          row.insert( interval );
          myData.emplace_hint( myData.end(), key, std::move( row ) );
        }
    }

    /// Clears the data structure.
    void clear() { myData.clear(); }

    /// Change the main axis of projection. If the object is not
    /// empty, it empties the object.
    ///
    /// @param axis any valid integer between 0 and dimension
    /// (excluded)
    /// @throws std::invalid_argument if the axis is invalid.
    void setAxis( Dimension axis )
    {
      myAxis = checkedAxis( axis );
      myData.clear();
    }

    /// @return the main axis of projection
    Dimension axis() const
    { return myAxis; }

    /// @return a read-only reference to the nonempty rows, ordered by key.
    const Container& data() const noexcept { return myData; }

    /// @}

    //------------------- conversion services -----------------------------
  public:
    /// @name conversion services
    /// @{

    /// @return the stored points, ordered by row key and then by axial coordinate.
    /// @throws std::overflow_error if the number of points does not fit in Size.
    PointRange toPointRange() const
    {
      PointRange X;
      X.reserve( size() );
      for ( const auto& pV : myData )
        {
          auto p    = pV.first;
          for ( auto x : pV.second )
            {
              p[ myAxis ] = x;
              X.push_back( p );
            }
        }
      return X;
    }

    /// Returns the points with minimum and maximum axial coordinate on each row.
    ///
    /// @return the extrema in row-key order, with the minimum first on each
    /// row. A singleton row contributes one point.
    /// @note The result has the same convex hull as the whole set: every
    /// omitted point lies on the segment joining its two row extrema.
    /// @note Takes linear time in the number of nonempty rows, independently
    /// of the number of points or intervals in each row.
    PointRange extremaAlongAxis() const
    {
      PointRange result;
      result.reserve( myData.size() );
      for ( const auto& [key, row] : myData )
        {
          const auto& intervals = row.data();
          const auto& lo = intervals.front().first;
          const auto& hi = intervals.back().second;
          Point p = key;
          p[ myAxis ] = lo;
          result.push_back( p );
          if ( lo != hi )
            {
              p[ myAxis ] = hi;
              result.push_back( std::move( p ) );
            }
        }
      return result;
    }

    /// @}

    //------------------- capacity services -----------------------------
  public:
    /// @name capacity services
    /// @{

    /// @return 'true' iff this object represents the empty set.
    /// @note Constant time operation.
    bool empty() const
    {
      return myData.empty();
    }

    /// @return the number of lattice points represented in this object.
    ///
    /// @note The complexity is linear in the number of stored intervals.
    /// @throws std::overflow_error if the cardinality does not fit in Size.
    Size size() const
    {
      Size nb = 0;
      for ( const auto& pV : myData )
        {
          const Size rowSize = pV.second.size();
          if ( rowSize > std::numeric_limits<Size>::max() - nb )
            throw std::overflow_error( "LatticeSetByIntervals::size" );
          nb += rowSize;
        }
      return nb;
    }

    /// @return the maximum number of rows supported by the underlying map.
    Size max_rows() const noexcept { return myData.max_size(); }

    /// @return the maximum number of rows, as in max_rows().
    Size max_size() const noexcept { return max_rows(); }

    /// @}

    //------------------- modifier services -----------------------------
  public:
    /// @name modifier services
    /// @{

    /// Inserts a point into the set.
    /// @param p the point to insert.
    /// @return its iterator and whether the point was newly inserted.
    std::pair<iterator, bool> insert( Point p )
    {
      Integer x = p[myAxis];
      p[myAxis] = 0;
      const auto pos = myData.lower_bound( p );
      if ( pos != myData.end() && !myData.key_comp()( p, pos->first ) )
        {
          auto [coordinate, inserted] = pos->second.insert( std::move( x ) );
          return { iterator( this, pos, std::move( coordinate ) ), inserted };
        }

      // Prepare the row before inserting it to avoid leaving an empty key.
      Intervals row;
      row.insert( std::move( x ) );
      const auto added = myData.emplace_hint( pos, std::move( p ), std::move( row ) );
      return { rowBegin( added ), true };
    }

    /// Inserts a half-open range of points.
    /// @tparam InputIterator an input iterator over points.
    /// @param first,last the range boundaries.
    template <std::input_iterator InputIterator>
    void insert( InputIterator first, InputIterator last )
    {
      for ( ; first != last; ++first ) insert( *first );
    }

    /// Inserts a list of points.
    /// @param points the points to insert.
    void insert( std::initializer_list<Point> points )
    {
      insert( points.begin(), points.end() );
    }

    /// Constructs a point from its arguments and inserts it.
    /// @tparam Args argument types for the point constructor.
    /// @param args arguments for the point constructor.
    /// @return the point iterator and whether insertion took place.
    template <typename... Args>
    std::pair<iterator, bool> emplace( Args&&... args )
    {
      return insert( Point( std::forward<Args>( args )... ) );
    }

    /// Erases a point from the set.
    /// @param p the point to erase.
    /// @return 1 if the point was erased, or 0 otherwise.
    Size erase( Point p )
    {
      const Integer x = p[myAxis];
      p[myAxis] = 0;
      const auto row = myData.find( p );
      if ( row == myData.end() ) return 0;
      const Size removed = row->second.erase( x );
      if ( row->second.empty() ) myData.erase( row );
      return removed;
    }

    /// @param pos a dereferenceable iterator into this set.
    /// @return an iterator to the next point, or end().
    iterator erase( const_iterator pos )
    {
      auto next = pos;
      return erase( pos, ++next );
    }

    /// Erases a half-open range of points without enumerating them.
    /// @param first,last the boundaries of a valid range in this set.
    /// @return the position previously designated by @a last, or end().
    iterator erase( const_iterator first, const_iterator last )
    {
      if ( first == last ) return last;
      const Integer lo = *first.myCoordinate;
      const bool toEnd = last.myRow == myData.end();
      const Integer next = toEnd ? Integer{} : *last.myCoordinate;
      auto start = myData.find( first.myRow->first );

      if ( start == last.myRow )
        {
          // A nonempty range within a row guarantees next - 1 is representable.
          start->second.erase( lo, Integer( next - 1 ) );
          return iterator( this, start, start->second.lower_bound( next ) );
        }

      // The boundary rows may survive. Complete interior rows can be dropped
      // with a single map erase, regardless of their point cardinalities.
      const Integer hi = start->second.data().back().second;
      start->second.erase( lo, hi );
      const auto middle = start->second.empty() ? start : std::next( start );
      auto finish = myData.erase( middle, last.myRow );
      if ( toEnd ) return end();
      const Integer firstOnRow = finish->second.data().front().first;
      if ( firstOnRow < next )
        finish->second.erase( firstOnRow, Integer( next - 1 ) );
      return rowBegin( finish );
    }

    /// Eliminates rows that contains no element.
    void purge()
    {
      for ( auto it = myData.begin(), itE = myData.end(); it != itE; )
        if ( it->second.empty() )
          it = myData.erase( it );
        else ++it;
    }

    /// @}

    //------------------- set operations --------------------------------
  public:
    /// @name set operations
    /// @{

    /// Performs the union of set \a other with this object.
    /// @param other any intervals
    /// @return a reference to this object
    ///
    /// @throws std::invalid_argument if the sets use different axes.
    Self& add( const Self& other )
    {
      requireSameAxis( other );
      for ( const auto& pV : other.myData )
        {
          const Point& p = pV.first;
          auto it = myData.find( p );
          if ( it != myData.end() )
            it->second.add( pV.second );
          else
            myData.emplace( p, pV.second );
        }
      return *this;
    }

    /// Subtract set \a other from this object.
    /// @param other any intervals
    /// @return a reference to this object
    ///
    /// @throws std::invalid_argument if the sets use different axes.
    Self& subtract( const Self& other )
    {
      requireSameAxis( other );
      if ( this == &other )
        {
          clear();
          return *this;
        }
      for ( const auto& pV : other.myData )
        {
          const Point& p = pV.first;
          auto it = myData.find( p );
          if ( it != myData.end() )
            {
              it->second.subtract( pV.second );
              if ( it->second.empty() ) myData.erase( it );
            }
        }
      return *this;
    }

    /// Performs the set union between this and other.
    /// @param other any other integral set represented by intervals
    /// @return the set union between this and other.
    ///
    /// @throws std::invalid_argument if the sets use different axes.
    Self set_union( const Self& other ) const
    {
      requireSameAxis( other );
      Self U = *this;
      U.add( other );
      return U;
    }

    /// Performs the set difference between this and other.
    /// @param other any other integral set represented by intervals
    /// @return the set difference between this and other.
    ///
    /// @throws std::invalid_argument if the sets use different axes.
    Self set_difference( const Self& other ) const
    {
      requireSameAxis( other );
      Self U = *this;
      U.subtract( other );
      return U;
    }

    /// Computes the intersection with another set.
    /// @param other the other lattice set.
    /// @return the points common to both sets.
    /// @throws std::invalid_argument if the sets use different axes.
    Self set_intersection( const Self& other ) const
    {
      requireSameAxis( other );
      Self result( myAxis );
      auto a = myData.begin();
      auto b = other.myData.begin();
      const auto less = myData.key_comp();
      while ( a != myData.end() && b != other.myData.end() )
        {
          if ( less( a->first, b->first ) ) ++a;
          else if ( less( b->first, a->first ) ) ++b;
          else
            {
              auto row = a->second.set_intersection( b->second );
              if ( !row.empty() )
                result.myData.emplace_hint( result.myData.end(), a->first, std::move( row ) );
              ++a;
              ++b;
            }
        }
      return result;
    }

    /// Performs the set symmetric difference between this and other.
    /// @param other any other integral set represented by intervals
    /// @return the set symmetric difference between this and other.
    ///
    /// @throws std::invalid_argument if the sets use different axes.
    Self set_symmetric_difference( const Self& other ) const
    {
      requireSameAxis( other );
      Self A_minus_B = *this;
      A_minus_B.subtract( other );
      Self B_minus_A = other;
      B_minus_A.subtract( *this );
      return A_minus_B.add( B_minus_A );
    }

    /// @param other any other lattice set represented by intervals
    /// @return 'true' iff this lattice set includes the lattice set \a other.
    ///
    /// @throws std::invalid_argument if the sets use different axes.
    bool includes( const Self& other ) const
    {
      requireSameAxis( other );
      for ( const auto& pV : other.myData )
        {
          const Point& p = pV.first;
          const auto  it = myData.find( p );
          if ( it == myData.cend() )                return false;
          if ( ! it->second.includes( pV.second ) ) return false;
        }
      return true;
    }

    /// @param other any other integral set represented by intervals
    /// @return 'true' iff both sets contain the same points.
    /// @throws std::invalid_argument if the sets use different axes.
    bool equals( const Self& other ) const
    {
      requireSameAxis( other );
      if ( myData.size() != other.myData.size() ) return false;
      auto it = myData.cbegin();
      for ( const auto& I : other.myData )
        {
          if ( it->first != I.first )            return false;
          if ( ! it->second.equals( I.second ) ) return false;
          ++it;
        }
      return true;
    }

    /// @param other the set to compare.
    /// @return true if both sets contain the same points, regardless of axis.
    /// @note Equal axes allow comparison of the interval representations.
    /// With different axes, membership is checked without allocating point buffers.
    bool operator==( const Self& other ) const
    {
      if ( myAxis == other.myAxis ) return equals( other );
      const Self* first = this;
      const Self* second = &other;
      if ( first->myData.size() < second->myData.size() ) std::swap( first, second );
      for ( auto p : *first ) if ( !second->contains( p ) ) return false;
      for ( auto p : *second ) if ( !first->contains( p ) ) return false;
      return true;
    }

    /// @}

    //------------------- topology operations --------------------------------
  public:
    /// @name topology operations
    /// @{

    /// Consider the set of integers as points, transform them into
    /// pointels in Khalimsky coordinates and build their
    /// star. Afterwards points represent cells with their Khalimsky
    /// coordinates (i.e. even along an axis means closed, odd along
    /// an axis means open). Concretely, points coordinates are
    /// multiplied by two, and all the incident points are added to
    /// this set.
    ///
    /// @return the star of this set of points transformed to
    /// pointels, i.e. the smallest open cell complex containing it.
    /// @throws std::overflow_error if a transformed coordinate is unrepresentable.
    Self starOfPoints() const
    {
      Self C( myAxis );
      // First step, place points as pointels and insert their star along
      // dimension a.
      for ( const auto& [key, row] : myData )
        {
          Point q = key;
          for ( Dimension k = 0; k < dimension; ++k )
            {
              if ( k == myAxis ) continue;
              if constexpr ( std::numeric_limits<Integer>::is_bounded )
                {
                  using Limits = std::numeric_limits<Integer>;
                  // Both neighbors of the doubled coordinate must fit as well.
                  if ( q[k] < Limits::min() / 2 + 1 || q[k] > Limits::max() / 2 )
                    throw std::overflow_error( "LatticeSetByIntervals::starOfPoints" );
                }
              q[k] *= 2;
            }
          C.myData.emplace_hint( C.myData.end(), std::move( q ), row.starOfPoints() );
        }
      C.expandTransverseStar();
      return C;
    }

    /// Consider the set of integers as cells represented by their
    /// Khalimsky coordinates, and build their star.
    ///
    /// @return the star of this set of cells, i.e. the smallest open
    /// cell complex containing it.
    /// @throws std::overflow_error if an incident cell has an unrepresentable coordinate.
    Self starOfCells() const
    {
      Self C( *this );
      // First step, compute star along dimension a.
      for ( auto& pV : C.myData )
        pV.second = pV.second.starOfCells();
      C.expandTransverseStar();
      return C;
    }

    /// Computes the smallest subset whose star contains this set of Khalimsky cells.
    /// @param is_set_open If true, the input must be an open cell complex and
    /// only immediate incidences are examined. If false, its star is built
    /// first, then the same extraction is performed on that open complex.
    /// @return the cells that have no proper face in this set.
    /// @note The general case may require more time and memory for the intermediate star.
    /// @throws std::overflow_error if the general case needs an unrepresentable coordinate.
    Self skeletonOfCells( bool is_set_open = true ) const
    {
      if ( !is_set_open ) return starOfCells().skeletonOfCells( true );
      Self S( *this );
      // Now extracting implicitly its Skel
      for ( const auto& pV : myData )
        {
          const Point&   p = pV.first;
          const auto&    V = pV.second;
          for ( Dimension k = 0; k < dimension; k++ )
            {
              if ( k == myAxis ) continue;
              if ( p[k] % 2 != 0 ) continue;
              // Read the immediate faces from the original complex even
              // if those faces have already been removed from the result.
              for ( int offset : { -1, 1 } )
                {
                  if ( !canStep( p[k], offset ) ) continue;
                  Point q = p;
                  q[k] += offset;
                  auto neighbor = S.myData.find( q );
                  if ( neighbor != S.myData.end() ) neighbor->second.subtract( V );
                }
            }
        }

      // In a nonsingleton interval every odd cell has an even neighbor.
      // Surviving even coordinates are emitted in order as singleton intervals.
      for ( auto& [key, row] : S.myData )
        {
          Intervals skeleton;
          for ( const auto& [lo, hi] : row.data() )
            {
              if ( lo == hi )
                {
                  skeleton.insert( lo, hi );
                  continue;
                }
              Integer first = lo;
              Integer last = hi;
              if ( first % 2 != 0 ) ++first;
              if ( last % 2 != 0 ) --last;
              for ( Integer x = first; ; x += 2 )
                {
                  skeleton.insert( x, x );
                  if ( x == last ) break; // Do not increment past the upper bound.
                }
            }
          row = std::move( skeleton );
        }
      // Erase empty stacks
      S.purge();
      return S;
    }

    /// @return all vertices of the stored Khalimsky cells, in lexicographic order.
    /// @throws std::overflow_error if the number of vertices does not fit in Size.
    PointRange extremaOfCells() const
    {
      Self vertices( myAxis );
      for ( const auto& [key, row] : myData )
        {
          Intervals axialVertices;
          // The vertices of a run of cells fill one integer interval.
          for ( const auto& [lo, hi] : row.data() )
            axialVertices.insert( floorHalf( lo ), ceilHalf( hi ) );
          vertices.myData.emplace_hint( vertices.myData.end(), key, std::move( axialVertices ) );
        }

      for ( Dimension k = 0; k < dimension; ++k )
        {
          if ( k == myAxis ) continue;
          Container next;
          for ( const auto& [key, row] : vertices.myData )
            {
              Point q = key;
              q[k] = floorHalf( key[k] );
              next[q].add( row );
              if ( key[k] % 2 != 0 )
                {
                  ++q[k];
                  next[q].add( row );
                }
            }
          vertices.myData.swap( next );
        }

      auto result = vertices.toPointRange();
      std::sort( result.begin(), result.end() );
      return result;
    }

    /// @}

    //------------------- specific services (interval insertion, removal) -------------
  public:
    /// @name specific services (interval insertion, removal)
    /// @{

    /// @note Specific to this data structure.
    /// @return an evaluation of the memory usage of this data structure.
    size_type memory_usage() const noexcept
    {
      size_type nb = 0;
      for ( const auto& pV : myData )
        {
          nb += sizeof( Interval )  * pV.second.capacity() + sizeof( void* );
          nb += sizeof( pV ) + sizeof( void* );
        }
      nb += sizeof( Self );
      return nb;
    }

    /// Accesses an existing row without modifying the set.
    /// @param q any point on the row.
    /// @return the intervals along the row containing @a q.
    /// @throws std::out_of_range if the row is absent.
    const Intervals& at( Point q ) const
    {
      q[ myAxis ] = 0;
      return myData.at( q );
    }

    /// Replaces the intervals on a row. An empty replacement removes the row.
    /// @param q any point on the row.
    /// @param row the replacement intervals.
    void setRow( Point q, Intervals row )
    {
      q[ myAxis ] = 0;
      if ( row.empty() ) myData.erase( q );
      else myData.insert_or_assign( std::move( q ), std::move( row ) );
    }

    /// Reset the intervals for a given point.
    /// @param p any point
    ///
    /// @note After this operation, there is no lattice point on the row
    /// containing point \a p.
    void reset( Point p )
    {
      p[ myAxis ] = 0;
      auto it = myData.find( p );
      if ( it != myData.end() ) myData.erase( it );
    }


    /// @}

  private:
    /// @param axis the proposed row axis.
    /// @return the validated axis.
    /// @throws std::invalid_argument if the axis is outside [0, dimension).
    static Dimension checkedAxis( Dimension axis )
    {
      if ( !std::in_range<std::size_t>( axis ) || axis >= dimension )
        throw std::invalid_argument( "LatticeSetByIntervals: invalid axis" );
      return axis;
    }

    /// @param other the other lattice set.
    /// @throws std::invalid_argument if the sets use different axes.
    void requireSameAxis( const Self& other ) const
    {
      if ( myAxis != other.myAxis )
        throw std::invalid_argument( "LatticeSetByIntervals: different row axes" );
    }

    /// @param x the starting coordinate.
    /// @param offset the step, either -1 or 1.
    /// @return whether the neighboring coordinate is representable.
    static bool canStep( const Integer& x, int offset )
    {
      if constexpr ( std::numeric_limits<Integer>::is_bounded )
        return offset < 0 ? x != std::numeric_limits<Integer>::min()
                          : x != std::numeric_limits<Integer>::max();
      else return true;
    }

    /// Expands the star along all axes except the row axis.
    /// @throws std::overflow_error if an incident coordinate is unrepresentable.
    void expandTransverseStar()
    {
      for ( Dimension k = 0; k < dimension; ++k )
        {
          if ( k == myAxis ) continue;
          for ( const auto& [key, row] : myData )
            {
              // New map entries are odd on this axis. They can receive
              // unions during this pass, but never become sources.
              if ( key[k] % 2 != 0 ) continue;
              for ( int offset : { -1, 1 } )
                {
                  if ( !canStep( key[k], offset ) )
                    throw std::overflow_error( "LatticeSetByIntervals: star coordinate overflow" );
                  Point q = key;
                  q[k] += offset;
                  myData[q].add( row );
                }
            }
        }
    }

    /// @param x an integer coordinate.
    /// @return the floor of x divided by two.
    static Integer floorHalf( const Integer& x )
    {
      Integer result = x / 2;
      if ( x % 2 < 0 ) --result;
      return result;
    }

    /// @param x an integer coordinate.
    /// @return the ceiling of x divided by two.
    static Integer ceilHalf( const Integer& x )
    {
      Integer result = x / 2;
      if ( x % 2 > 0 ) ++result;
      return result;
    }

    /// @param row an iterator to a nonempty row or to the end of the map.
    /// @return the first point of @a row, or end().
    iterator rowBegin( RowConstIterator row ) const
    {
      return row == myData.end() ? end() : iterator( this, row, row->second.begin() );
    }

    /// The axis along which data is stacked in intervals
    Dimension myAxis;
    /// Associate to each point its sequences of intervals
    Container myData;
  };

} // namespace DGtal


///////////////////////////////////////////////////////////////////////////////
// Includes inline functions.

//                                                                           //
///////////////////////////////////////////////////////////////////////////////

#endif // !defined LatticeSetByIntervals_h

#undef LatticeSetByIntervals_RECURSES
#endif // else defined(LatticeSetByIntervals_RECURSES)
