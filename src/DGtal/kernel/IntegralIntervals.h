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
 * @file IntegralIntervals.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5807), University of Savoie, France
 *
 * @date 2020/04/24
 *
 * Header file for class IntegralIntervals.
 */

#if defined(IntegralIntervals_RECURSES)
#error Recursive header files inclusion detected in IntegralIntervals.h
#else // defined(IntegralIntervals_RECURSES)
/** Prevents recursive inclusion of headers. */
#define IntegralIntervals_RECURSES

#if !defined IntegralIntervals_h
/** Prevents repeated inclusion of headers. */
#define IntegralIntervals_h

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <ostream>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace DGtal
{

  /////////////////////////////////////////////////////////////////////////////
  // template class IntegralIntervals
  /**
     Description of template class 'IntegralIntervals' <p> \brief Aim:

     A class that represents a set of integers using intervals.  For
     instance the set X={-3,-2,0,1,2,4,7,8} is represented as the
     sorted vector ((-3,-2),(0,2),(4,4),(7,8)).

     Inserting -1 into X induced the sorted vector ((-3,2),(4,4),(7,8)).

     @tparam TInteger a signed built-in integer or an unbounded signed integer such as boost::multiprecision::cpp_int

     @note Useful to represent points of (especially convex) lattice
     polytopes or points of digital sets.
  */
  template < typename TInteger >
  class IntegralIntervals
  {
  public:
    static_assert(std::numeric_limits<TInteger>::is_integer
                  && std::numeric_limits<TInteger>::is_signed
                  && (std::is_integral_v<TInteger>
                      || !std::numeric_limits<TInteger>::is_bounded),
                  "Use a signed built-in integer or an unbounded signed integer");

    typedef TInteger Integer;
    using Self      = IntegralIntervals< Integer >;
    using Interval  = std::pair<Integer,Integer>;
    using Container = std::vector< Interval >;
    using Size      = std::size_t;
    using CIterator = typename Container::const_iterator;
    using IntegerRange = std::vector< Integer >;

    using key_type = Integer;
    using value_type = Integer;
    using size_type = Size;
    using difference_type = std::ptrdiff_t;

    /// Iterates over the integers in increasing order, with C++20 bidirectional traversal.
    /// Dereferencing returns a copy of the integer.
    /// @warning Any change to the stored intervals invalidates all iterators.
    class const_iterator
    {
      friend class IntegralIntervals;
      const Self* owner = nullptr;
      Size index = 0; // The interval count marks the past-the-end position.
      Integer value{};

      /// Constructs an iterator at a position in the interval storage.
      /// @param set the owning set.
      /// @param i the interval index, or the interval count for the past-the-end position.
      /// @param x the current value, ignored at the past-the-end position.
      const_iterator(const Self* set, Size i, Integer x)
        : owner(set), index(i), value(std::move(x)) {}

    public:
      using iterator_concept = std::bidirectional_iterator_tag;
      using iterator_category = std::input_iterator_tag;
      using value_type = Integer;
      using difference_type = std::ptrdiff_t;
      using reference = Integer;
      using pointer = void;

      /// Constructs an iterator that is not associated with a set.
      const_iterator() = default;
      /// @return a copy of the current integer.
      /// @pre This iterator is dereferenceable.
      Integer operator*() const { return value; }

      /// Advances to the next integer or to the past-the-end position.
      /// @pre This iterator is dereferenceable.
      /// @return a reference to this iterator.
      const_iterator& operator++()
      {
        const auto& intervals = owner->myData;
        if (value == intervals[index].second)
        {
          ++index;
          if (index < intervals.size()) value = intervals[index].first;
        }
        else ++value;
        return *this;
      }

      /// Advances to the next position.
      /// @pre This iterator is dereferenceable.
      /// @return the iterator before advancement.
      const_iterator operator++(int)
      {
        auto previous = *this;
        ++*this;
        return previous;
      }

      /// Moves to the preceding integer.
      /// @pre This iterator has a predecessor. The past-the-end iterator of a nonempty set satisfies this condition.
      /// @return a reference to this iterator.
      const_iterator& operator--()
      {
        const auto& intervals = owner->myData;
        if (index == intervals.size() || value == intervals[index].first)
        {
          --index;
          value = intervals[index].second;
        }
        else --value;
        return *this;
      }

      /// Moves to the preceding integer.
      /// @pre This iterator has a predecessor.
      /// @return the iterator before decrement.
      const_iterator operator--(int)
      {
        auto previous = *this;
        --*this;
        return previous;
      }

      /// @param other the iterator to compare with this iterator.
      /// @return 'true' if both iterators designate the same position in the same set, or if both are default-constructed.
      bool operator==(const const_iterator& other) const
      {
        return owner == other.owner && index == other.index
          && (!owner || index == owner->myData.size() || value == other.value);
      }
    };

    using iterator = const_iterator;
    using const_reverse_iterator = std::reverse_iterator<const_iterator>;
    using reverse_iterator = const_reverse_iterator;

    /// @return an iterator to the smallest integer, or end() if the set is empty.
    iterator begin() const
    {
      return empty() ? end() : iterator(this, 0, myData.front().first);
    }

    /// @return the past-the-end iterator for increasing traversal.
    iterator end() const { return iterator(this, myData.size(), Integer{}); }
    /// @return the same iterator as begin().
    const_iterator cbegin() const { return begin(); }
    /// @return the same iterator as end().
    const_iterator cend() const { return end(); }
    /// @return a reverse iterator to the largest integer, or rend() if the set is empty.
    reverse_iterator rbegin() const { return reverse_iterator(end()); }
    /// @return the past-the-end iterator for decreasing traversal.
    reverse_iterator rend() const { return reverse_iterator(begin()); }
    /// @return the same iterator as rbegin().
    const_reverse_iterator crbegin() const { return rbegin(); }
    /// @return the same iterator as rend().
    const_reverse_iterator crend() const { return rend(); }

    /// Default Constructor
    IntegralIntervals() = default;

    /// Copy constructor
    /// @param other any other object.
    IntegralIntervals( const Self & other ) = default;

    /// Move constructor
    /// @param other any other object.
    IntegralIntervals( Self&& other ) = default;

    /// Assignment
    /// @param other any other object.
    /// @return a reference to this object.
    Self& operator=( const Self & other ) = default;

    /// Move assignment
    /// @param other any other object.
    /// @return a reference to this object.
    Self& operator=( Self&& other ) = default;

    /// Constructs a set from a list of integers.
    /// @param values the integers to insert.
    IntegralIntervals(std::initializer_list<Integer> values)
      : IntegralIntervals(values.begin(), values.end()) {}

    /// Constructor from range
    /// @tparam InputIterator the type of forward iterator on a range of integer values.
    /// @param it,itE the range of integer values.
    /// @note values may not be sorted, duplicates are possible.
    template <typename InputIterator>
    IntegralIntervals( InputIterator it, InputIterator itE )
    {
      if ( it == itE ) return;
      Integer first = *it;
      Integer last  = *it;
      for ( ++it; it != itE; ++it )
        {
          Integer x = *it;
          if ( first <= x && x <= last ) continue;
          if ( last < x && x == last+1 )  { last = x;  continue; }
          if ( x < first && x == first-1 ) { first = x; continue; }
          insert( first, last );
          first = x;
          last  = x;
        }
      insert( first, last );
    }

    /// Clears the data structure.
    void clear() { myData.clear(); }

    /// @return a const reference to the sorted, disjoint, nonadjacent closed intervals.
    const Container& data() const { return myData; }

    /// @return 'true' if the set contains no element
    bool empty() const { return myData.empty(); }

    /// @return the cardinality, in time linear in the number of intervals.
    /// @throws std::overflow_error if the cardinality does not fit in Size.
    Size size() const
    {
      // Just counts the size of each interval, but takes care of possible overflow.
      Size total = 0;
      for (const auto& [lo, hi] : myData)
      {
        const Size available = std::numeric_limits<Size>::max() - total;
        if constexpr (std::is_integral_v<Integer>)
        {
          using U = std::make_unsigned_t<Integer>;
          // The unsigned difference represents hi - lo even across zero.
          const U span = static_cast<U>(static_cast<U>(hi) - static_cast<U>(lo));
          if (span >= available) throw std::overflow_error("IntegralIntervals::size");
          total += static_cast<Size>(span) + 1;
        }
        else // unbounded integer type
        {
          const Integer span = hi - lo;
          if (span >= Integer(available)) throw std::overflow_error("IntegralIntervals::size");
          total += static_cast<Size>(span) + 1;
        }
      }
      return total;
    }

    /// @return the number of intervals that can be stored without reallocating.
    Size capacity() const
    {
      return myData.capacity();
    }

    /// @return 'true' if the set of integers is convex, i.e. empty or one interval.
    bool isConvex() const
    {
      return myData.size() <= 1;
    }

    /// @return the set of integers
    std::set<Integer> integerSet() const
    {
      std::set<Integer> S;
      for ( const auto& I : myData )
        for (Integer x = I.first; ; ++x)
          { // faster insertion at end of set, since it is sorted
          S.emplace_hint(S.end(), x);
          if (x == I.second) break;
        }
      return S;
    }
    /// @return the set of integers as a vector
    std::vector<Integer> integerVector() const
    {
      std::vector<Integer> S;
      for ( const auto& I : myData )
        for (Integer x = I.first; ; ++x)
        {
          S.push_back(x);
          if (x == I.second) break;
        }
      return S;
    }

    /// @param x the integer to look up.
    /// @return 'true' iff the set contains @a x.
    bool contains(const Integer& x) const
    {
      const Size i = lowerIndex(x);
      return i < myData.size() && myData[i].first <= x;
    }

    /// @param x the integer to look up.
    /// @return 1 if the set contains @a x, and 0 otherwise.
    Size count(const Integer& x) const { return contains(x) ? 1 : 0; }

    /// @param x the integer to look up.
    /// @return an iterator to @a x if it is present, or end() otherwise.
    iterator find(const Integer& x) const
    {
      const Size i = lowerIndex(x);
      return i < myData.size() && myData[i].first <= x ? iterator(this, i, x) : end();
    }

    /// @param x the integer to look up.
    /// @return an iterator to the first integer greater than or equal to @a x, or end().
    iterator lower_bound(const Integer& x) const
    {
      const Size i = lowerIndex(x);
      if (i == myData.size()) return end();
      return iterator(this, i, std::max(x, myData[i].first));
    }

    /// @param x the integer to look up.
    /// @return an iterator to the first integer strictly greater than @a x, or end().
    iterator upper_bound(const Integer& x) const { return equal_range(x).second; }

    /// @param x the integer to look up.
    /// @return the half-open range of elements equal to @a x. If @a x is absent, both iterators equal lower_bound(x).
    std::pair<iterator, iterator> equal_range(const Integer& x) const
    {
      auto first = lower_bound(x);
      auto last = first;
      if (first.index != myData.size() && first.value == x) ++last;
      return {std::move(first), std::move(last)};
    }

    /// Inserts an integer into the set.
    /// @param x the integer to insert.
    /// @return an iterator to @a x and a flag that is 'true' iff @a x was newly inserted.
    std::pair<iterator, bool> insert(Integer x)
    {
      const auto [index, inserted] = insertInterval({x, x});
      return {iterator(this, index, std::move(x)), inserted};
    }

    /// Inserts all integers in a closed interval.
    /// @param lo,hi the inclusive endpoints.
    /// @pre @a lo is less than or equal to @a hi.
    void insert(Integer lo, Integer hi)
    {
      insertInterval({std::move(lo), std::move(hi)});
    }

    /// Inserts all integers in a closed interval.
    /// @param interval the interval to insert.
    /// @pre The first endpoint is less than or equal to the second.
    void insert(Interval interval) { insertInterval(std::move(interval)); }

    /// Inserts the integers in a half-open range.
    /// @tparam InputIterator an input iterator over values convertible to Integer.
    /// @param first,last the bounds of the range.
    template <std::input_iterator InputIterator>
    void insert(InputIterator first, InputIterator last)
    {
      add(Self(first, last));
    }

    /// Inserts the integers in a list.
    /// @param values the integers to insert.
    void insert(std::initializer_list<Integer> values)
    {
      insert(values.begin(), values.end());
    }

    /// Erases an integer from the set.
    /// @param x the integer to erase.
    /// @return 1 if an integer was erased, and 0 otherwise.
    Size erase(Integer x) { return eraseInterval({x, x}) ? 1 : 0; }

    /// Erases all integers in a closed interval.
    /// @param lo,hi the inclusive endpoints.
    /// @pre @a lo is less than or equal to @a hi.
    void erase(Integer lo, Integer hi)
    {
      eraseInterval({std::move(lo), std::move(hi)});
    }

    /// Erases all integers in a closed interval.
    /// @param interval the interval to erase.
    /// @pre The first endpoint is less than or equal to the second.
    void erase(Interval interval) { eraseInterval(std::move(interval)); }

    /// Erases the integer at a given position.
    /// @param pos a dereferenceable iterator into this set.
    /// @return an iterator to the following integer, or end() if none remains.
    iterator erase(const_iterator pos)
    {
      const Integer x = *pos;
      eraseInterval({x, x});
      return lower_bound(x);
    }

    /// Erases the integers in a half-open range.
    /// @param first,last the bounds of a valid range in this set.
    /// @return an iterator to the integer previously designated by @a last, or end() if @a last was past the end.
    iterator erase(const_iterator first, const_iterator last)
    {
      if (first == last) return last;
      const bool toEnd = last.index == myData.size();
      const Integer next = last.value;
      // In a nonempty range with a dereferenceable last, next has a predecessor.
      const Integer hi = toEnd ? myData.back().second : Integer(next - 1);
      eraseInterval({first.value, hi});
      return toEnd ? end() : lower_bound(next);
    }

    /// Replaces this set with its union with @a other.
    /// @param other the set to add.
    /// @return a reference to this object.
    Self& add(const Self& other)
    {
      if (this != &other && !other.empty()) *this = set_union(other);
      return *this;
    }

    /// Removes all integers in @a other from this set.
    /// @param other the set to subtract.
    /// @return a reference to this object.
    Self& subtract(const Self& other)
    {
      if (this == &other) clear();
      else if (!empty() && !other.empty()) *this = set_difference(other);
      return *this;
    }

    /// @param other the second operand.
    /// @return the union of the two sets.
    /// @note The number of interval operations is linear in the total number of input intervals.
    Self set_union(const Self& other) const
    {
      if (this == &other) return *this;
      Self result;
      auto a = myData.begin();
      auto b = other.myData.begin();
      while (a != myData.end() && b != other.myData.end())
      {
        if (b->first < a->first) result.append(*b++);
        else result.append(*a++);
      }
      while (a != myData.end()) result.append(*a++);
      while (b != other.myData.end()) result.append(*b++);
      return result;
    }

    /// @param other the second operand.
    /// @return the integers in this set that do not belong to @a other.
    /// @note The number of interval operations is linear in the total number of input intervals.
    Self set_difference(const Self& other) const
    {
      Self result;
      if (this == &other) return result;
      auto b = other.myData.begin();
      const auto endB = other.myData.end();
      for (const auto& [lo, hi] : myData)
      {
        while (b != endB && b->second < lo) ++b;
        if (b == endB || hi < b->first)
        {
          result.myData.emplace_back(lo, hi);
          continue;
        }

        Integer start = lo;
        while (b != endB && b->first <= hi)
        {
          if (start < b->first)
            result.myData.emplace_back(start, Integer(b->first - 1));
          // Keep b in place if it may also cover the next source interval.
          if (hi <= b->second) break;
          start = b->second + 1;
          ++b;
        }
        if (b == endB || hi < b->first)
          result.myData.emplace_back(std::move(start), hi);
      }
      return result;
    }

    /// @param other the second operand.
    /// @return the intersection of the two sets.
    /// @note The number of interval operations is linear in the total number of input intervals.
    Self set_intersection(const Self& other) const
    {
      Self result;
      auto a = myData.begin();
      auto b = other.myData.begin();
      while (a != myData.end() && b != other.myData.end())
      {
        const Integer& lo = std::max(a->first, b->first);
        const Integer& hi = std::min(a->second, b->second);
        if (lo <= hi) result.myData.emplace_back(lo, hi);
        if (a->second < b->second) ++a;
        else ++b;
      }
      return result;
    }

    /// @param other the second operand.
    /// @return the symmetric difference of the two sets.
    /// @note The number of interval operations is linear in the total number of input intervals.
    Self set_symmetric_difference(const Self& other) const
    {
      return set_difference(other).set_union(other.set_difference(*this));
    }

    /// Consider the set of integers as points, transform them into
    /// pointels in Khalimsky coordinates and build their star. All
    /// integers are multiplied by two. All doubled integers are
    /// completed with their immediately inferior and superior value.
    ///
    /// @return the star of these points.
    /// @throws std::overflow_error if a transformed bound is unrepresentable.
    Self starOfPoints() const
    {
      Self result;
      result.myData.reserve(myData.size());
      for (const auto& [lo, hi] : myData)
      {
        if constexpr (std::is_integral_v<Integer>)
        {
          using Limits = std::numeric_limits<Integer>;
          if (lo < Limits::min() / 2 + 1 || hi > Limits::max() / 2)
            throw std::overflow_error("IntegralIntervals::starOfPoints");
          result.myData.emplace_back(lo + (lo - 1), hi + hi + 1);
        }
        else
          result.myData.emplace_back(Integer(2 * lo - 1), Integer(2 * hi + 1));
      }
      return result;
    }

    /// Build the star of cells stored in Khalimsky coordinates.
    /// @throws std::overflow_error if a transformed bound is unrepresentable.
    Self starOfCells() const
    {
      Self result;
      result.myData.reserve(myData.size());
      for (auto interval : myData)
      {
        if (interval.first % 2 == 0)
        {
          if constexpr (std::is_integral_v<Integer>)
            if (interval.first == std::numeric_limits<Integer>::min())
              throw std::overflow_error("IntegralIntervals::starOfCells");
          --interval.first;
        }
        if (interval.second % 2 == 0) ++interval.second;
        result.append(std::move(interval));
      }
      return result;
    }

    /// Return the integer coordinates of the vertices of the stored cells.
    IntegerRange extremaOfCells() const
    {
      IntegerRange result;
      for (const auto& [lo, hi] : myData)
      {
        // Round the two halves outward to reach the extreme pointels.
        Integer x = lo / 2;
        Integer last = hi / 2;
        if (lo % 2 < 0) --x;
        if (hi % 2 > 0) ++last;
        for (;; ++x)
        {
          if (result.empty() || result.back() != x) result.push_back(x);
          if (x == last) break;
        }
      }
      return result;
    }

    /// @param other any other integral set represented by intervals
    /// @return 'true' iff this integer set includes the integer set \a other.
    bool includes( const Self& other ) const
    {
      auto it = myData.cbegin();
      for ( const auto& I : other.myData )
        {
          // Find possible interval
          while ( it != myData.cend() && it->second < I.second ) ++it;
          if ( it == myData.cend() )  return false;
          if ( I.first < it->first ) return false;
        }
      return true;
    }

    /// @param other the set to compare with this set.
    /// @return 'true' iff both sets contain the same integers.
    bool operator==(const Self& other) const { return equals(other); }

    /// @param other the set to compare with this set.
    /// @return 'true' iff both sets contain the same integers.
    bool equals( const Self& other ) const
    {
      if ( myData.size() != other.myData.size() ) return false;
      auto it = myData.cbegin();
      for ( const auto& I : other.myData )
        {
          if ( it->first != I.first || it->second != I.second ) return false;
          ++it;
        }
      return true;
    }

    // ----------------------- Interface --------------------------------------
public:

    /**
     * Writes/Displays the object on an output stream.
     * @param out the output stream where the object is written.
     */
    void selfDisplay ( std::ostream & out ) const
    {
      out << "[";
      for ( const auto& I : myData )
        out << " (" << I.first << "," << I.second << ")";
      out << " ]";
    }

    /// @return 'true' iff the intervals are consistent and sorted.
    bool isValid() const
    {
      for ( const auto& I : myData )
        if ( I.first > I.second ) return false;
      for ( Size i = 1; i < myData.size(); i++ )
        {
          if ( !hasGap(myData[i-1].second, myData[i].first) )
            return false;
        }
      return true;
    }

  private:
    /// @param right the right endpoint of the first interval.
    /// @param left the left endpoint of the second interval.
    /// @return 'true' iff there is an integer strictly between @a right and @a left, in that order.
    static bool hasGap(const Integer& right, const Integer& left)
    {
      // The strict order guarantees that right + 1 is representable.
      return right < left && right + 1 < left;
    }

    /// @param x the integer to look up.
    /// @return the index of the first interval whose right endpoint is at least @a x, or the interval count.
    Size lowerIndex(const Integer& x) const
    {
      const auto first = std::lower_bound(
        myData.begin(), myData.end(), x,
        [](const Interval& interval, const Integer& value) {
          return interval.second < value;
        });
      return static_cast<Size>(first - myData.begin());
    }

    /// Appends an interval and coalesces it with the tail if needed.
    /// @param interval the closed interval to append.
    /// @pre The interval is valid and its left endpoint is at least the left endpoint of the current tail, if any.
    void append(Interval interval)
    {
      if (myData.empty() || hasGap(myData.back().second, interval.first))
        myData.push_back(std::move(interval));
      else if (myData.back().second < interval.second)
        myData.back().second = std::move(interval.second);
    }

    /// Inserts a closed interval and coalesces overlapping or adjacent intervals.
    /// @param interval the interval to insert.
    /// @pre The first endpoint is less than or equal to the second.
    /// @return the index of the interval containing the inserted values and a flag indicating whether the set grew.
    std::pair<Size, bool> insertInterval(Interval interval)
    {
      if (myData.empty() || hasGap(myData.back().second, interval.first))
      {
        myData.push_back(std::move(interval));
        return {myData.size() - 1, true};
      }

      auto first = std::lower_bound(
        myData.begin(), myData.end(), interval.first,
        [](const Interval& current, const Integer& lo) {
          return hasGap(current.second, lo);
        });
      const Size index = static_cast<Size>(first - myData.begin());
      if (hasGap(interval.second, first->first))
      {
        myData.insert(first, std::move(interval));
        return {index, true};
      }
      if (first->first <= interval.first && interval.second <= first->second)
        return {index, false};

      if (first->first < interval.first) interval.first = first->first;
      auto last = first;
      do
      {
        if (interval.second < last->second) interval.second = last->second;
        ++last;
      }
      while (last != myData.end() && !hasGap(interval.second, last->first));

      *first = std::move(interval);
      if (++first != last) myData.erase(first, last);
      return {index, true};
    }

    /// Erases a closed interval in a single block deletion or split.
    /// @param interval the interval to erase.
    /// @pre The first endpoint is less than or equal to the second.
    /// @return 'true' iff at least one integer was erased.
    bool eraseInterval(const Interval& interval)
    {
      const Size index = lowerIndex(interval.first);
      if (index == myData.size() || interval.second < myData[index].first)
        return false;

      auto first = myData.begin() + index;
      auto last = first + 1;
      if (first->second < interval.second)
        last = std::upper_bound(
          last, myData.end(), interval.second,
          [](const Integer& hi, const Interval& current) {
            return hi < current.first;
          });

      const bool keepLeft = first->first < interval.first;
      const bool keepRight = interval.second < (last - 1)->second;
      // Compute successor and predecessor bounds only for surviving fragments.
      Integer leftHi{};
      Integer rightLo{};
      if (keepLeft) leftHi = interval.first - 1;
      if (keepRight) rightLo = interval.second + 1;

      if (keepLeft && keepRight && first + 1 == last)
      {
        Interval right{std::move(rightLo), first->second};
        // Insert first, so allocation failure leaves the original interval intact.
        const auto rightIt = myData.insert(last, std::move(right));
        (rightIt - 1)->second = std::move(leftHi);
        return true;
      }

      if (keepLeft)
      {
        first->second = std::move(leftHi);
        ++first;
      }
      if (keepRight)
      {
        --last;
        last->first = std::move(rightLo);
      }
      if (first != last) myData.erase(first, last);
      return true;
    }

    /// The sorted sequence of integral intervals
    Container myData;
  };

  /**
   * Overloads 'operator<<' for displaying objects of class 'IntegralIntervals'.
   * @param out the output stream where the object is written.
   * @param object the object of class 'IntegralIntervals' to write.
   * @return the output stream after the writing.
   */
  template <typename TInteger>
  std::ostream&
  operator<< ( std::ostream & out, const IntegralIntervals<TInteger> & object )
  {
    object.selfDisplay( out );
    return out;
  }

} // namespace DGtal


///////////////////////////////////////////////////////////////////////////////
// Includes inline functions.

//                                                                           //
///////////////////////////////////////////////////////////////////////////////

#endif // !defined IntegralIntervals_h

#undef IntegralIntervals_RECURSES
#endif // else defined(IntegralIntervals_RECURSES)
