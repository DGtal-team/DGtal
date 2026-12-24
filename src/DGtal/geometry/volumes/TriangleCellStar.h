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
 * @file TriangleCellStar.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2026/12/05
 *
 * Cell covers and stars of hulls of one to three lattice points.
 */

#include <algorithm>
#include <array>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/LatticeSetByIntervals.h"
#include "DGtal/geometry/volumes/LatticeSimplexSupports.h"

namespace DGtal::detail
{
  /// Compute cell covers, stars and inclusion for up to three lattice points.
  /// @tparam Space Lattice space of positive ambient dimension D.
  /// @tparam Wide Signed integer type large enough for all intermediate products.
  /// The input count N of compute() is independent of D and of affine rank.
  /// All arithmetic except the final Khalimsky coordinates uses Wide.
  /// See @ref dgtal_triangle_cell_star for the support and interval proofs.
  template <typename Space, typename Wide>
  struct TriangleCellStar
  {
    using Set = LatticeSetByIntervals<Space>;
    using Point = typename Space::Point;
    using Integer = typename Point::Coordinate;
    static constexpr Dimension D = Point::dimension;

    /// @param x Signed value whose magnitude is representable.
    /// @return Absolute value of x.
    static Wide magnitude( Wide x ) { return x < 0 ? -x : x; }

    /// A support inequality with at most two earlier nonzero coefficients.
    /// The coefficient of the current axis is w. A missing second term
    /// has coefficient zero. The bound includes the current odd cell radius.
    struct Cut
    {
      Dimension i, j;
      Wide u, v, w, bound;
      bool strictHull;
    };

    /// Floor division with positive denominator, including negative offsets.
    /// @param x Signed numerator.
    /// @param y Strictly positive divisor.
    /// @return Greatest integer at most x/y.
    static Wide floorDiv( Wide x, Wide y )
    {
      const Wide q = x / y;
      return x < 0 && x % y != 0 ? q-1 : q;
    }

    /// The packing coordinate of q is zero throughout the recursion.
    /// A connected query interval must fit in one maximal stored interval.
    /// @param target Cell set indexed by rows.
    /// @param q Khalimsky row key with packing coordinate set to zero.
    /// @param l First coordinate along the packing axis.
    /// @param r Last coordinate, inclusive, at least l.
    /// @return True if target contains every coordinate from l through r on this row.
    static bool containsRow(const Set& target, const Point& q, Integer l, Integer r)
    {
      const auto it = target.data().find(q);
      if (it == target.data().end()) return false;
      const auto& runs = it->second.data();
      const auto pos = std::lower_bound(runs.begin(), runs.end(), l,
        [](const auto& run, const Integer& x) { return run.second < x; });
      return pos != runs.end() && pos->first <= l && r <= pos->second;
    }

    /// Walk the segment in parameter order. The next event on axis i
    /// occurs at next[i]/length[i]. Advance all tied axes together.
    /// Between events there is exactly one cell, incident to the previous
    /// crossing. Only a target closed under cofaces may skip that cell.
    /// @param a First lattice endpoint.
    /// @param b Last lattice endpoint, possibly equal to a.
    /// @param target Set of Khalimsky cells.
    /// @param open If true, the caller guarantees target contains all cofaces
    /// of each of its cells. Both segment endpoints are always included.
    /// @return True if every cell meeting the closed segment belongs to target.
    /// @throws std::overflow_error If a doubled endpoint coordinate is out of range.
    static bool segment(const Point& a, const Point& b, const Set& target, bool open)
    {
      std::array<Wide,D> length{}, next{};
      std::array<int,D> step{};
      Point q, end;
      for (Dimension i=0; i<D; ++i)
        {
          const Wide x=2*Wide(a[i]), y=2*Wide(b[i]);
          if constexpr (std::numeric_limits<Integer>::is_bounded)
            if (std::min(x,y)<std::numeric_limits<Integer>::lowest()
                || std::max(x,y)>std::numeric_limits<Integer>::max())
              throw std::overflow_error("Segment cell coordinate out of range");
          q[i]=static_cast<Integer>(x);
          end[i]=static_cast<Integer>(y);
          step[i]=(b[i]>a[i])-(b[i]<a[i]);
          length[i]=magnitude(Wide(b[i])-Wide(a[i]));
          next[i]=1;
        }
      if (!target.contains(q) || !target.contains(end)) return false;
      if (a==b) return true;
      for (Dimension i=0; i<D; ++i) q[i]+=step[i];
      for (;;)
        {
          if (!open && !target.contains(q)) return false;
          Dimension k=D;
          for (Dimension i=0; i<D; ++i)
            if (next[i]<length[i] &&
                (k==D || next[i]*length[k]<next[k]*length[i])) k=i;
          if (k==D) return true; // endpoint already checked
          const Wide numerator=next[k], denominator=length[k];
          Point crossing=q;
          for (Dimension i=0; i<D; ++i)
            if (next[i]<length[i] && next[i]*denominator==numerator*length[i])
              {
                crossing[i]+=step[i];
                q[i]+=2*step[i];
                ++next[i];
              }
          if (!target.contains(crossing)) return false;
        }
    }

    /// Construction and inclusion share exactly the same row bounds.
    /// In test mode an empty prefix succeeds and a missing row stops the scan.
    /// The cover consists of cells meeting the hull. The star consists of
    /// cells whose closures meet it. For an open target, cover inclusion
    /// implies star inclusion since every extra cell is a coface.
    /// @tparam N Number of supplied lattice points (1, 2 or 3), counting
    /// repetitions. For example, a triangle in five dimensions has N=3
    /// and D=5, even if its three vertices happen to be collinear.
    /// @tparam Cover Select the cover when true and the star otherwise.
    /// @tparam OpenHull Remove edges and vertices of a triangle. Only this
    /// option requires N=3. A deficient triangle then gives the empty set.
    /// Closed hulls retain their segment or singleton degeneracies.
    /// @tparam Test Check inclusion directly instead of constructing a set.
    /// @param a First lattice point.
    /// @param b Second point. Repeat a for a singleton.
    /// @param c Third point. Repeat either endpoint for a segment or a for a singleton.
    /// @param axis Packing direction. During construction a value at least D
    /// requests a longest coordinate span. During inclusion use the target axis.
    /// @param target Required non-null cell set when Test is true, otherwise unused.
    /// @param assumeOpen Promise that target is closed under taking cofaces.
    /// This permits skipping intermediate cells during segment traversal.
    /// It does not change which boundary points belong to the hull.
    /// @return In construction mode, the selected cells in Khalimsky coordinates.
    /// In test mode, true exactly when target contains them all, including
    /// the vacuous case of an empty query.
    /// @throws std::overflow_error If checked cell bounds exceed the coordinate range.
    /// @see LatticeSimplexSupports
    template<unsigned N=3, bool Cover=false, bool OpenHull=false, bool Test=false>
    static std::conditional_t<Test,bool,Set>
    compute(const Point& a, const Point& b, const Point& c, Dimension axis,
            const Set* target=nullptr, bool assumeOpen=false)
    {
      if constexpr (Test && N==2 && Cover)
        {
          // Preserve compression for nearly axial segments. In particular,
          // a billion consecutive cells on one stored row need one lookup.
          Wide transverse=0;
          for (Dimension i=0; i<D; ++i)
            if (i!=axis)
              transverse=std::max(transverse,magnitude(Wide(b[i])-Wide(a[i])));
          if (magnitude(Wide(b[axis])-Wide(a[axis])) <= 8*(1+transverse))
            return segment(a,b,*target,assumeOpen);
        }
      static_assert( D > 0 );
      const LatticeSimplexSupports<Point,Wide> supports{a,b,c};
      if constexpr (OpenHull)
        {
          static_assert(N==3);
          Dimension i,j;
          if (!supports.pivot(i,j))
            {
              if constexpr (Test) return true;
              else return Set(axis<D ? axis : 0);
            }
        }
      const Point low = a.inf(b).inf(c), high = a.sup(b).sup(c);
      std::array<Wide,D> lo, hi;
      for ( Dimension k=0; k<D; ++k )
        {
          // An unattained extremum excludes the vertex and the outside
          // interval. Constant coordinates still include the common value.
          const int pad = OpenHull && low[k]!=high[k] ? -1 : (Cover ? 0 : 1);
          lo[k] = 2*Wide(low[k])-pad;
          hi[k] = 2*Wide(high[k])+pad;
          if constexpr ( std::numeric_limits<Integer>::is_bounded )
            if ( lo[k] < std::numeric_limits<Integer>::lowest()
                 || hi[k] > std::numeric_limits<Integer>::max() )
              throw std::overflow_error("Hull cells: Khalimsky coordinate out of range");
        }
      if ( axis >= D )
        {
          axis = 0;
          for ( Dimension k=1; k<D; ++k )
            if ( hi[k]-lo[k] > hi[axis]-lo[axis] ) axis = k;
        }
      // Pack the last coordinate. Visit short directions first.
      std::array<Dimension,D> order;
      Dimension next = 0;
      for ( Dimension k=0; k<D; ++k ) if ( k!=axis ) order[next++] = k;
      order[D-1] = axis;
      std::stable_sort(order.begin(),order.end()-1,[&](Dimension i, Dimension j) {
        return hi[i]-lo[i] < hi[j]-lo[j];
      });

      std::array<std::vector<Cut>,D> cuts;
      if constexpr (N>1)
      for ( Dimension t=1; t<D; ++t )
        {
          const Dimension k = order[t];
          auto add = [&](Dimension i, Dimension j, Wide u, Wide v, Wide w, const Point& p, bool varies=false) {
            const Wide h = u*Wide(p[i])+v*Wide(p[j])+w*Wide(p[k]);
            cuts[t].push_back({i,j,u,v,w,2*h+magnitude(w),OpenHull && varies});
          };
          for ( Dimension r=0; r<t; ++r )
            {
              const Dimension i = order[r];
              supports.template edges<N==3>(i,k,
                [&](Wide u, Wide w, const Point& p, bool varies) {
                  add(i,i,u,0,w,p,varies);
                });
              if constexpr (N==3)
                for (Dimension s=r+1; s<t; ++s)
                  {
                    const Dimension j=order[s];
                    supports.plane(i,j,k,
                      [&](Wide u, Wide v, Wide w, const Point& p, bool varies) {
                        add(i,j,u,v,w,p,varies);
                      });
                  }
            }
        }

      auto result = [axis]() {
        if constexpr (Test) return true;
        else return Set(axis);
      }();
      Point q = Point::zero;
      // A fixed prefix cuts the hull by convex slabs. Its projection
      // meets consecutive cells, even when an endpoint is excluded.
      // The star always ends on odd cells. The cover can end on either
      // parity, so compute its two ranges separately before packing.
      auto scan = [&](auto&& self, Dimension t) -> bool {
        const Dimension k = order[t];
        Wide first=lo[k], last=hi[k], evenLo=first, evenHi=last;
        for ( const auto& h : cuts[t] )
          {
            Wide rhs = h.bound-h.u*Wide(q[h.i])-h.v*Wide(q[h.j]);
            if ( q[h.i]%2!=0 ) rhs += magnitude(h.u);
            if ( q[h.j]%2!=0 ) rhs += magnitude(h.v);
            auto restrictRange = [&](Wide bound, Wide& l, Wide& r) {
              if (h.w>0) r=std::min(r,floorDiv(bound,h.w));
              else l=std::max(l,Wide(-floorDiv(bound,-h.w)));
            };
            // Equality requires both supports to be attained. Even if
            // both are unattained, subtract just one from the integer bound.
            // Integer arithmetic turns strictness into subtraction of one.
            restrictRange(rhs-int(Cover || (OpenHull && h.strictHull)),first,last);
            if constexpr (Cover)
              {
                const bool strict=(OpenHull && h.strictHull)
                               || (h.u!=0 && q[h.i]%2!=0)
                               || (h.v!=0 && q[h.j]%2!=0);
                restrictRange(rhs-magnitude(h.w)-int(strict),evenLo,evenHi);
                if (first>last && evenLo>evenHi) return true;
              }
            else if (first>last) return true;
          }
        if ( first%2==0 ) ++first;
        if ( last%2==0 ) --last;
        if constexpr (Cover)
          {
            if (evenLo%2!=0) ++evenLo;
            if (evenHi%2!=0) --evenHi;
            if (evenLo<=evenHi)
              {
                if (first>last) { first=evenLo; last=evenHi; }
                else { first=std::min(first,evenLo); last=std::max(last,evenHi); }
              }
          }
        if ( first>last ) return true;
        if ( t+1==D )
          {
            const Integer l=static_cast<Integer>(first), r=static_cast<Integer>(last);
            if constexpr (Test) return containsRow(*target,q,l,r);
            else
              {
                typename Set::Intervals row;
                row.insert(l,r);
                result.setRow(q,std::move(row));
              }
            return true;
          }
        for ( Wide x=first; x<=last; ++x )
          {
            q[k]=static_cast<Integer>(x);
            if (!self(self,t+1)) return false;
          }
        return true;
      };
      if constexpr (Test) return scan(scan,0);
      else
        {
          scan(scan,0);
          return result;
        }
    }
  };
}
