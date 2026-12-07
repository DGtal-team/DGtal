/**
 * @file TriangleCellStar.h
 * Cell covers and stars of hulls of one to three lattice points.
 */
#pragma once

#include <algorithm>
#include <array>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>
#include "DGtal/base/Common.h"
#include "DGtal/kernel/LatticeSetByIntervals.h"

namespace DGtal::detail
{
  /// Scan the cover or star of a closed triangle, segment or point in any dimension.
  /// All arithmetic except the final Khalimsky coordinates uses Wide.
  /// See @ref dgtal_triangle_cell_star for the support and interval proofs.
  template <typename Space, typename Wide>
  struct TriangleCellStar
  {
    using Set = LatticeSetByIntervals<Space>;
    using Point = typename Space::Point;
    using Integer = typename Point::Coordinate;
    static constexpr Dimension D = Point::dimension;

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
    static Wide floorDiv( Wide x, Wide y )
    {
      const Wide q = x / y;
      return x < 0 && x % y != 0 ? q-1 : q;
    }

    template<unsigned N=3, bool Cover=false, bool OpenHull=false>
    static Set compute( const Point& a, const Point& b, const Point& c, Dimension axis )
    {
      static_assert( D > 0 );
      // An open triangle has no points when its affine rank is below two.
      // Test minors against one nonzero pivot, widening before subtraction.
      if constexpr (OpenHull)
        {
          static_assert(N==3);
          Dimension i=0;
          while (i<D && a[i]==b[i]) ++i;
          bool independent=false;
          if (i<D)
            for (Dimension j=0; j<D; ++j)
              if ((Wide(b[i])-a[i])*(Wide(c[j])-a[j])
                  != (Wide(b[j])-a[j])*(Wide(c[i])-a[i]))
                { independent=true; break; }
          if (!independent) return Set(axis<D ? axis : 0);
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
              // Perpendiculars to projected edges. If the projection is
              // collinear, both signs constrain its supporting line.
              auto edge = [&](const Point& p, const Point& q, const Point& other) {
                const Wide u = Wide(q[k])-Wide(p[k]), w = Wide(p[i])-Wide(q[i]);
                if ( u==0 || w==0 ) return; // zero or already an axial bound
                const Wide side = u*(Wide(other[i])-Wide(p[i]))
                                + w*(Wide(other[k])-Wide(p[k]));
                if ( side<=0 ) add(i,i,u,0,w,p,side!=0);
                if ( side>=0 ) add(i,i,-u,0,-w,p,side!=0);
              };
              // Only a genuine supporting edge excludes equality for
              // the open hull. Projected plane normals are constant.
              edge(a,b,c);
              if constexpr (N==2) continue;
              edge(b,c,a);
              edge(c,a,b);
              for ( Dimension s=r+1; s<t; ++s )
                {
                  const Dimension j = order[s];
                  auto minor = [&](Dimension x, Dimension y) -> Wide {
                    return (Wide(b[x])-Wide(a[x]))*(Wide(c[y])-Wide(a[y]))
                         - (Wide(b[y])-Wide(a[y]))*(Wide(c[x])-Wide(a[x]));
                  };
                  const Wide u=minor(j,k), v=minor(k,i), w=minor(i,j);
                  if ( u==0 || v==0 || w==0 ) continue; // smaller support
                  add(i,j,u,v,w,a);
                  add(i,j,-u,-v,-w,a);
                }
            }
        }

      Set result(axis);
      Point q = Point::zero;
      // A fixed prefix cuts the hull by convex slabs. Its projection
      // meets consecutive cells, even when an endpoint is excluded.
      // The star always ends on odd cells. The cover can end on either
      // parity, so compute its two ranges separately before packing.
      auto scan = [&](auto&& self, Dimension t) -> void {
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
                if (first>last && evenLo>evenHi) return;
              }
            else if (first>last) return;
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
        if ( first>last ) return;
        if ( t+1==D )
          {
            typename Set::Intervals row;
            row.insert(static_cast<Integer>(first),static_cast<Integer>(last));
            result.setRow(q,std::move(row));
            return;
          }
        for ( Wide x=first; x<=last; ++x )
          {
            q[k]=static_cast<Integer>(x);
            self(self,t+1);
          }
      };
      scan(scan,0);
      return result;
    }
  };
}
