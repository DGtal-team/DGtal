/**
 * @file LatticeSimplexSupports.h
 * Sparse support normals shared by ConvexityHelper and TriangleCellStar.
 */
#pragma once
#include "DGtal/base/Common.h"

namespace DGtal::detail
{
  /// Projected normals of a segment or triangle. The caller supplies axial
  /// bounds. Each callback receives the coefficients, a supporting vertex
  /// and whether the functional varies on the hull. See @ref hc_polytopes.
  template<class Point, class Wide>
  struct LatticeSimplexSupports
  {
    const Point& a;
    const Point& b;
    const Point& c;
    static constexpr Dimension D=Point::dimension;

    Wide minor(Dimension i, Dimension j) const
    {
      return (Wide(b[i])-Wide(a[i]))*(Wide(c[j])-Wide(a[j]))
           - (Wide(b[j])-Wide(a[j]))*(Wide(c[i])-Wide(a[i]));
    }

    /// Find a coordinate pair on which projection is injective on the
    /// affine plane. A nonzero pivot in b-a suffices to test all minors.
    bool pivot(Dimension& i, Dimension& j) const
    {
      for (i=0; i<D && a[i]==b[i]; ++i) {}
      if (i<D)
        for (j=0; j<D; ++j)
          if (minor(i,j)!=0) return true;
      return false;
    }

    /// For a segment the caller repeats a as c. Both signs then survive.
    template<bool Triangle, class Emit>
    void edges(Dimension i, Dimension k, Emit emit) const
    {
      auto edge = [&](const Point& p, const Point& q, const Point& other) {
        const Wide u=Wide(q[k])-Wide(p[k]), w=Wide(p[i])-Wide(q[i]);
        if (u==0 || w==0) return; // axial or zero
        const Wide side=u*(Wide(other[i])-Wide(p[i]))
                       +w*(Wide(other[k])-Wide(p[k]));
        if (side<=0) emit(u,w,p,side!=0);
        if (side>=0) emit(-u,-w,p,side!=0);
      };
      edge(a,b,c);
      if constexpr (Triangle) { edge(b,c,a); edge(c,a,b); }
    }

    /// The two signs encode one affine equation. The compact polytope
    /// needs pivot equations even when some coefficients vanish.
    template<class Emit>
    void plane(Dimension i, Dimension j, Dimension k, Emit emit,
               bool keepSparse=false) const
    {
      const Wide u=minor(j,k), v=minor(k,i), w=minor(i,j);
      if (!keepSparse && (u==0 || v==0 || w==0)) return;
      emit(u,v,w,a,false);
      emit(-u,-v,-w,a,false);
    }
  };
}
