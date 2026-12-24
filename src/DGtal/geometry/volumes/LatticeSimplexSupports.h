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
  /// @tparam Point Lattice point type with positive ambient dimension D.
  /// @tparam Wide Signed integer type sufficient for differences, minors
  /// and orientation products. The caller owns the three referenced points
  /// and must keep them alive. Normals are emitted without gcd reduction.
  template<class Point, class Wide>
  struct LatticeSimplexSupports
  {
    const Point& a;
    const Point& b;
    const Point& c;
    static constexpr Dimension D=Point::dimension;

    /// @param i First coordinate axis.
    /// @param j Second coordinate axis.
    /// @return Signed determinant of b-a and c-a projected onto axes (i,j),
    /// equal to twice the oriented projected area.
    Wide minor(Dimension i, Dimension j) const
    {
      return (Wide(b[i])-Wide(a[i]))*(Wide(c[j])-Wide(a[j]))
           - (Wide(b[j])-Wide(a[j]))*(Wide(c[i])-Wide(a[i]));
    }

    /// Find a coordinate pair on which projection is injective on the
    /// affine plane. A nonzero pivot in b-a suffices to test all minors.
    /// @param[out] i First pivot axis on success.
    /// @param[out] j Second pivot axis on success.
    /// @return True exactly when the three points span a plane. On success
    /// minor(i,j) is nonzero. Ignore both outputs on failure. Runs in O(D).
    bool pivot(Dimension& i, Dimension& j) const
    {
      for (i=0; i<D && a[i]==b[i]; ++i) {}
      if (i<D)
        for (j=0; j<D; ++j)
          if (minor(i,j)!=0) return true;
      return false;
    }

    /// For a segment the caller repeats either endpoint as c. Both signs then survive.
    /// Emit supporting inequalities of the projection onto two distinct axes.
    /// Zero and axial normals are omitted. Collinear projections may emit
    /// opposite or repeated supports. The caller supplies coordinate bounds.
    /// @tparam Triangle Process all three edges if true, only ab otherwise.
    /// @tparam Emit Callable receiving one oriented support at a time.
    /// @param i First axis.
    /// @param k Second axis.
    /// @param emit Called as emit(u,w,p,varies). The linear form with coefficients
    /// (u,w) on (i,k) attains its maximum at p. The flag is true precisely
    /// when this form varies over the hull, so opening the triangle makes
    /// the corresponding inequality strict.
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
    /// @tparam Emit Callable receiving one oriented support at a time.
    /// @param i First projection axis.
    /// @param j Second projection axis.
    /// @param k Third projection axis, distinct from i and j, which must also differ.
    /// @param emit Called as emit(u,v,w,a,false) for both signs of the projected
    /// cross product. The associated linear form is constant over the hull.
    /// @param keepSparse If false, omit normals with any zero component since
    /// lower-dimensional projections already supply these constraints.
    /// If true, emit both signs unconditionally. Use a nonzero pivot minor
    /// on (i,j) to express coordinate k as an affine function of i and j.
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
