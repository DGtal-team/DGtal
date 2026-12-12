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
 * @file testHullFacetSelection.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2026/12/04
 *
 * Functions for testing class BoundedLatticePolytope.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include "DGtal/geometry/volumes/ConvexityHelper.h"
#include "DGtal/shapes/SurfaceMesh.h"
#include <stdexcept>

static void check(bool ok) {
  if (!ok)
    throw std::runtime_error("Unexpected hull boundary");
}

int main() {
  using A = DGtal::ConvexityHelper<2, int, std::int64_t>;
  using B = DGtal::ConvexityHelper<3, int, std::int64_t>;
  std::vector<A::IndexRange> faces, neighbors;
  A::PointRange v;
  check(A::computeConvexHullFacets(
      v, faces, {{0, 0}, {2, 0}, {0, 2}, {2, 2}, {1, 1}, {0, 0}}, true,
      &neighbors));
  check(v.size() == 4 && faces.size() == 4 && neighbors.size() == 4);
  for (std::size_t i = 0; i < 4; ++i) {
    check(faces[i].size() == 2 && neighbors[i].size() == 2);
    check(faces[i][1] == faces[(i + 1) % 4][0]);
  }
  DGtal::ConvexCellComplex<A::Point> polygon;
  check(A::computeConvexHullCellComplex(polygon, v));
  DGtal::QuickHull<A::LatticeConvexHullKernel> direct;
  check(direct.setInput(v, false) && direct.computeConvexHull());
  A::PointRange ref;
  direct.getVertexPositions(ref);
  direct.getFacetVertices(faces);
  for (const auto& edge : faces) {
    bool found = false;
    for (auto face : polygon.cellFaces(0)) {
      auto e = polygon.faceVertices(face);
      found |= polygon.position(e[0]) == ref[edge[0]] &&
               polygon.position(e[1]) == ref[edge[1]];
    }
    check(found);
  }
  for (auto p : {A::PointRange{}, A::PointRange{{1, 1}},
                 A::PointRange{{0, 0}, {1, 1}, {2, 2}}}) {
    check(!A::computeConvexHullFacets(v, faces, p, true, &neighbors));
    check(v.empty() && faces.empty() && neighbors.empty());
  }
  B::PointRange p, w;
  for (int x = 0; x < 6; ++x)
    for (int y = 0; y < 6; ++y)
      p.emplace_back(x, y, 0);
  check(!B::computeConvexHullFacets(w, faces, p, true, &neighbors));
  for (int z = 1; z < 6; ++z)
    for (int x = 0; x < 6; ++x)
      for (int y = 0; y < 6; ++y)
        p.emplace_back(x, y, z);
  p.push_back(p.front());
  check(B::computeConvexHullFacets(w, faces, p, true, &neighbors));
  check(w.size() == 8 && faces.size() == 6 && neighbors.size() == 6);
  for (std::size_t i = 0; i < 6; ++i)
    check(faces[i].size() == 4 && neighbors[i].size() == 4);
  DGtal::ConvexCellComplex<B::Point> complex;
  check(B::computeConvexHullCellComplex(complex, p));
  check(complex.nbVertices() == 8 && complex.nbFaces() == 6);
  DGtal::SurfaceMesh<B::RealPoint, B::RealVector> mesh;
  check(B::computeConvexHullBoundary(mesh, p));
  check(mesh.nbFaces() == 6 && mesh.nbVertices() == 8);
  DGtal::PolygonalSurface<B::Point> surface;
  check(B::computeConvexHullBoundary(surface, p));
  check(surface.nbFaces() == 6 && surface.nbVertices() == 8);
}
