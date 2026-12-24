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
 * @file testSpatialHullSelection.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2026/12/04
 *
 * Functions for testing class LatticeConvexHullBySlices.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
#include "DGtal/kernel/LatticeSetByIntervals.h"
#include "DGtal/geometry/volumes/ConvexityHelper.h"
#include <stdexcept>

using H = DGtal::ConvexityHelper<3,int,std::int64_t>;
using Lines = DGtal::LatticeSetByIntervals<DGtal::SpaceND<3,int>>;
using Scan = DGtal::detail::LatticeConvexHullBySlices<H::Point>;

void check(bool ok)
{
  if (!ok) throw std::runtime_error("Spatial hull selection mismatch");
}

int main()
{
  for (int rank=0; rank<=3; ++rank)
    for (unsigned axis=0; axis<3; ++axis)
      {
        H::PointRange input, corners;
        H::Point upper(0,0,0);
        for (int i=0; i<rank; ++i) upper[(axis+i)%3]=7-i;
        for (int x=0; x<=upper[0]; ++x)
          for (int y=0; y<=upper[1]; ++y)
            for (int z=0; z<=upper[2]; ++z)
              {
                input.emplace_back(x,y,z);
                if ((!x || x==upper[0]) && (!y || y==upper[1]) && (!z || z==upper[2]))
                  corners.push_back(input.back());
              }
        while (input.size()<100) input.push_back(input.front());
        for (unsigned x=0; x<3; ++x)
          for (unsigned y=0; y<3; ++y)
            if (x!=y)
              check(H::convexHullSliceCandidates(input,x,y)==Scan::reduce(input,x,y));
        const Lines lines(input.begin(),input.end(),axis);
        for (auto vertices : {H::computeConvexHullVertices(input),H::computeConvexHullVertices(lines)})
          {
            std::sort(vertices.begin(),vertices.end());
            check(vertices==corners);
          }
        for (auto poly : {H::computeLatticePolytope(input,true,true),H::computeLatticePolytope(lines,true)})
          {
            for (auto p : input) check(poly.isInside(p));
            auto outside=upper;
            ++outside[0];
            check(!poly.isInside(outside));
            if (rank==3)
              {
                check(poly.canBeSummed());
                poly += H::LatticePolytope::UnitSegment(0);
                check(poly.isInside(outside));
              }
          }
      }
  // An oblique plane exercises the affine fallback after reduction.
  // Its bounding box also contains points outside the affine span.
  H::PointRange plane;
  for (int x=-5; x<=5; ++x)
    for (int y=-5; y<=5; ++y)
      plane.emplace_back(x,y,x+y);
  const H::PointRange corners{{-5,-5,-10},{-5,5,0},{5,-5,0},{5,5,10}};
  auto vertices = H::computeConvexHullVertices(plane);
  std::sort(vertices.begin(),vertices.end());
  check(vertices==corners);
  const auto poly = H::computeLatticePolytope(plane);
  check(poly.isInside(H::Point(0,0,0)));
  check(!poly.isInside(H::Point(0,0,1)));

  H::PointRange extremes(64,H::Point(INT_MIN,INT_MIN,INT_MIN));
  extremes.emplace_back(INT_MAX,INT_MAX,INT_MAX);
  check(!Scan::spatial(extremes));
  check(!Scan::spatial(H::PointRange(63,H::Point(0,0,0))));
}
