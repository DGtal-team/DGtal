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
 * @file benchmarkDigitalSetMemory.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2026/12/02
 *
 * Functions for testing class LatticeSetByIntervals.
 *
 * This file is part of the DGtal library.
 */

// Memory companion to the digital_sets_benchmark timing experiment.
// Linux/glibc, C++20. Link this single-threaded benchmark as its own executable.
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/kernel/LatticeSetByIntervals.h"
#include "DGtal/kernel/UnorderedSetByBlock.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <malloc.h>
#include <map>
#include <boost/core/bit.hpp>
#include <type_traits>
#include "DGtal/kernel/sets/DigitalSetByOctree.h"
#include <new>
#include <random>
#include <set>
#include <stdexcept>
#include <string_view>
#include <unordered_set>
#include <vector>

// The measured STL and DGtal containers allocate through ordinary operator new.
// Count usable heap bytes, including malloc rounding, as long as a block is live.
namespace {
std::size_t liveBytes = 0;
}
void* operator new(std::size_t size)
{
  if (void* p = std::malloc(size ? size : 1))
    {
      liveBytes += malloc_usable_size(p);
      return p;
    }
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept
{
  if (p) { liveBytes -= malloc_usable_size(p); std::free(p); }
}
void operator delete(void* p, std::size_t) noexcept { ::operator delete(p); }
void* operator new[](std::size_t n) { return ::operator new(n); }
void operator delete[](void* p) noexcept { ::operator delete(p); }
void operator delete[](void* p, std::size_t) noexcept { ::operator delete(p); }

using DGtal::Dimension;

// The following generators and suite parameters match the timing benchmark.
template<class P, class F>
void box(P p, Dimension axis, int r, F& visit)
{
  if (axis == P::dimension) visit(p);
  else for (int x = -r; x <= r; ++x)
    {
      p[axis] = x;
      box(p, axis + 1, r, visit);
    }
}

template<class P>
int64_t norm2(const P& p)
{
  int64_t s = 0;
  for (int x : p) s += int64_t(x) * x;
  return s;
}

template<class P>
std::vector<P> data(std::string_view family, int n, uint32_t seed)
{
  std::mt19937 rng(seed);
  std::vector<P> points;
  if (family == "sparse")
    {
      std::set<P> unique;
      std::uniform_int_distribution<int> coord(-4096, 4096);
      while (unique.size() < size_t(n))
        {
          P p;
          for (auto& x : p) x = coord(rng);
          unique.insert(p);
        }
      points.assign(unique.begin(), unique.end());
    }
  else if (family.starts_with("surface"))
    {
      auto collect = [&](const P& p) {
        if (norm2(p) > n*n) return;
        for (Dimension k = 0; k < P::dimension; ++k)
          for (int sign : {-1, 1})
            {
              auto q = p;
              q[k] += sign;
              if (norm2(q) <= n*n || (family == "surface_patch" && p[0] < 0)) continue;
              P face;
              for (Dimension j = 0; j < P::dimension; ++j) face[j] = 2*p[j]+1;
              face[k] += sign;
              points.push_back(face);
            }
      };
      box(P{}, 0, n, collect);
    }
  else
    {
      const auto r = int(std::ceil(std::pow(n, 1.0 / P::dimension)));
      auto collect = [&](const P& p) { points.push_back(p); };
      int boxRadius = r;
      if (family == "dense")
        {
          boxRadius = 0;
          while (std::pow(2*boxRadius+1, P::dimension) < n) ++boxRadius;
        }
      box(P{}, 0, boxRadius, collect);
      if (family == "dense") std::shuffle(points.begin(), points.end(), rng);
      else
        {
          auto dist = [seed](const P& p) {
            int64_t s = 0;
            for (Dimension k = 0; k < P::dimension; ++k)
              {
                const int64_t x = 37 * int64_t(p[k]) - int64_t((seed + 11*k) % 31);
                s += x*x;
              }
            return s;
          };
          std::sort(points.begin(), points.end(), [&](const P& a, const P& b) {
            const auto da = dist(a), db = dist(b);
            return da == db ? a < b : da < db;
          });
          if (dist(points.at(n-1)) >= 37*37*boxRadius*boxRadius)
            throw std::runtime_error("Ball may be clipped by box");
          // Include all ties so the result is the lattice intersection of a ball.
          while (size_t(n) < points.size() && dist(points[n]) == dist(points[n-1])) ++n;
        }
      points.resize(n);
    }
  std::shuffle(points.begin(), points.end(), rng);
  return points;
}

template<Dimension D>
void experiment(std::string_view family, int target, uint32_t seed)
{
  using Space = DGtal::SpaceND<D, int>;
  using P = typename Space::Point;
  const auto points = data<P>(family,target,seed);
  auto reference = points;
  std::sort(reference.begin(), reference.end());
  if (std::adjacent_find(reference.begin(), reference.end()) != reference.end())
    throw std::runtime_error("Expected distinct input points");

  auto measure = [&]<class Set>(std::string_view name) {
    std::size_t bytes;
    const auto baseline = liveBytes;
    {
      Set s;
      if constexpr (std::is_same_v<Set,std::vector<P>>)
        s.assign(points.begin(),points.end()); // Known cardinality, distinct input.
      else
        s.insert(points.begin(),points.end());
      bytes = sizeof(s) + liveBytes - baseline;
      std::vector<P> check(s.begin(),s.end());
      std::sort(check.begin(),check.end());
      if (check != reference) throw std::runtime_error("Mismatched point set");
    }
    if (liveBytes != baseline) throw std::runtime_error("Unbalanced allocation count");
    std::cout << D << ',' << family << ',' << target << ',' << seed << ','
              << points.size() << ',' << name << ',' << bytes << '\n';
  };
  measure.template operator()<std::vector<P>>("vector");
  measure.template operator()<std::set<P>>("tree");
  measure.template operator()<std::unordered_set<P>>("hash");
  measure.template operator()<DGtal::UnorderedSetByBlock<P,DGtal::Splitter<P,uint64_t>>>("block");
  measure.template operator()<DGtal::LatticeSetByIntervals<Space>>("interval");
  // Give the tree the smallest enclosing box (its constructor uses an
  // exclusive upper corner and rounds the side up to a power of two).
  using Octree = DGtal::DigitalSetByOctree<Space>;
  P lo = points.front(), hi = lo;
  for (const auto& p : points) { lo = lo.inf(p); hi = hi.sup(p); }
  typename Octree::Domain domain(lo,hi + P::diagonal(1));
  const auto baseline = liveBytes;
  std::size_t octreeBytes, dagBytes;
  {
    Octree tree(domain);
    for (const auto& p : points) tree.insert(p);
    auto verify = [&]() {
      if (tree.size() != points.size()) throw std::runtime_error("Wrong octree size");
      for (const auto& p : points)
        if (!tree(p)) throw std::runtime_error("Missing voxel");
    };
    octreeBytes = sizeof(tree) + liveBytes - baseline;
    verify();
    tree.convertToDAG();
    dagBytes = sizeof(tree) + liveBytes - baseline;
    verify();
  }
  if (liveBytes != baseline) throw std::runtime_error("Unbalanced octree allocations");
  for (auto [name,bytes] : {std::pair{"octree",octreeBytes},std::pair{"dag",dagBytes}})
    std::cout << D << ',' << family << ',' << target << ',' << seed << ','
              << points.size() << ',' << name << ',' << bytes << '\n';

}
template<Dimension D>
void suite(bool smoke)
{
  for (uint32_t seed : {17U, 41U, 73U})
    {
      for (int n : {128, 512, 896})
        if (!smoke || n == 128) experiment<D>("dense", n, seed);
      for (int n : {200, 2000, 10000, 20000})
        if (!smoke || n == 200) experiment<D>("convex", n, seed);
      for (int n : {512, 5000})
        if (!smoke || n == 512) experiment<D>("sparse", n, seed);
      for (int r : {D == 2 ? 20 : D == 3 ? 6 : 3, D == 2 ? 96 : D == 3 ? 20 : 6})
        {
          experiment<D>("surface", r, seed);
          experiment<D>("surface_patch", r, seed);
          if (smoke) break;
        }
      if (smoke) break;
    }
}

int main(int argc, char** argv)
{
  const bool smoke = argc == 2 && std::string_view(argv[1]) == "--smoke";
  if (argc != 1 && !smoke) return 2;
  std::cout << "dimension,family,target,seed,n,container,bytes\n";
  suite<2>(smoke);
  suite<3>(smoke);
  suite<4>(smoke);
}
