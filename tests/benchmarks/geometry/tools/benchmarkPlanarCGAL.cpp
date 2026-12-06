#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>
#include <random>
#include <set>
#include <vector>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/convex_hull_2.h>
#include "DGtal/geometry/volumes/ConvexityHelper.h"

template<std::size_t D> using Point = std::array<int,D>;
template<std::size_t D>
std::vector<Point<D>> data(const std::string& kind, int scale, unsigned seed)
{
  std::mt19937 rng(seed);
  std::vector<Point<D>> points;
  if (kind == "cloud" || kind == "wide") {
    const int radius = kind == "wide" ? 1000000 : 80;
    std::uniform_int_distribution<int> coord(-radius, radius);
    std::set<Point<D>> unique;
    while (unique.size() < std::size_t(scale)) {
      Point<D> p{};
      for (auto& v : p) v = coord(rng);
      unique.insert(p);
    }
    points.assign(unique.begin(), unique.end());
  } else {
    Point<D> p{};
    const auto scan = [&](auto&& recurse, std::size_t axis, int squared) -> void {
      if (axis == D) { points.push_back(p); return; }
      for (int x = -scale; x <= scale; ++x)
        if (kind == "box" || squared + x*x <= scale*scale) {
          p[axis] = x;
          recurse(recurse, axis+1, squared + x*x);
        }
    };
    scan(scan, 0, 0);
  }
  std::shuffle(points.begin(), points.end(), rng);
  return points;
}

using Helper = DGtal::ConvexityHelper<2,int,std::int64_t>;
using Hull = DGtal::QuickHull<DGtal::ConvexHullIntegralKernel<2,int,std::int64_t>>;
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Clock = std::chrono::steady_clock;

int main()
{
  std::cout << "family,scale,n,seed,vertices,quick_ms,auto_ms,cgal_ms\n";
  for (const auto& [family,scale] : std::vector<std::pair<std::string,int>>{
      {"ball",8},{"ball",32},{"ball",80},{"ball",160},{"box",70},
      {"cloud",128},{"cloud",2000},{"cloud",20000},{"wide",20000}})
    for (unsigned seed : {17,41,73}) {
      const auto input = data<2>(family,scale,seed);
      std::vector<double> times[3];
      std::set<Point<2>> reference;
      for (int repeat=0; repeat<=7; ++repeat)
        for (int offset=0; offset<3; ++offset) {
          const int mode = (repeat+offset)%3;
          std::set<Point<2>> vertices;
          std::srand(seed);
          const auto start = Clock::now();
          Clock::time_point stop;
          if (mode==2) {
            std::vector<Kernel::Point_2> points, result;
            points.reserve(input.size());
            for (auto p : input) points.emplace_back(p[0],p[1]);
            CGAL::convex_hull_2(points.begin(),points.end(),std::back_inserter(result));
            stop = Clock::now();
            for (auto p : result) vertices.insert({int(p.x()),int(p.y())});
          } else {
            Helper::PointRange points, result;
            points.reserve(input.size());
            for (auto p : input) points.emplace_back(p[0],p[1]);
            if (mode==0) {
              Hull hull;
              if (!hull.setInput(points,false) || !hull.computeConvexHull())
                throw std::runtime_error("QuickHull failed");
              hull.getVertexPositions(result);
              stop = Clock::now();
            } else {
              result = Helper::computeConvexHullVertices(points,false);
              stop = Clock::now();
            }
            for (auto p : result) vertices.insert({p[0],p[1]});
          }
          if (reference.empty()) reference=vertices;
          if (reference!=vertices) throw std::runtime_error("Vertex mismatch");
          if (repeat) times[mode].push_back(std::chrono::duration<double,std::milli>(stop-start).count());
        }
      std::cout << family << ',' << scale << ',' << input.size() << ',' << seed << ',' << reference.size();
      for (auto& t : times) {
        std::sort(t.begin(),t.end());
        std::cout << ',' << t[3];
      }
      std::cout << std::endl;
    }
}
