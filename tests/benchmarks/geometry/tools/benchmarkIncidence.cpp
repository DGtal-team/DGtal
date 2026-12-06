#include "DGtal/geometry/tools/QuickHull.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <numeric>
#include <random>
#include <set>
#include <stdexcept>
#include <string_view>

using BenchClock = std::chrono::steady_clock;

template<unsigned D>
void measure(std::string_view shape, int size, unsigned seed)
{
  using Kernel = DGtal::ConvexHullIntegralKernel<D,int,std::int64_t>;
  using Hull = DGtal::QuickHull<Kernel>;
  using Point = typename Hull::Point;
  using Plane = std::array<std::int64_t, D+1>;
  std::vector<Point> input;
  std::mt19937 rng(seed);
  if (shape == "cloud") {
    constexpr int radius = D == 6 ? 16 : 80;
    std::uniform_int_distribution<int> coord(-radius,radius);
    while (input.size() < std::size_t(size)) {
      Point p;
      for (auto& x : p) x = coord(rng);
      input.push_back(p);
    }
    std::sort(input.begin(),input.end());
    input.erase(std::unique(input.begin(),input.end()),input.end());
  } else {
    Point p;
    const auto fill = [&](auto&& recurse, unsigned axis, int squared) -> void {
      if (axis == D) { input.push_back(p); return; }
      for (int x = -size; x <= size; ++x)
        if (shape == "box" || squared + x*x <= size*size) {
          p[axis] = x;
          recurse(recurse, axis+1, squared + x*x);
        }
    };
    fill(fill, 0, 0);
  }
  std::shuffle(input.begin(),input.end(),rng);
  struct Result {
    std::vector<Point> vertices;
    std::set<Plane> planes;
    std::size_t facets = 0;
    typename Hull::AdjacencyStatistics statistics;
    std::vector<typename Hull::IndexRange> neighbors;
  };
  auto run = [&](std::size_t threshold, Result* result) {
    std::srand(seed);
    Hull hull(Kernel{}, 0, threshold);
    if (result) hull.enableAdjacencyStatistics();
    const auto start = BenchClock::now();
    if (!hull.setInput(input, false)
        || !hull.computeConvexHull(Hull::Status::SimplexCompleted))
      throw std::runtime_error("Simplex failed");
    const auto initialized = BenchClock::now();
    if (!hull.computeFacets()) throw std::runtime_error("Facets failed");
    const auto faceted = BenchClock::now();
    if (!hull.computeVertices()) throw std::runtime_error("Vertices failed");
    const auto stop = BenchClock::now();
    if (result) {
      if (!hull.check()) throw std::runtime_error("Invalid hull");
      hull.getVertexPositions(result->vertices);
      std::sort(result->vertices.begin(),result->vertices.end());
      result->facets = hull.facets.size();
      result->statistics = *hull.adjacencyStatistics();
      for (const auto& facet : hull.facets) {
        result->neighbors.push_back(facet.neighbors);
        Plane plane{};
        std::copy(facet.H.internalNormal().begin(),facet.H.internalNormal().end(),plane.begin());
        plane.back() = facet.H.internalIntercept();
        std::int64_t divisor = 0;
        for (auto x : plane) divisor = std::gcd(divisor,x);
        for (auto& x : plane) x /= divisor;
        result->planes.insert(plane);
      }
    }
    return std::pair{std::chrono::duration<double,std::milli>(faceted-initialized).count(),
                     std::chrono::duration<double,std::milli>(stop-start).count()};
  };

  constexpr std::array<std::size_t, 3> thresholds{0, 2, 12};
  std::array<Result, thresholds.size()> results;
  for (std::size_t k = 0; k < thresholds.size(); ++k) {
    auto& result = results[k];
    run(thresholds[k], &result);
    const auto& base = results.front();
    if (base.vertices != result.vertices || base.planes != result.planes
        || base.neighbors != result.neighbors || base.facets != result.facets
        || base.statistics.pairs != result.statistics.pairs)
      throw std::runtime_error("Incidence filter changed the hull");
  }
  std::array<std::array<std::vector<double>,2>, thresholds.size()> times;
  for (std::size_t repeat = 0; repeat < 3; ++repeat)
    for (std::size_t i = 0; i < thresholds.size(); ++i) {
      const auto mode = (i + repeat + seed) % thresholds.size();
      const auto [facets,total] = run(thresholds[mode], nullptr);
      times[mode][0].push_back(facets);
      times[mode][1].push_back(total);
    }
  for (std::size_t k = 0; k < thresholds.size(); ++k) {
    const auto& result = results[k];
    const auto& stats = result.statistics;
    std::cout << D << ',' << shape << ',' << size << ',' << seed << ','
              << input.size() << ',' << result.vertices.size() << ',' << result.facets
              << ',' << thresholds[k] << ',' << stats.pairs << ',' << stats.tested
              << ',' << stats.rankTests;
    for (auto& metric : times[k]) {
      std::sort(metric.begin(),metric.end());
      std::cout << ',' << metric[1];
    }
    std::cout << std::endl;
  }
}

int main()
{
  std::cout << "dim,family,size,seed,n,vertices,facets,threshold,pairs,total_predicates,"
               "rank_tests,facets_ms,total_ms\n";
  for (unsigned seed : {17U,41U,73U}) {
    for (int n : {300,3000,12000}) measure<4>("cloud",n,seed);
    for (int r : {2,5,8}) measure<4>("ball",r,seed);
    for (int r : {2,5}) measure<4>("box",r,seed);
    for (int n : {200,1000,4000}) measure<5>("cloud",n,seed);
    for (int r : {2,3,4}) measure<5>("ball",r,seed);
    for (int r : {1,2}) measure<5>("box",r,seed);
    for (int n : {80,200}) measure<6>("cloud",n,seed);
    measure<6>("ball",2,seed);
  }
}
