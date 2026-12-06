#include "hullInputs.h"
template<std::size_t D>
auto run(const std::vector<Point<D>>& input, unsigned seed, Boundary<D>* boundary)
{
  [[maybe_unused]] const auto start = BenchClock::now();
#if defined(BENCH_AUTO)
  std::srand(seed);
  using Helper = DGtal::ConvexityHelper<D, int, std::int64_t>;
  std::vector<DGtal::PointVector<D,int>> points;
  points.reserve(input.size());
  for (const auto& p : input) points.emplace_back(p.data());
  const auto vertices = Helper::computeConvexHullVertices(points, false);
  const auto stop = BenchClock::now();
  if (boundary) for (const auto& v : vertices) {
    Point<D> p{};
    std::copy(v.begin(), v.end(), p.begin());
    boundary->points.insert(p);
  }
#elif defined(BENCH_DGTAL)
  std::srand(seed);
  using Hull = DGtal::QuickHull<DGtal::ConvexHullIntegralKernel<D, int, std::int64_t>>;
  std::vector<typename Hull::Point> points;
  points.reserve(input.size());
  for (const auto& p : input) points.emplace_back(p.data());
  Hull hull;
  if (!hull.setInput(points, false) || !hull.computeConvexHull())
    throw std::runtime_error("QuickHull failed, status " + std::to_string(int(hull.status())));
  const auto stop = BenchClock::now();
  if (boundary) {
    boundary->facets = hull.nbFacets();
    for (auto i : hull.v2p) {
      Point<D> p{};
      std::copy(hull.points[i].begin(), hull.points[i].end(), p.begin());
      boundary->points.insert(p);
    }
    for (const auto& facet : hull.facets) {
      Plane<D> plane{};
      std::copy(facet.H.internalNormal().begin(), facet.H.internalNormal().end(), plane.begin());
      plane[D] = facet.H.internalIntercept();
      boundary->support.insert(normalize(plane));
    }
  }
#elif defined(BENCH_CGAL_LOW)
  using K = CGAL::Exact_predicates_inexact_constructions_kernel;
  [[maybe_unused]] auto stop = start;
  if constexpr (D == 2) {
    std::vector<K::Point_2> points, hull;
    points.reserve(input.size());
    for (const auto& p : input) points.emplace_back(p[0], p[1]);
    CGAL::convex_hull_2(points.begin(), points.end(), std::back_inserter(hull));
    stop = BenchClock::now();
    if (boundary)
      for (std::size_t i = 0; i < hull.size(); ++i) {
        const auto& a = hull[i];
        const auto& b = hull[(i+1)%hull.size()];
        collect(*boundary, std::array{Point<2>{int(a.x()),int(a.y())},
                                     Point<2>{int(b.x()),int(b.y())}});
      }
  } else {
    std::vector<K::Point_3> points;
    points.reserve(input.size());
    for (const auto& p : input) points.emplace_back(p[0], p[1], p[2]);
    CGAL::Surface_mesh<K::Point_3> hull;
    CGAL::convex_hull_3(points.begin(), points.end(), hull);
    stop = BenchClock::now();
    if (boundary)
      for (auto facet : hull.faces()) {
        std::array<Point<3>, 3> triangle{};
        std::size_t i = 0;
        for (auto v : CGAL::vertices_around_face(hull.halfedge(facet), hull)) {
          const auto& p = hull.point(v);
          triangle.at(i++) = {int(p.x()),int(p.y()),int(p.z())};
        }
        if (i != 3) throw std::runtime_error("CGAL facet is not triangular");
        collect(*boundary, triangle);
      }
  }
#elif defined(BENCH_CGAL_TRIANGULATION)
  using K = CGAL::Epick_d<CGAL::Dimension_tag<D>>;
  using Triangulation = CGAL::Triangulation<K>;
  std::vector<typename K::Point_d> points;
  points.reserve(input.size());
  for (const auto& p : input) points.emplace_back(p.begin(), p.end());

  Triangulation hull(D);
  hull.insert(points.begin(), points.end());
  if (hull.current_dimension() != D)
    throw std::runtime_error("CGAL triangulation has reduced dimension");

  std::vector<typename Triangulation::Full_cell_handle> infinite;
  const auto infinity = hull.infinite_vertex();
  hull.incident_full_cells(infinity, std::back_inserter(infinite));
  std::vector<std::array<Point<D>, D>> simplices;
  simplices.reserve(infinite.size());
  for (const auto cell : infinite) {
    auto& simplex = simplices.emplace_back();
    std::size_t i = 0;
    for (std::size_t j = 0; j <= D; ++j) {
      auto vertex = cell->vertex(j);
      if (vertex == infinity) continue;
      const auto& p = vertex->point();
      for (std::size_t k = 0; k < D; ++k)
        simplex[i][k] = int(p.cartesian(k));
      ++i;
    }
  }
  const auto rawBoundary = BenchClock::now();
  Boundary<D> result;
  result.facets = simplices.size();
  std::map<Point<D>, std::vector<const Plane<D>*>> incidence;
  for (const auto& simplex : simplices) {
    // Normalize the full equation (normal and intercept). Parallel
    // planes at different offsets stay distinct.
    const auto plane = result.support.insert(supportingPlane(simplex)).first;
    for (const auto& p : simplex) {
      auto& incident = incidence[p];
      if (std::find(incident.begin(), incident.end(), &*plane) == incident.end())
        incident.push_back(&*plane);
    }
  }
  const auto merged = BenchClock::now();
  for (const auto& [p, incident] : incidence)
    if (normalsSpanSpace<D>(incident)) result.points.insert(p);
  const auto stop = BenchClock::now();
  const auto ms = [](auto a, auto b) {
    return std::chrono::duration<double, std::milli>(b-a).count();
  };
  result.raw_boundary_ms = ms(start, rawBoundary);
  result.support_ms = ms(rawBoundary, merged);
  result.filter_ms = ms(merged, stop);
  if (boundary) {
    result.volume_cells = hull.number_of_full_cells() - infinite.size();
    *boundary = std::move(result);
  }
  return result.raw_boundary_ms + result.support_ms + result.filter_ms;
#else
  using K = CGAL::Homogeneous_d<CGAL::Gmpz>;
  CGAL::Convex_hull_d<K> hull(D);
  std::vector<K::Point_d> points;
  points.reserve(input.size());
  for (const auto& p : input) {
    std::array<CGAL::Gmpz, D+1> homogeneous;
    std::copy(p.begin(), p.end(), homogeneous.begin());
    homogeneous.back() = 1;
    points.emplace_back(D, homogeneous.begin(), homogeneous.end());
  }
  hull.insert(points.begin(), points.end());
  const auto stop = BenchClock::now();
  if (hull.current_dimension() != D) throw std::runtime_error("CGAL hull has reduced dimension");
  if (boundary)
    for (auto f = hull.facets_begin(); f != hull.facets_end(); ++f) {
      std::array<Point<D>, D> simplex{};
      for (std::size_t i = 0; i < D; ++i) {
        const auto p = hull.point_of_facet(f, i);
        for (std::size_t k = 0; k < D; ++k)
          simplex[i][k] = int(CGAL::to_double(p.cartesian(k)));
      }
      collect(*boundary, simplex);
    }
#endif
  return std::chrono::duration<double, std::milli>(stop-start).count();
}

template<std::size_t D>
void measure(const std::string& kind, int scale, unsigned seed, const std::string& path)
{
  const auto points = data<D>(kind, scale, seed);
  Boundary<D> boundary;
  run(points, seed, &boundary);
  std::array<double, 3> times{};
#if defined(BENCH_CGAL_TRIANGULATION)
  std::array<double, 3> raw{}, support{}, filter{};
  for (std::size_t i = 0; i < times.size(); ++i) {
    Boundary<D> measured;
    times[i] = run<D>(points, seed, &measured);
    raw[i] = measured.raw_boundary_ms;
    support[i] = measured.support_ms;
    filter[i] = measured.filter_ms;
  }
  std::sort(raw.begin(), raw.end());
  std::sort(support.begin(), support.end());
  std::sort(filter.begin(), filter.end());
#else
  for (auto& t : times) t = run<D>(points, seed, nullptr);
#endif
  std::sort(times.begin(), times.end());
  std::ofstream out(path);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  for (const auto& plane : boundary.support) {
    for (auto x : plane) out << x << ' ';
    out << '\n';
  }
  out << "points\n";
  for (const auto& p : boundary.points) {
    for (auto x : p) out << x << ' ';
    out << '\n';
  }
  std::cout << D << ',' << kind << ',' << scale << ',' << seed << ','
            << points.size() << ',' << boundary.points.size() << ','
            << boundary.facets << ',' << boundary.support.size() << ','
            << times[0] << ',' << times[1] << ',' << times[2];
#if defined(BENCH_CGAL_TRIANGULATION)
  std::cout << ',' << boundary.volume_cells << ',' << raw[1]
            << ',' << support[1] << ',' << filter[1];
#endif
  std::cout << '\n';
}

int main(int argc, char** argv)
{
  if (argc != 6) return 2;
  const auto scale = std::stoi(argv[3]);
  const auto seed = std::stoul(argv[4]);
  switch (std::stoi(argv[1])) {
#if !defined(BENCH_CGAL_HIGH) && !defined(BENCH_CGAL_TRIANGULATION)
    case 2: measure<2>(argv[2], scale, seed, argv[5]); break;
    case 3: measure<3>(argv[2], scale, seed, argv[5]); break;
#endif
#if !defined(BENCH_CGAL_LOW) && !defined(BENCH_AUTO)
    case 4: measure<4>(argv[2], scale, seed, argv[5]); break;
    case 5: measure<5>(argv[2], scale, seed, argv[5]); break;
#endif
    default: return 2;
  }
}
