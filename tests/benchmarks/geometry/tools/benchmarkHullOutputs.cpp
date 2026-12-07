// Compare explicit vertex lists and indexed geometric boundaries separately.
#include "hullInputs.h"
#include <sstream>
using Lists = std::vector<std::vector<std::size_t>>;
template <size_t D> struct Output {
  std::vector<Point<D>> vertices;
  Lists faces, neighbors;
};

// CGAL supplies simplicial boundary adjacency. Contract links internal to
// one support and deduplicate the surviving links. In higher dimensions a
// boundary triangulation vertex need not be an extreme point.
template <size_t D>
void merge(Output<D> &out, const std::vector<std::array<Point<D>, D>> &cells,
           const Lists &links, bool full) {
  std::map<Plane<D>, size_t> ids;
  std::vector<size_t> group;
  std::map<Point<D>, std::vector<const Plane<D> *>> incident;
  for (const auto &c : cells) {
    auto it = ids.emplace(supportingPlane(c), ids.size()).first;
    group.push_back(it->second);
    for (const auto &p : c) {
      auto &v = incident[p];
      if (std::find(v.begin(), v.end(), &it->first) == v.end())
        v.push_back(&it->first);
    }
  }
  if (full) {
    out.faces.resize(ids.size());
    out.neighbors.resize(ids.size());
  }
  for (const auto &[p, planes] : incident) {
#if defined(BENCH_CGAL_TRIANGULATION)
    if (!normalsSpanSpace<D>(planes))
      continue;
#endif
    if (full)
      for (auto plane : planes)
        out.faces[ids.at(*plane)].push_back(out.vertices.size());
    out.vertices.push_back(p);
  }
  if (!full)
    return;
  for (size_t i = 0; i < links.size(); ++i)
    for (auto j : links[i])
      if (group[i] != group[j])
        out.neighbors[group[i]].push_back(group[j]);
  for (auto &v : out.neighbors) {
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
  }
}

template <size_t D>
Output<D> extract(const std::vector<Point<D>> &input, bool full) {
  Output<D> out;
#if defined(BENCH_DGTAL) || defined(BENCH_AUTO)
  using H =
      DGtal::QuickHull<DGtal::ConvexHullIntegralKernel<D, int, std::int64_t>>;
  std::vector<typename H::Point> pts, v;
  pts.reserve(input.size());
  for (auto &p : input)
    pts.emplace_back(p.data());
#if defined(BENCH_AUTO)
  using A = DGtal::ConvexityHelper<D, int, std::int64_t>;
  if (!full)
    v = A::computeConvexHullVertices(pts, false);
  else if (!A::computeConvexHullFacets(v, out.faces, pts, false,
                                       &out.neighbors))
    throw std::runtime_error("Helper failed");
#else
  H h;
  if (!h.setInput(pts, false) ||
      !h.computeConvexHull(H::Status::VerticesCompleted))
    throw std::runtime_error("QuickHull failed");
  h.getVertexPositions(v);
  if (full) {
    if constexpr (D <= 3)
      h.getFacetVertices(out.faces);
    else {
      // Only incidence is requested. Above 3D there is no cyclic order.
      // Avoid imposing an angular order on a non-simplicial facet.
      for (const auto &f : h.facets) {
        auto &face = out.faces.emplace_back();
        for (auto i : f.on_set)
          if (h.p2v[i] < v.size())
            face.push_back(h.p2v[i]);
      }
    }
    for (auto &f : h.facets)
      out.neighbors.push_back(f.neighbors);
  }
#endif
  out.vertices.resize(v.size());
  for (size_t i = 0; i < v.size(); ++i)
    std::copy(v[i].begin(), v[i].end(), out.vertices[i].begin());
#elif defined(BENCH_CGAL_LOW)
  using K = CGAL::Exact_predicates_inexact_constructions_kernel;
  if constexpr (D == 2) {
    std::vector<K::Point_2> pts, h;
    pts.reserve(input.size());
    for (auto p : input)
      pts.emplace_back(p[0], p[1]);
    CGAL::convex_hull_2(pts.begin(), pts.end(), std::back_inserter(h));
    const size_t n = h.size();
    for (size_t i = 0; i < n; ++i) {
      out.vertices.push_back({int(h[i].x()), int(h[i].y())});
      if (full) {
        out.faces.push_back({i, (i + 1) % n});
        out.neighbors.push_back({(i + n - 1) % n, (i + 1) % n});
      }
    }
  } else {
    std::vector<K::Point_3> pts;
    pts.reserve(input.size());
    for (auto p : input)
      pts.emplace_back(p[0], p[1], p[2]);
    CGAL::Surface_mesh<K::Point_3> h;
    CGAL::convex_hull_3(pts.begin(), pts.end(), h);
    auto xyz = [&](auto v) {
      auto p = h.point(v);
      return Point<3>{int(p.x()), int(p.y()), int(p.z())};
    };
    if (!full)
      for (auto v : h.vertices())
        out.vertices.push_back(xyz(v));
    else {
      std::vector<std::array<Point<3>, 3>> cells;
      Lists links;
      std::map<size_t, size_t> ids;
      for (auto f : h.faces())
        ids.emplace(f.idx(), ids.size());
      for (auto f : h.faces()) {
        auto &c = cells.emplace_back();
        auto &adj = links.emplace_back();
        size_t i = 0;
        for (auto e : CGAL::halfedges_around_face(h.halfedge(f), h)) {
          c.at(i++) = xyz(h.target(e));
          adj.push_back(ids.at(h.face(h.opposite(e)).idx()));
        }
      }
      merge(out, cells, links, true);
    }
  }
#else
  using K = CGAL::Epick_d<CGAL::Dimension_tag<D>>;
  using T = CGAL::Triangulation<K>;
  std::vector<typename K::Point_d> pts;
  pts.reserve(input.size());
  for (auto &p : input)
    pts.emplace_back(p.begin(), p.end());
  T h(D);
  h.insert(pts.begin(), pts.end());
  auto infinity = h.infinite_vertex();
  std::vector<typename T::Full_cell_handle> infinite;
  h.incident_full_cells(infinity, std::back_inserter(infinite));
  std::map<const void *, size_t> ids;
  if (full)
    for (auto c : infinite)
      ids.emplace(&*c, ids.size());
  std::vector<std::array<Point<D>, D>> cells;
  Lists links;
  for (auto c : infinite) {
    auto &s = cells.emplace_back();
    if (full)
      links.emplace_back();
    size_t i = 0;
    for (size_t j = 0; j <= D; ++j)
      if (c->vertex(j) != infinity) {
        auto &p = c->vertex(j)->point();
        for (size_t k = 0; k < D; ++k)
          s[i][k] = int(p.cartesian(k));
        ++i;
        if (full)
          links.back().push_back(ids.at(&*c->neighbor(j)));
      }
  }
  merge(out, cells, links, full);
#endif
  return out;
}

// Canonicalize only outside the timer. Compare unordered incidences,
// independent of facet numbering, orientation and cyclic starting point.
template <size_t D> std::string signature(const Output<D> &o, bool full) {
  std::ostringstream s;
  auto v = o.vertices;
  std::sort(v.begin(), v.end());
  if (std::adjacent_find(v.begin(), v.end()) != v.end())
    throw std::runtime_error("Repeated vertex");
  for (auto p : v) {
    for (auto x : p)
      s << x << ' ';
    s << '\n';
  }
  if (!full)
    return s.str();
  Lists faces = o.faces;
  for (auto &f : faces) {
    for (auto &i : f)
      i = std::lower_bound(v.begin(), v.end(), o.vertices.at(i)) - v.begin();
    std::sort(f.begin(), f.end());
    if (f.size() < D || std::adjacent_find(f.begin(), f.end()) != f.end())
      throw std::runtime_error("Invalid facet");
  }
  auto sorted = faces;
  std::sort(sorted.begin(), sorted.end());
  if (sorted.empty() ||
      std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end())
    throw std::runtime_error("Missing or duplicate facet");
  std::vector<std::string> rows;
  for (size_t i = 0; i < faces.size(); ++i) {
    std::ostringstream r;
    for (auto x : faces[i])
      r << x << ' ';
    r << "| ";
    std::set<size_t> adj;
    for (auto j : o.neighbors.at(i)) {
      auto &back = o.neighbors.at(j);
      if (i == j || std::find(back.begin(), back.end(), i) == back.end() ||
          !adj.insert(
                  std::lower_bound(sorted.begin(), sorted.end(), faces.at(j)) -
                  sorted.begin())
               .second)
        throw std::runtime_error("Invalid adjacency");
    }
    for (auto j : adj)
      r << j << ' ';
    rows.push_back(r.str());
  }
  std::sort(rows.begin(), rows.end());
  for (auto &r : rows)
    s << r << '\n';
  return s.str();
}

template <size_t D> void measure(char **argv) {
  unsigned seed = std::stoul(argv[4]);
  auto input = data<D>(argv[2], std::stoi(argv[3]), seed);
  std::array<std::array<double, 8>, 2> times{};
  std::array<Output<D>, 2> result;
  // Warm both paths, then alternate which output is measured first.
  for (size_t trial = 0; trial < 8; ++trial)
    for (size_t k = 0; k < 2; ++k) {
      const size_t full = (trial + k) % 2;
      std::srand(seed);
      auto start = BenchClock::now();
      auto o = extract(input, full);
      times[full][trial] =
          std::chrono::duration<double, std::milli>(BenchClock::now() - start)
              .count();
      result[full] = std::move(o);
    }
  for (auto &t : times)
    std::sort(t.begin() + 1, t.end());
  if (signature(result[0], false) != signature(result[1], false))
    throw std::runtime_error("Vertex mismatch");
  std::ofstream os(argv[5]);
  os.exceptions(std::ios::badbit | std::ios::failbit);
  os << signature(result[1], true);
  std::cout << times[0][4] << ',' << input.size() << ','
            << result[1].vertices.size() << ',' << result[1].faces.size() << ','
            << times[1][4] << '\n';
}
int main(int argc, char **argv) {
  if (argc != 6)
    return 2;
  switch (std::stoi(argv[1])) {
#if !defined(BENCH_CGAL_HIGH) && !defined(BENCH_CGAL_TRIANGULATION)
  case 2:
    measure<2>(argv);
    break;
  case 3:
    measure<3>(argv);
    break;
#endif
#if !defined(BENCH_CGAL_LOW) && !defined(BENCH_AUTO)
  case 4:
    measure<4>(argv);
    break;
  case 5:
    measure<5>(argv);
    break;
#endif
  default:
    return 2;
  }
}
