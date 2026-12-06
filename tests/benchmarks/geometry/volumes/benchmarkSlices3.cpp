#include "DGtal/geometry/volumes/ConvexityHelper.h"
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/convex_hull_3.h>
#include <random>
#include <chrono>
#include <iostream>
#include <set>
using H=DGtal::ConvexityHelper<3,int,std::int64_t>;
using Points=H::PointRange;
using Clock=std::chrono::steady_clock;

using Scan = DGtal::detail::LatticeConvexHullBySlices<H::Point>;
using Hull = DGtal::QuickHull<DGtal::ConvexHullIntegralKernel<3,int,std::int64_t>>;

Points direct(const Points& points)
{
  Hull hull;
  if (!hull.setInput(points,false) || !hull.computeConvexHull(Hull::Status::VerticesCompleted))
    throw std::runtime_error("QuickHull failed");
  Points result;
  hull.getVertexPositions(result);
  return result;
}

int main()
{
  std::cout<<"shape,scale,seed,n,auto_input,vertices,direct_ms,sorted_xy_ms,auto_ms,polytope_ms,cgal_ms"<<std::endl;
  for (auto [shape,r]:std::vector<std::pair<std::string,int>>{
      {"ball",2},{"ball",18},{"ball",40},{"box",13},{"box",25},{"cloud",20},{"cloud",50},{"cloud",80},{"cloud",150},{"cloud",500},{"cloud",1000},{"shell",18},{"shell",40},{"shell",65},{"boxSurface",40}}){
    for (int seed:{17,41,73}) {
      std::mt19937 rng(seed);
      Points input;
      if (shape=="cloud") {
        std::uniform_int_distribution<int> coord(-r,r);
        std::set<H::Point> unique;
        while (unique.size()<20000) unique.emplace(coord(rng),coord(rng),coord(rng));
        input.assign(unique.begin(),unique.end());
      } else {
        for(int z=-r;z<=r;++z)
          for(int x=-r;x<=r;++x)
            for(int y=-r;y<=r;++y){
              int d=x*x+y*y+z*z;
              bool keep = d <= r*r;
              if (shape == "shell") keep = keep && d > (r-1)*(r-1);
              if (shape == "box") keep = true;
              if (shape == "boxSurface")
                keep = std::max({std::abs(x),std::abs(y),std::abs(z)}) == r;
              if (keep)
                input.emplace_back(x,y,z);
            }
      }
      std::shuffle(input.begin(),input.end(),rng);
      std::vector<CGAL::Exact_predicates_inexact_constructions_kernel::Point_3> cgalInput;
      for (const auto& p : input) cgalInput.emplace_back(p[0],p[1],p[2]);
      const auto reduced = Scan::spatial(input);
      auto reference = direct(input);
      std::sort(reference.begin(),reference.end());
      std::vector<double> times[5];
      for (int repeat=0; repeat<=5; ++repeat)
        for (int i=0; i<5; ++i) {
          const int mode=(i+repeat)%5;
          std::srand(seed);
          Points vertices;
          const auto start=Clock::now();
          if (mode==4) {
            using K = CGAL::Exact_predicates_inexact_constructions_kernel;

            CGAL::Surface_mesh<K::Point_3> mesh;
            CGAL::convex_hull_3(cgalInput.begin(),cgalInput.end(),mesh);
            const auto stop=Clock::now();
            for (auto v : mesh.vertices()) {
              const auto& p=mesh.point(v);
              vertices.emplace_back(int(p.x()),int(p.y()),int(p.z()));
            }
            std::sort(vertices.begin(),vertices.end());
            if (reference!=vertices) throw std::runtime_error("CGAL vertex mismatch");
            if (repeat) times[mode].push_back(std::chrono::duration<double,std::milli>(stop-start).count());
            continue;
          }
          if (mode==3) {
            const auto polytope=H::computeLatticePolytope(input,false,false);
            const auto stop=Clock::now();
            for (const auto& p:reference)
              if (!polytope.isInside(p)) throw std::runtime_error("Missing vertex");
            if (repeat) times[mode].push_back(std::chrono::duration<double,std::milli>(stop-start).count());
            continue;
          }
          if (mode==0) vertices=direct(input);
          if (mode==1) vertices=direct(Scan::reduce(input,0,1));
          if (mode==2) vertices=H::computeConvexHullVertices(input,false);
          const auto stop=Clock::now();
          std::sort(vertices.begin(),vertices.end());
          if (reference!=vertices) throw std::runtime_error("Vertex mismatch");
          if (repeat) times[mode].push_back(std::chrono::duration<double,std::milli>(stop-start).count());
        }
      std::cout<<shape<<','<<r<<','<<seed<<','<<input.size()<<','
               <<(reduced ? reduced->size() : input.size())<<','<<reference.size();
      for (auto& t:times) {
        std::sort(t.begin(),t.end());
        std::cout<<','<<t[2];
      }
      std::cout<<std::endl;
    }
  }
}
