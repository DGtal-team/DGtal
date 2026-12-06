#include "DGtal/geometry/tools/QuickHull.h"
#include "DGtal/geometry/tools/LatticeConvexHullBySlices.h"
#include <chrono>
#include <random>
#include <set>
#include <iostream>
using Hull = DGtal::QuickHull<DGtal::ConvexHullIntegralKernel<2,int,std::int64_t>>;
using Point = Hull::Point;
using Points = std::vector<Point>;
using Scan = DGtal::detail::LatticeConvexHullBySlices<Point>;
using Timer = std::chrono::steady_clock;

Points compute(const Points& input, int mode)
{
  if (mode < 2) {
    Hull hull;
    Points out;
    if (!hull.setInput(input,mode==0) || !hull.computeConvexHull(Hull::Status::VerticesCompleted))
      throw std::runtime_error("QuickHull failed");
    hull.getVertexPositions(out);
    return out;
  }
  if (mode == 2) {
    auto copy = input;
    std::sort(copy.begin(),copy.end());
    return Scan::reduce(std::move(copy),0,1);
  }
  if (mode == 3) return Scan::reduce(input,0,1);
  return Scan::planar(input);
}

int main()
{
  std::cout << "shape,n,seed,h,quick_us,quick_unique_input_us,sort_us,radix_us,auto_us\n";
  for (int seed : {17,41,73})
    for (int n : {32,128,512,4096,32768})
      for (std::string shape : {"dense","sparse","thin","circle","sorted"}) {
        std::mt19937 rng(seed);
        int width = shape=="dense" ? int(std::sqrt(2*n))+1 : 10000001;
        std::set<Point> unique;
        while (int(unique.size()) < n) {
          Point p(int(rng()%width),int(rng()%width));
          if (shape=="thin") p[1] %= 16;
          if (shape=="circle") {
            double a = 6.283185307179586 * unique.size()/n;
            p = Point(std::lround(10000000*cos(a)),std::lround(10000000*sin(a)));
          }
          unique.insert(p);
        }
        Points input(unique.begin(),unique.end());
        if (shape!="sorted") std::shuffle(input.begin(),input.end(),rng);
        auto reference = compute(input,3);
        if (compute(input,4)!=reference) throw std::runtime_error("cycle mismatch");
        std::sort(reference.begin(),reference.end());
        std::vector<double> times[5];
        for (int repeat=0;repeat<7;++repeat)
          for (int i=0;i<5;++i) {
            int mode=(i+repeat)%5;
            auto start=Timer::now();
            auto out=compute(input,mode);
            auto stop=Timer::now();
            std::sort(out.begin(),out.end());
            if (out!=reference) throw std::runtime_error("vertex mismatch");
            times[mode].push_back(std::chrono::duration<double,std::micro>(stop-start).count());
          }
        std::cout << shape << ',' << n << ',' << seed << ',' << reference.size();
        for (auto& t : times) {
          std::sort(t.begin(),t.end());
          std::cout << ',' << t[3];
        }
        std::cout << std::endl;
      }
}
