// Compile twice, using either the previous or the updated generic hull header.
// All cases time compute(), including rank detection, projection and index recovery.
#include "DGtal/geometry/tools/GenericLatticeConvexHull.h"
#include <algorithm>
#include <chrono>
#include <iostream>
#include <random>
#include <set>
#include <stdexcept>

template<unsigned D> void run(unsigned rank,int side,unsigned seed) {
  using H=DGtal::GenericLatticeConvexHull<D,int,std::int64_t>;
  using P=typename H::Point;
  std::vector<P> input;
  std::set<P> corners;
  const int depth=rank==2 ? 1 : side;
  for(int z=0;z<depth;++z)
    for(int y=0;y<side;++y)
      for(int x=0;x<side;++x) {
        P p;
        p[0]=x; p[1]=y;
        if constexpr(D>=3) p[2]=rank==2 ? 7+x-2*y : z;
        if constexpr(D>=4) p[3]=3+x+y+z;
        input.push_back(p);
        if((!x || x==side-1) && (!y || y==side-1) && (!z || z==depth-1))
          corners.insert(p);
      }
  std::mt19937 rng(seed);
  std::shuffle(input.begin(),input.end(),rng);
  std::vector<double> times;
  for(int i=0;i<8;++i) {
    H hull;
    std::srand(seed);
    auto start=std::chrono::steady_clock::now();
    bool ok=hull.compute(input);
    auto stop=std::chrono::steady_clock::now();
    if(!ok || hull.affine_dimension!=int(rank) || hull.facets.size()!=2*rank ||
       std::set<P>(hull.positions.begin(),hull.positions.end())!=corners)
      throw std::runtime_error("Incorrect hull");
    for(size_t j=0;j<hull.positions.size();++j)
      if(input.at(hull.vertex2point.at(j))!=hull.positions[j])
        throw std::runtime_error("Incorrect input index");
    if(i) times.push_back(std::chrono::duration<double,std::milli>(stop-start).count());
  }
  std::sort(times.begin(),times.end());
  std::cout<<D<<','<<rank<<','<<input.size()<<','<<seed<<','<<times[3]<<'\n';
}
int main() {
  std::cout<<"ambient,rank,n,seed,ms\n";
  for(unsigned seed:{17,41,73}) {
    for(int side:{16,160}) {
      run<2>(2,side,seed); run<3>(2,side,seed); run<4>(2,side,seed);
    }
    for(int side:{6,30}) {
      run<3>(3,side,seed); run<4>(3,side,seed);
    }
  }
}
