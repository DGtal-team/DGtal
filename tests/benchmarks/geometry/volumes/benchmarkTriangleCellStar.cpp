// Compare polytope construction and the direct scan. Archived timings predate the shared support generator.
#include "DGtal/geometry/volumes/DigitalConvexity.h"
#include <chrono>
#include <iostream>
#include <stdexcept>

using DC=DGtal::DigitalConvexity<DGtal::KhalimskySpaceND<3,int>>;
using P=DC::Point;
DC::LatticeSet previous(const P& a,const P& b,const P& c)
{
  using H=DGtal::ConvexityHelper<3,int,std::int64_t>;
  auto poly=H::computeTriangle(a,b,c,true);
  if (!poly.isValid()) return DC::LatticeSet();
  for (unsigned k=0;k<3;++k) poly+=H::LatticePolytope::UnitSegment(k);
  DC::Counter counter(poly);
  auto axis=counter.longestAxis();
  return DC::LatticeSet(counter.getLatticeCells(axis),axis);
}

int main()
{
  DC dc(P::diagonal(-200),P::diagonal(200));
  std::cout<<"shape,scale,cells,previous_us,direct_us\n";
  for (int n:{4,16,64})
    for (int kind=0;kind<4;++kind)
      {
        P a{0,0,0}, b{n,n/2,-n/4}, c{-n/2,n,n/2};
        if (kind==0) b=c=a;
        if (kind==1) c=-b;
        if (kind==2) b[2]=c[2]=0;
        auto reference=previous(a,b,c);
        if (!(reference==dc.StarCvxH(a,b,c))) throw std::runtime_error("Different stars");
        double samples[2][9]{};
        for (int trial=0;trial<10;++trial)
          for (int k=0;k<2;++k)
            {
              int method=(trial+k)%2;
              const int repeat=kind==0 ? 500 : n==4 ? 50 : n==16 ? 10 : 1;
              const auto start=std::chrono::steady_clock::now();
              for(int i=0;i<repeat;++i) {
                auto cells=method ? dc.StarCvxH(a,b,c) : previous(a,b,c);
                if(cells.empty()) throw std::runtime_error("Empty star");
              }
              const auto elapsed=std::chrono::steady_clock::now()-start;
              if(trial) samples[method][trial-1]=std::chrono::duration<double,std::micro>(elapsed).count()/repeat;
            }
        for(auto& row:samples) std::sort(std::begin(row),std::end(row));
        const char* names[]={"point","segment","horizontal","oblique"};
        std::cout<<names[kind]<<','<<n<<','<<reference.size()<<','<<samples[0][4]<<','<<samples[1][4]<<'\n';
      }
}
