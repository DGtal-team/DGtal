// Compile with -O3 against each revision. Pass any argument to dump cells.
#include "DGtal/geometry/volumes/DigitalConvexity.h"
#include <chrono>
#include <iostream>
int main(int argc,char**)
{
  using DC=DGtal::DigitalConvexity<DGtal::KhalimskySpaceND<3,int>>;
  using P=DC::Point;
  DC dc(P::diagonal(-200),P::diagonal(200));
  std::cout<<"vertices,scale,cells,median_us\n";
  for(int v:{2,3}) for(int n:{4,16,64})
    {
      P a{0,0,0},b{n,n/2,1},c{1,n,n/2};
      auto run=[&]{return v==2?dc.CoverCvxH(a,b,0):dc.CoverCvxH(a,b,c,0);};
      auto ref=run();
      if(argc>1) for(auto q:ref) std::cerr<<v<<" "<<n<<" "<<q<<"\n";
      std::vector<double> times;
      for(int i=0;i<9;++i)
        {
          auto start=std::chrono::steady_clock::now();
          size_t total=0;
          for(int j=0;j<20;++j) total+=run().size();
          times.push_back(std::chrono::duration<double,std::micro>(
            std::chrono::steady_clock::now()-start).count()/20);
          if(total!=20*ref.size()) return 1;
        }
      std::sort(times.begin(),times.end());
      std::cout<<v<<","<<n<<","<<ref.size()<<","<<times[4]<<std::endl;
    }
}
