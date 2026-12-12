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
 * @file testTriangleCellStar.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2026/12/04
 *
 * Functions for testing class DigitalConvexity specific to segment and triangles.
 *
 * This file is part of the DGtal library.
 */

///////////////////////////////////////////////////////////////////////////////
// Independent exact reference for small coordinates. In barycentric
// coordinates the feasible region is bounded. If nonempty, it contains
// an intersection of two independent active constraint lines, even
// when the geometric image has rank zero or one.
#include "DGtal/geometry/volumes/DigitalConvexity.h"
#include <random>
#include <stdexcept>
#include <iostream>

static void check(bool ok)
{
  if (!ok) throw std::runtime_error("Triangle cell star mismatch");
}

// Establishes the constraints related to a triangle abc (open or not)
// and checks that q belongs to it.
template<class P>
std::pair<bool,bool> touches(const P& a,const P& b,const P& c,const P& q,bool open=false)
{
  struct Line { long long x,y,h; bool needsSlack=false; };
  std::vector<Line> constraints{{-1,0,0},{0,-1,0},{1,1,1}};
  for (unsigned k=0;k<P::dimension;++k)
    {
      const int x=2*(b[k]-a[k]), y=2*(c[k]-a[k]);
      const int h=q[k]-2*a[k], r=q[k]%2!=0;
      constraints.push_back({x,y,h+r,r!=0});
      constraints.push_back({-x,-y,-h+r,r!=0});
    }
  if (open)
    {
      // Independent rank check via the Gram determinant (small inputs).
      const P u=b-a,v=c-a;
      if (u.dot(u)*v.dot(v)==u.dot(v)*u.dot(v)) return {false,false};
      for (int i=0;i<3;++i) constraints[i].needsSlack=true;
    }
  bool feasible=false;
  for (auto u:constraints)
    for (auto v:constraints)
      {
        const auto det=u.x*v.y-v.x*u.y;
        if (det<=0) continue;
        const auto x=u.h*v.y-v.h*u.y, y=u.x*v.h-v.x*u.h;
        if (std::all_of(constraints.begin(),constraints.end(),[&](auto w) {
              return w.x*x+w.y*y<=w.h*det;
            }))
          {
            feasible=true;
            // Average the witnesses to obtain simultaneous strict slack.
            for (auto& w:constraints)
              if (w.x*x+w.y*y<w.h*det) w.needsSlack=false;
          }
      }
  for (int i=0;i<3;++i) feasible &= !constraints[i].needsSlack;
  return {feasible,feasible && std::none_of(constraints.begin(),constraints.end(),
    [](auto w){return w.needsSlack;})};
}

// Checks all optimized methods to compute the star of the cover of a
// segment or a triangle in arbitrary dimension, and the related
// problems of full subconvexity and covering.
template<unsigned D>
void exercise()
{
  using DC=DGtal::DigitalConvexity<DGtal::KhalimskySpaceND<D,int>>;
  using P=typename DC::Point;
  DC dc(P::diagonal(-10),P::diagonal(10));
  DC safe(P::diagonal(-10),P::diagonal(10),true);
  std::mt19937 rng(17+D);
  std::size_t checked=0;
  for (int trial=0;trial<40;++trial)
    {
      P a,b,c;
      for (unsigned i=0;i<D;++i)
        {
          a[i]=int(rng()%3)-1;
          b[i]=int(rng()%3)-1;
          c[i]=int(rng()%3)-1;
        }
      if (trial%8==0) b=c=a;
      if (trial%8==1) c=a;
      if (trial%8==2) c=2*b-a;
      const auto star=dc.StarCvxH(a,b,c);
      const auto cover=dc.CoverCvxH(a,b,c);
      check(star.includes(cover) && dc.isFullyCovered(a,b,c,cover));
      if (a==c) {
        check(dc.CoverCvxH(a,b)==cover && dc.StarCvxH(a,b)==star);
        check(dc.isFullyCovered(a,b,cover));
      }
      if (a==b && b==c)
        {
          unsigned n=1;
          for (unsigned i=0;i<D;++i) n*=3;
          check(star.size()==n && dc.StarCvxH(a)==star && dc.CoverCvxH(a)==cover && cover.size()==1);
        }
      DGtal::HyperRectDomain<typename DC::Space> domain(
        2*a.inf(b).inf(c)-P::diagonal(1),2*a.sup(b).sup(c)+P::diagonal(1));
      const auto os=dc.StarOpenTriangle(a,b,c);
      const auto oc=dc.CoverOpenTriangle(a,b,c);
      check(dc.isOpenTriangleFullySubconvex(a,b,c,os));
      std::size_t ns=0,nc=0;
      std::size_t n=0,m=0;
      for (const auto& q:domain)
        {
          const auto [hit,inside]=touches(a,b,c,q);
          check(star.contains(q)==hit);
          check(cover.contains(q)==inside);
          m+=inside; n+=hit;
          const auto [s,t]=touches(a,b,c,q,true);
          check(os.contains(q)==s && oc.contains(q)==t);
          ns+=s; nc+=t;
          ++checked;
        }
      check(os.size()==ns && oc.size()==nc);
      check(star.size()==n && cover.size()==m);
      for (unsigned k=0;k<D;++k)
        {
          check(safe.CoverCvxH(c,a,b,k)==cover);
          check(safe.StarOpenTriangle(c,b,a,k)==os);
          check(safe.CoverOpenTriangle(b,c,a,k)==oc);
          const auto segment=dc.CoverCvxH(a,b,k);
          const auto segmentStar=dc.StarCvxH(a,b,k);
          check(dc.isFullyCovered(b,a,segment));
          check(dc.isFullySubconvex(a,b,segmentStar));
          check(dc.isFullySubconvex(a,b,segmentStar,true));
          check(dc.isFullyCovered(a,b,segmentStar,true));
          check(dc.isFullySubconvex(a,b,c,segmentStar,true)==segmentStar.includes(dc.StarCvxH(a,b,c,k)));
          check(dc.isOpenTriangleFullySubconvex(a,b,c,segmentStar,true)==segmentStar.includes(dc.StarOpenTriangle(a,b,c,k)));
          check(!dc.isFullySubconvex(a,b,segment));
          check(safe.isFullyCovered(a,b,segment));
          const auto permuted=dc.StarCvxH(c,a,b,k);
          check(permuted.axis()==k && permuted==star);
          check(safe.StarCvxH(b,a,c,k)==permuted);
        }
      check(dc.isFullySubconvex(a,b,c,star));
      check(!dc.isFullySubconvex(a,b,c,typename DC::LatticeSet(star.axis())));
      if constexpr (D>=2 && D<=4)
        {
          std::vector<P> x{a,b,c};
          std::sort(x.begin(),x.end());
          x.erase(std::unique(x.begin(),x.end()),x.end());
          check(dc.StarCvxH(x,star.axis())==star);
        }
    }
  std::cout<<D<<"D: "<<checked<<" cell predicates verified\n";
}

int main()
{
  exercise<1>(); exercise<2>(); exercise<3>(); exercise<4>(); exercise<5>();
  using DC=DGtal::DigitalConvexity<DGtal::KhalimskySpaceND<3,int>>;
  using P=DC::Point;
  DC dc(P::diagonal(-5),P::diagonal(5));
  const P o{0,0,0}, e{1,0,0};
  DC::LatticeSet endpoints(0);
  endpoints.insert(2*o); endpoints.insert(2*e);
  check(!dc.isFullyCovered(o,e,endpoints));
  check(dc.CoverCvxH(o,e).size()==3);
  // A long axis stays compressed. Translation must not overflow supports.
  const P a{900000000,0,0}, b{-900000000,1,0}, c{900000000,0,1};
  const auto star=dc.StarCvxH(a,b,c);
  check(star.axis()==0 && star.contains(2*a) && star.contains(2*b) && star.contains(2*c));
  // A long, thin triangle with a constant third coordinate.
  const P f{100000000,0,0}, g{0,1,0};
  const auto interior=dc.CoverOpenTriangle(o,f,g);
  check(interior.contains(P{1,1,0}) && !interior.contains(P{1,1,1}));
  check(!dc.StarOpenTriangle(o,f,g).contains(2*o));
  check(dc.isFullyCovered(o,f,dc.CoverCvxH(o,f,0)));
  // A hole strictly between the endpoints of one packed row.
  auto broken=dc.CoverCvxH(o,f,0);
  broken.erase(P{101,0,0});
  check(!dc.isFullyCovered(o,f,broken));
  // Simultaneous crossings, negative directions and a missing intermediate cell.
  const P v{-3,3,0};
  auto diagonal=dc.CoverCvxH(o,v);
  diagonal.erase(P{-3,3,0});
  check(!dc.isFullyCovered(v,o,diagonal));
  using Large=DGtal::DigitalConvexity<DGtal::KhalimskySpaceND<3,std::int64_t>>;
  using Q=Large::Point;
  Large fast(Q::diagonal(-5),Q::diagonal(5));
  Large safe(Q::diagonal(-5),Q::diagonal(5),true);
  for (auto t : {262140LL,262144LL,-262145LL,(1LL<<39)-4,1LL<<39,1LL<<55})
    {
      Q x{t,t,t},y=x+Q{3,-1,1},z=x+Q{0,2,1};
      auto cells=safe.StarCvxH(x,y,z);
      check(fast.StarCvxH(x,y,z)==cells);
      check(fast.isFullySubconvex(x,y,z,cells,true));
      check(fast.isFullyCovered(x,y,safe.CoverCvxH(x,y)));
    }
  // overflow check.
  bool threw=false;
  try { dc.StarCvxH(P::diagonal(std::numeric_limits<int>::max()),a,b); }
  catch (const std::overflow_error&) { threw=true; }
  check(threw);
}
