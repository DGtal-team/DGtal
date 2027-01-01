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
 * @file testThinEnvelope.cpp
 * @ingroup Tests
 * Tests for controlled peeling and distance-ordered thin envelopes.
 */
#include "DGtal/geometry/volumes/DigitalConvexity.h"
#include "DGtal/geometry/volumes/PConvexity.h"
#include "DGtalCatch.h"
#include <algorithm>
#include <limits>

namespace
{
  using namespace DGtal;
  template <Dimension D>
  using DC = DigitalConvexity<KhalimskySpaceND<D, int>>;

  // Independent of the peeling predicates. Any proper fully convex subset
  // containing X would allow at least one such deletion (peeling theorem).
  template <Dimension D>
  void checkThin( typename DC<D>::PointRange x )
  {
    using Point = typename DC<D>::Point;
    using A     = typename DC<D>::ThinEnvelopeAlgorithm;
    const DC<D> dc( Point::diagonal( -32 ), Point::diagonal( 32 ) );
    const PConvexity<typename DC<D>::Space> check;
    const auto input = x;
    std::sort( x.begin(), x.end() );
    x.erase( std::unique( x.begin(), x.end() ), x.end() );
    const auto expected = dc.thinEnvelope( input );
    for ( auto algo : { A::PEELING, A::INTERVAL, A::FORWARD } )
    {
      CAPTURE( D, static_cast<int>( algo ) );
      const auto y = dc.thinEnvelope( input, algo );
      if ( algo != A::PEELING )
        REQUIRE( y == expected );
      REQUIRE( std::is_sorted( y.begin(), y.end() ) );
      REQUIRE( std::adjacent_find( y.begin(), y.end() ) == y.end() );
      REQUIRE( std::includes( y.begin(), y.end(), x.begin(), x.end() ) );
      REQUIRE( dc.thinEnvelope( x, algo ) == y );
      REQUIRE( dc.thinEnvelope( y, algo ) == y );
      if ( y.empty() )
        continue;
      REQUIRE( check.isPConvex( y ) );
      for ( std::size_t i = 0; i < y.size(); ++i )
      {
        if ( std::binary_search( x.begin(), x.end(), y[ i ] ) )
          continue;
        auto z = y;
        z.erase( z.begin() + i );
        REQUIRE_FALSE( check.isPConvex( z ) );
      }
    }
  }

  TEST_CASE( "Thin envelopes preserve their input and are inclusion-minimal",
             "[thin-envelope]" )
  {
    checkThin<2>( {} );
    checkThin<2>( { { 1, 1 }, { 1, 1 } } );
    checkThin<2>( { { -1, 1 }, { 1, 2 }, { -1, 1 }, { 0, 0 } } );
    checkThin<2>( { { 0, 0 }, { 1, 1 }, { 0, 1 }, { 1, 0 } } );
    checkThin<3>( { { 0, 0, 0 }, { 1, 1, 1 }, { 4, 4, 4 } } );
    checkThin<3>( { { 2, 1, -1 }, { 0, 0, 0 }, { 2, 1, -1 }, { 3, -2, 4 } } );
    checkThin<3>( { { 2, 3, 4 }, { 3, -1, 0 }, { -1, 1, 2 }, { 2, -2, 1 } } );
    checkThin<4>( { { 0, 0, 0, 0 },
                    { 2, 1, 1, 0 },
                    { 1, 0, 2, 1 },
                    { 0, 2, 2, 1 },
                    { 0, 2, 0, 2 } } );
  }

  TEST_CASE( "Distance comes first and the point comparator resolves ties",
             "[thin-envelope]" )
  {
    using A = DC<2>::ThinEnvelopeAlgorithm;
    using R = DC<2>::PointRange;
    const DC<2> dc( { -10, -10 }, { 10, 10 } );
    const R x{ { 0, 0 }, { 5, 4 } };
    const R classic{ { 0, 0 }, { 1, 1 }, { 2, 2 },
                     { 3, 3 }, { 4, 4 }, { 5, 4 } };
    const R byDistance{ { 0, 0 }, { 1, 1 }, { 2, 2 },
                        { 3, 2 }, { 4, 3 }, { 5, 4 } };
    const R tie{ { 0, 0 }, { 2, 1 } }, upper{ { 0, 0 }, { 1, 1 }, { 2, 1 } },
    lower{ { 0, 0 }, { 1, 0 }, { 2, 1 } };
    const auto reverse = []( const auto & a, const auto & b ) { return b < a; };
    REQUIRE( dc.thinEnvelope( x, A::PEELING ) == classic );
    for ( auto a : { A::PEELING, A::INTERVAL, A::FORWARD } )
    {
      REQUIRE( dc.thinEnvelope( tie, a ) == upper );
      REQUIRE( dc.thinEnvelope( tie, a, reverse ) == lower );
      if ( a == A::PEELING )
        continue;
      REQUIRE( dc.thinEnvelope( x, a ) == byDistance );
      REQUIRE( dc.thinEnvelope( x, a, reverse ) == byDistance );
    }
  }

  TEST_CASE(
  "The forward pass handles non-lexicographic equal-distance plateaus",
  "[thin-envelope]" )
  {
    using A = DC<3>::ThinEnvelopeAlgorithm;
    const DC<3> dc( { -16, -16, -16 }, { 16, 16, 16 } );
    const DC<3>::PointRange x{
    { 0, 0, -3 }, { 0, 0, 3 }, { 2, 1, 3 }, { 2, 1, -3 } };
    const auto middleFirst = []( const auto & p, const auto & q )
    { return std::abs( p[ 2 ] ) < std::abs( q[ 2 ] ); };
    const auto y = dc.thinEnvelope( x, A::INTERVAL, middleFirst );
    REQUIRE( y == dc.thinEnvelope( x, A::FORWARD, middleFirst ) );
    REQUIRE( PConvexity<DC<3>::Space>().isPConvex( y ) );
  }

  TEST_CASE( "A large oblique simplex activates the tangent strategy",
             "[thin-envelope]" )
  {
    using A   = DC<3>::ThinEnvelopeAlgorithm;
    using Env = EnvelopeByIntervalPeeling<DC<3>::Space>;
    const DC<3> dc( { -16, -16, -16 }, { 16, 16, 16 } );
    const DC<3>::PointRange x{
    { 0, 0, 0 }, { 8, -4, 8 }, { -8, -8, 4 }, { 4, -8, -8 } };
    Env env( x );
    while ( env.parallelPeeling() )
    {
    }
    REQUIRE( env.envelopeIntervals().size() >= Env::tangentThreshold );
    const auto y = dc.thinEnvelope( x, A::FORWARD );
    REQUIRE( y == dc.thinEnvelope( x, A::INTERVAL ) );
    REQUIRE( PConvexity<DC<3>::Space>().isPConvex( y ) );
  }

  TEST_CASE( "Doubling is checked before constructing the dilated polytope",
             "[thin-envelope]" )
  {
    using A = DC<2>::ThinEnvelopeAlgorithm;
    const DC<2> dc( { -1, -1 }, { 1, 1 } );
    const DC<2>::PointRange x{ { 0, 0 },
                               { std::numeric_limits<int>::max(), 1 } };
    for ( auto a : { A::PEELING, A::INTERVAL, A::FORWARD } )
      REQUIRE_THROWS_AS( dc.thinEnvelope( x, a ), std::overflow_error );
  }
} // namespace
