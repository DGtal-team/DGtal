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
 * @file testCompressedDigitalSets.cpp
 * @ingroup Tests
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5807), University of Savoie, France
 * @brief Tests domain-aware sets backed by compressed point containers.
 */

#include <iterator>
#include <set>
#include <unordered_set>
#include "DGtal/kernel/SpaceND.h"
#include "DGtal/kernel/domains/HyperRectDomain.h"
#include "DGtal/kernel/sets/CDigitalSet.h"
#include "DGtal/kernel/sets/DigitalSetByIntervals.h"
#include "DGtal/kernel/sets/DigitalSetByUnorderedBlock.h"

using Space = DGtal::SpaceND<2, int>;
using Point = Space::Point;
using Domain = DGtal::HyperRectDomain<Space>;

// Checks variants of Set against the standard std::set of lattice points.
template <typename Set>
bool testSet( Set a, Set b )
{
  BOOST_CONCEPT_ASSERT(( DGtal::concepts::CDigitalSet<Set> ));
  const Point p( -2, 1 ), q( 1, 1 ), r( 2, 1 ), s( -1, 0 );
  a.insert( p );
  a.insertNew( q );
  b.insert( q );
  b.insert( r );
  b.insert( s );
  a += b;
  a += a;
  const std::set<Point> expected{ p, q, r, s };
  const Set& observed = a;
  if ( a.size() != expected.size() || !a.domain().isInside( r )
       || !observed( q ) || observed.find( r ) == observed.end()
       || observed( Point( 0, 0 ) )
       || std::set<Point>( observed.begin(), observed.end() ) != expected )
    return false;

  Point lo, hi;
  a.computeBoundingBox( lo, hi );
  if ( lo != Point( -2, 0 ) || hi != Point( 2, 1 ) ) return false;
  std::set<Point> complement;
  auto out = std::inserter( complement, complement.end() );
  observed.computeComplement( out );
  std::set<Point> expectedComplement;
  for ( const auto& point : a.domain() )
    if ( !expected.count( point ) ) expectedComplement.insert( point );
  if ( complement != expectedComplement ) return false;

  Set copy( observed );
  copy.assignFromComplement( observed );
  if ( std::set<Point>( copy.begin(), copy.end() ) != expectedComplement ) return false;
  copy.assignFromComplement( copy );
  if ( std::set<Point>( copy.begin(), copy.end() ) != expected ) return false;
  copy.erase( copy.find( p ) );
  if ( copy( p ) || copy.erase( r ) != 1 || copy.erase( r ) != 0 ) return false;
  copy.erase( copy.begin(), copy.end() );
  return copy.empty() && observed.size() == expected.size();
}

int main()
{
  using Intervals = DGtal::DigitalSetByIntervals<Domain>;
  using Blocks = DGtal::DigitalSetByUnorderedBlock<Domain>;
  using Ordered = DGtal::DigitalSetByAssociativeContainer<Domain, std::set<Point>>;
  using Unordered = DGtal::DigitalSetByAssociativeContainer<Domain, std::unordered_set<Point>>;
  const Domain domain( Point( -3, -2 ), Point( 3, 2 ) );

  static_assert( std::input_iterator<Blocks::ConstIterator> );
  static_assert( ! std::forward_iterator<Blocks::ConstIterator> );
  static_assert( std::bidirectional_iterator<Intervals::ConstIterator> );

  Intervals horizontal( domain ), vertical( domain, 1 );
  horizontal.insert( Point( 0, 0 ) );
  vertical.insert( Point( 1, 0 ) );
  vertical += horizontal;
  if ( vertical.container().axis() != 1 || !vertical( Point( 0, 0 ) ) ) return 1;
  vertical.assignFromComplement( vertical );
  if ( vertical.container().axis() != 1 || vertical( Point( 0, 0 ) ) ) return 1;

  return testSet( Intervals( domain, 1 ), Intervals( domain, 1 ) )
      && testSet( Intervals( domain, 1 ), Intervals( domain ) )
      && testSet( Blocks( domain ), Blocks( domain ) )
      && testSet( Ordered( domain ), Ordered( domain ) )
      && testSet( Unordered( domain ), Unordered( domain ) ) ? 0 : 1;
}
