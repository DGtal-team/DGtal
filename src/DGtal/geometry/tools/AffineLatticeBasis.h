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

#pragma once

/**
 * @file AffineLatticeBasis.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * Integer affine lattices and their coordinate maps.
 *
 * This file is part of the DGtal library.
 */

#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include "DGtal/geometry/tools/AffineBasis.h"
#include "DGtal/math/linalg/IntegerMatrixFunctions.h"

namespace DGtal
{
  /// The saturated lattice of an affine space with an integer origin.
  /// Its lifting matrix B and coordinate matrix C satisfy C B = I.
  /// Integer points in the affine space have unique integer coordinates
  /// in this basis, including points outside the lattice of the input directions.
  ///
  /// @tparam TPoint an ambient point type with signed integer coordinates.
  /// All intermediate results must fit in the coordinate type. Use a
  /// multiprecision point type when no bound on these values is known.
  template <typename TPoint>
  class AffineLatticeBasis
  {
  public:
    using Point = TPoint;
    using Integer = typename Point::Coordinate;
    using Coordinates = std::vector<Integer>;
    using Points = std::vector<Point>;

    static_assert( std::numeric_limits<Integer>::is_integer
                   && std::numeric_limits<Integer>::is_signed,
                   "AffineLatticeBasis requires signed integer coordinates" );

    /// Constructs the saturated lattice of the given affine basis.
    /// @param[in] affine an affine basis, whose directions may be nonprimitive.
    /// @throws std::invalid_argument if the affine basis is invalid or dependent.
    explicit AffineLatticeBasis( const AffineBasis<Point>& affine )
      : myOrigin( affine.origin() )
    {
      if ( ! affine.isValid() )
        throw std::invalid_argument( "AffineLatticeBasis: invalid affine basis" );
      initialize( affine.basis() );
    }

    /// Constructs the saturated lattice of the affine span of the input.
    /// The first point is the origin. Only an independent set of directions
    /// is retained during the scan before the unimodular reduction.
    /// @tparam TInputPoint an integer point type of the ambient dimension.
    /// Its coordinates must be representable in Integer.
    /// @param[in] points a nonempty range of integer points.
    /// @throws std::invalid_argument if the range is empty.
    template <typename TInputPoint>
    explicit AffineLatticeBasis( const std::vector<TInputPoint>& points )
    {
      static_assert( TInputPoint::dimension == Point::dimension,
                     "The input and ambient dimensions must match" );
      static_assert( std::numeric_limits<typename TInputPoint::Coordinate>::is_integer,
                     "AffineLatticeBasis requires integer input points" );
      if ( points.empty() )
        throw std::invalid_argument( "AffineLatticeBasis: empty point set" );
      const auto [ origin, directions ] = AffineGeometry<Point>::affineBasis( points );
      myOrigin = origin;
      initialize( directions );
    }

    /// @return the rank of the affine lattice.
    std::size_t dimension() const { return myDirections.size(); }

    /// @return the integer origin of the affine lattice.
    const Point& origin() const { return myOrigin; }

    /// @return the columns of the lifting matrix B, as ambient vectors.
    const Points& basis() const { return myDirections; }

    /// @return the rows of the coordinate matrix C, as ambient vectors.
    const Points& coordinateRows() const { return myCoordinateRows; }

    /// @return whether the ambient integer point belongs to the affine lattice.
    bool contains( const Point& p ) const
    {
      const Point displacement = p - myOrigin;
      return liftDisplacement( applyCoordinateRows( displacement ) ) == displacement;
    }

    /// @param[in] p an ambient integer point.
    /// @return the integer coordinates of p in the saturated basis.
    /// @throws std::invalid_argument if p lies outside the affine space.
    Coordinates coordinates( const Point& p ) const
    {
      const Point displacement = p - myOrigin;
      auto result = applyCoordinateRows( displacement );
      if ( liftDisplacement( result ) != displacement )
        throw std::invalid_argument( "AffineLatticeBasis: point outside the affine space" );
      return result;
    }

    /// @param[in] y the coordinates in the saturated basis.
    /// @return the corresponding ambient integer point.
    /// @throws std::invalid_argument if the number of coordinates differs from the rank.
    Point recompose( const Coordinates& y ) const
    {
      if ( y.size() != dimension() )
        throw std::invalid_argument( "AffineLatticeBasis: wrong coordinate dimension" );
      return myOrigin + liftDisplacement( y );
    }

    /// Projects a batch of points into fixed-dimension integer coordinates.
    /// The output is replaced only after all points have been validated.
    /// @tparam ProjectedPoint the output point type, with the same coordinate
    /// type as Point and dimension equal to the lattice rank.
    /// @param[out] result the projected points in input order.
    /// @param[in] input the points to project.
    /// @throws std::invalid_argument if the dimensions differ or a point
    /// lies outside the affine space.
    template <typename ProjectedPoint>
    void projectPoints( std::vector<ProjectedPoint>& result, const Points& input ) const
    {
      static_assert( std::is_same<typename ProjectedPoint::Coordinate, Integer>::value,
                     "Use the same coordinate type for the basis and projected points" );
      if ( ProjectedPoint::dimension != dimension() )
        throw std::invalid_argument( "AffineLatticeBasis: wrong projection dimension" );
      std::vector<ProjectedPoint> projected( input.size() );
      for ( std::size_t k = 0; k < input.size(); ++k )
        {
          const auto y = coordinates( input[k] );
          for ( std::size_t i = 0; i < y.size(); ++i )
            projected[k][i] = y[i];
        }
      result.swap( projected );
    }

  private:
    /// Builds both maps from a range of independent ambient directions.
    void initialize( const Points& directions )
    {
      const auto rank = directions.size();
      if ( rank == 0 ) return;

      // Put the directions in columns so row operations act on ambient points.
      using Matrix = std::vector<Coordinates>;
      constexpr auto ambient = Point::dimension;
      Matrix reduced( ambient, Coordinates( rank ) );
      for ( std::size_t j = 0; j < rank; ++j )
        for ( std::size_t i = 0; i < ambient; ++i )
          reduced[i][j] = directions[j][i];
      Matrix transform;
      if ( functions::computeUnimodularRowEchelonForm( reduced, transform ) != rank )
        throw std::invalid_argument( "AffineLatticeBasis: dependent directions" );

      myCoordinateRows.resize( rank );
      for ( std::size_t i = 0; i < rank; ++i )
        for ( std::size_t j = 0; j < ambient; ++j )
          myCoordinateRows[i][j] = transform[i][j];

      // E * U = H, where H is upper triangular with unit diagonal because
      // U is unimodular and the echelon reduction makes pivots positive.
      // Solving H * B = E[:, 0:rank] gives the first columns of U inverse.
      Matrix operations;
      functions::computeUnimodularRowEchelonForm( transform, operations );
      myDirections.resize( rank );
      for ( std::size_t j = 0; j < rank; ++j )
        for ( std::size_t i = ambient; i-- > 0; )
          {
            Integer value = operations[i][j];
            for ( std::size_t k = i + 1; k < ambient; ++k )
              value -= transform[i][k] * myDirections[j][k];
            myDirections[j][i] = value;
          }
    }

    Coordinates applyCoordinateRows( const Point& displacement ) const
    {
      Coordinates y( dimension(), Integer( 0 ) );
      for ( std::size_t i = 0; i < dimension(); ++i )
        for ( std::size_t j = 0; j < Point::dimension; ++j )
          y[i] += myCoordinateRows[i][j] * displacement[j];
      return y;
    }

    Point liftDisplacement( const Coordinates& y ) const
    {
      Point result = Point::zero;
      for ( std::size_t i = 0; i < dimension(); ++i )
        for ( std::size_t j = 0; j < Point::dimension; ++j )
          result[j] += myDirections[i][j] * y[i];
      return result;
    }

    Point myOrigin;
    Points myDirections;
    Points myCoordinateRows;
  };
  /// Deduces the ambient point type from the input points.
  template <typename Point>
  AffineLatticeBasis( const std::vector<Point>& ) -> AffineLatticeBasis<Point>;
} // namespace DGtal
