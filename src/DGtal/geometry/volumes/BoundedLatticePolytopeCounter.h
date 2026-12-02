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
 * @file BoundedLatticePolytopeCounter.h
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5127), University of Savoie, France
 *
 * @date 2022/06/17
 *
 * Header file for module BoundedLatticePolytopeCounter.cpp
 *
 * This file is part of the DGtal library.
 */

#if defined(BoundedLatticePolytopeCounter_RECURSES)
#error Recursive header files inclusion detected in BoundedLatticePolytopeCounter.h
#else // defined(BoundedLatticePolytopeCounter_RECURSES)
/** Prevents recursive inclusion of headers. */
#define BoundedLatticePolytopeCounter_RECURSES


#if !defined BoundedLatticePolytopeCounter_h
/** Prevents repeated inclusion of headers. */
#define BoundedLatticePolytopeCounter_h

//////////////////////////////////////////////////////////////////////////////
// Inclusions
#include <cstddef>
#include <iostream>
#include <map>
#include "DGtal/kernel/IntegralIntervals.h"
#include "DGtal/geometry/volumes/BoundedLatticePolytope.h"
//////////////////////////////////////////////////////////////////////////////

namespace DGtal
{

  /////////////////////////////////////////////////////////////////////////////
  // template class BoundedLatticePolytopeCounter
  /**
     Description of template class 'BoundedLatticePolytopeCounter' <p>
     \brief Aim: Useful to compute quickly the lattice points within a
     polytope, i.e. a convex polyhedron.

     It is a model of boost::CopyConstructible,
     boost::DefaultConstructible, boost::Assignable.

     @tparam TSpace an arbitrary model of CSpace.
   */
  template < typename TSpace >
  class BoundedLatticePolytopeCounter
  {
    BOOST_CONCEPT_ASSERT(( concepts::CSpace< TSpace > ));
  public:
    typedef BoundedLatticePolytopeCounter<TSpace>  Self;
    typedef TSpace                                 Space;
    typedef BoundedLatticePolytope<TSpace>         Polytope;
    using Integer          = typename Polytope::Integer;
    using Point            = typename Polytope::Point;
    using Vector           = typename Polytope::Vector;
    using InequalityMatrix = typename Polytope::InequalityMatrix;
    using InequalityVector = typename Polytope::InequalityVector;
    using Domain           = typename Polytope::Domain;
    using HalfSpace        = typename Polytope::HalfSpace;
    using BigInteger       = typename Polytope::BigInteger;
    using Intervals        = IntegralIntervals< Integer >;
    using Interval         = typename Intervals::Interval;
    using PointRange       = std::vector< Point >;
    static const Dimension dimension = Space::dimension;

    /// Internal type used to represent a convex lattice point set.
    using LatticeSetByInterval  = std::map< Point, Interval >;

    /// Internal type used to represent any lattice point set.
    using LatticeSetByIntervals = std::map< Point, Intervals >;

    /// Default constructor
    BoundedLatticePolytopeCounter() = default;

    /// Constructor from valid polytope
    /// @param P any polytope
    BoundedLatticePolytopeCounter( const Polytope& P );

    /// Initialization from polytope pointer (nullptr if you want to
    /// create an invalid polytope).
    /// @param ptrP any pointer on a polytope or nullptr.
    void init( const Polytope* ptrP );

    /// Computes the intersection of the lattice points of the
    /// infinite line going through point \a p along axis \a a and the
    /// current polytope, returned as an interval `[b,e)`, where `b`is
    /// the \a a-th coordinate of the first lattice point in common,
    /// while `e` is the \a a-th coordinate after the last lattice
    /// point in common.
    ///
    /// @param p any point with the current domain
    /// @param a any axis between 0 (included) and `dimension` (excluded).
    ///
    /// @return the interval `[b,e)` of intersection, which is such
    /// that `b==e` when there is no intersection.
    Interval intersectionIntervalAlongAxis( Point p, Dimension a ) const;

    /// Computes the intersection of the lattice points of the
    /// infinite line going through point \a p along axis \a a and the
    /// interior of the current polytope, returned as an interval
    /// `[b,e)`, where `b`is the \a a-th coordinate of the first
    /// lattice point in common, while `e` is the \a a-th coordinate
    /// after the last lattice point in common.
    ///
    /// @param p any point with the current domain
    /// @param a any axis between 0 (included) and `dimension` (excluded).
    ///
    /// @return the interval `[b,e)` of intersection, which is such
    /// that `b==e` when there is no intersection.
    Interval interiorIntersectionIntervalAlongAxis( Point p, Dimension a ) const;

    /// @param a any axis with 0 <= a < d, where d is the dimension of the space.
    /// @return the number of lattice point inside the current polytope.
    ///
    /// @note The result does not depend on parameter \a a, but the
    /// speed of computations depend on this choixe. The best choice
    /// is the one that minimizes the projected area of the polytope
    /// along this axis.
    /// @see longestAxis
    /// @throws std::overflow_error if the count does not fit in std::size_t.
    std::size_t countAlongAxis( Dimension a ) const;

    /// @param a any axis with 0 <= a < d, where d is the dimension of the space.
    /// @return the number of lattice point strictly inside the current polytope.
    ///
    /// @note The result does not depend on parameter \a a, but the
    /// speed of computation depends on this choice. The best choice
    /// is the one that minimizes the projected area of the polytope
    /// along this axis.
    /// @see longestAxis
    /// @throws std::overflow_error if the count does not fit in std::size_t.
    std::size_t countInteriorAlongAxis( Dimension a ) const;

    /// @param[out] pts the range of lattice points that are inside this polytope.
    /// @param a any axis with 0 <= a < d, where d is the dimension of the space.
    ///
    /// @note The result does not depend on parameter \a a, but the
    /// speed of computation depends on this choice. The best choice
    /// is the one that minimizes the projected area of the polytope
    /// along this axis.
    /// @see longestAxis
    void getPointsAlongAxis( PointRange& pts, Dimension a ) const;

    /// @param[out] pts the range of lattice points that are interior
    /// to this polytope (i.e. strictly inside).
    ///
    /// @param[in] a any axis with 0 <= a < d, where d is the
    /// dimension of the space.
    ///
    /// @note The result does not depend on parameter \a a, but the
    /// speed of computation depends on this choice. The best choice
    /// is the one that minimizes the projected area of the polytope
    /// along this axis.
    /// @see longestAxis
    void getInteriorPointsAlongAxis( PointRange& pts, Dimension a ) const;

    /// @param a any axis with 0 <= a < d, where d is the dimension of the space.
    ///
    /// @return the set of lattice points within the current polytope,
    /// represented as intervals along the given rows specified by the
    /// axis.
    LatticeSetByInterval getLatticeSet( Dimension a ) const;

    /// @param a any axis with 0 <= a < d, where d is the dimension of the space.
    ///
    /// @return the set of cells (as points with Khalimsky
    /// coordinates) whose closure touched the current polytope,
    /// represented as intervals along the given rows specified by the
    /// axis.
    ///
    /// @note The given polytope should have been built from a set of
    /// points dilated by the unit cube in order to get exactly the
    /// Star of the initial polytope.
    LatticeSetByInterval getLatticeCells( Dimension a ) const;

    /// @return the most elongated axis of the bounding box of the
    /// current polytope.
    Dimension longestAxis() const;

    /// @return the lower point of the tight bounding box of the current polytope.
    Point lowerBound() const { return myLower; }
    /// @return the upper point of the tight bounding box of the current polytope.
    Point upperBound() const { return myUpper; }


  private:
    /// Computes the lattice section of a line within the closed axial range
    /// `[lo, hi]`.
    /// @tparam Strict if true, treats every half-space as strict. Otherwise,
    /// respects the strictness flag of each half-space.
    /// @param p a point specifying the transverse coordinates of the line.
    /// @param axis the direction of the line, in `[0, dimension)`.
    /// @param lo the inclusive lower coordinate along @a axis.
    /// @param hi the inclusive upper coordinate along @a axis.
    /// @param first the index of the first half-space to test.
    /// @pre The counter is associated with a polytope, and @a lo and @a hi
    /// bound a nonempty interval within the stored box on @a axis.
    /// @pre Every half-space preceding @a first already holds on the
    /// candidate section, with the strictness selected by @a Strict.
    /// @pre The exclusive upper bound `hi + 1` is representable in Integer.
    /// @return the half-open interval of admissible coordinates, or `[0, 0)`
    /// if the section is empty.
    template <bool Strict>
    Interval section( Point p, Dimension axis, const Integer& lo,
                      const Integer& hi, std::size_t first ) const;

    /// Counts lattice points by intersecting the polytope with lines
    /// parallel to @a axis.
    /// @tparam Strict if true, counts only interior points. Otherwise,
    /// counts points satisfying the polytope's original half-spaces.
    /// @param axis the direction of the lines, in `[0, dimension)`.
    /// @pre The counter is associated with a polytope whose first
    /// `2 * dimension` constraints are the positive and negative axial
    /// half-spaces, in that order for each coordinate.
    /// @return the total number of lattice points satisfying the constraints.
    /// @throws std::overflow_error if the count does not fit in std::size_t.
    /// @note The axial half-spaces restrict the scan box before the first
    /// line is visited. Only the remaining constraints are tested per line.
    template <bool Strict>
    std::size_t countSections( Dimension axis ) const;

  public:
    // --------------------------- protected data -----------------------------------
    /// The associated polytope.
    const Polytope* myPolytope;
    /// The lower point of the tight bounding box to the associated polytope.
    Point myLower;
    /// The upper point of the tight bounding box to the associated polytope.
    Point myUpper;
  };

} // namespace DGtal


///////////////////////////////////////////////////////////////////////////////
// Includes inline functions.
#include "BoundedLatticePolytopeCounter.ih"

//                                                                           //
///////////////////////////////////////////////////////////////////////////////

#endif // !defined BoundedLatticePolytopeCounter_h

#undef BoundedLatticePolytopeCounter_RECURSES
#endif // else defined(BoundedLatticePolytopeCounter_RECURSES)
