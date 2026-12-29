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
#include <limits>
#include <optional>
#include "DGtal/kernel/CSpace.h"
#include "DGtal/kernel/IntegralIntervals.h"
#include "DGtal/kernel/LatticeSetByIntervals.h"

//////////////////////////////////////////////////////////////////////////////

namespace DGtal
{
  template <typename TSpace> class BoundedLatticePolytope;

  /////////////////////////////////////////////////////////////////////////////
  // template class BoundedLatticePolytopeCounter
  /**
     Description of template class 'BoundedLatticePolytopeCounter' <p>
     \brief Aim: Useful to compute quickly the lattice points within a
     polytope, i.e. a convex polyhedron.

     It is a model of boost::CopyConstructible,
     boost::DefaultConstructible, boost::Assignable.

     @tparam TSpace an arbitrary model of CSpace.
     @tparam TPolytope the polytope type. Its first `2 * dimension`
     constraints are the positive and negative axial bounds, in that order.
     They have unit normals for BoundedLatticePolytope and normals scaled
     by the common denominator for BoundedRationalPolytope.
   */
  template < typename TSpace, typename TPolytope = BoundedLatticePolytope<TSpace> >
  class BoundedLatticePolytopeCounter
  {
    BOOST_CONCEPT_ASSERT(( concepts::CSpace< TSpace > ));
  public:
    typedef BoundedLatticePolytopeCounter<TSpace, TPolytope> Self;
    typedef TSpace                                 Space;
    typedef TPolytope                                      Polytope;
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
    /// @throws std::overflow_error if the exclusive endpoint is unrepresentable.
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
    /// @throws std::overflow_error if the exclusive endpoint is unrepresentable.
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

    /// Counts lattice points in the intersection with the closed query box.
    /// @param lo,hi the inclusive bounds of the query box.
    /// @return the number of admissible points, or zero for an empty intersection.
    /// @throws std::overflow_error if the count does not fit in std::size_t.
    std::size_t countWithin( Point lo, Point hi ) const;

    /// Counts at most @a limit points along lines parallel to @a a.
    /// @param a the scan axis.
    /// @param limit the maximum count to return.
    /// @return the smaller of the exact count and @a limit.
    std::size_t countUpToAlongAxis( Dimension a, std::size_t limit ) const;

    /// Counts boundary lattice points along lines parallel to @a a.
    /// @param a the scan axis.
    /// @return the number of points satisfying all weak inequalities and
    /// at least one equality.
    /// @throws std::overflow_error if the count does not fit in std::size_t.
    std::size_t countBoundaryAlongAxis( Dimension a ) const;

    /// Appends boundary lattice points along lines parallel to @a a.
    /// @param[out] pts the destination point range.
    /// @param a the scan axis.
    void getBoundaryPointsAlongAxis( PointRange& pts, Dimension a ) const;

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

    /// @param a the packing axis in `[0, dimension)`.
    /// @return the lattice points packed directly into one interval per line.
    /// @throws std::invalid_argument if @a a is out of range.
    DGtal::LatticeSetByIntervals<Space> getLatticeSetAlongAxis( Dimension a ) const;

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
    /// Selects the treatment of strict constraints during a scan.
    enum class SectionMode { Membership, Interior, Closure };

    /// Clips a closed box against the axial constraints.
    /// @tparam Mode how to interpret the strictness flags.
    /// @param[in,out] lo,hi the inclusive box bounds.
    /// @return whether the clipped box contains a lattice point.
    template <SectionMode Mode>
    bool clipBox( Point& lo, Point& hi ) const;

    /// Intersects a line and its closed coordinate range with the half-spaces.
    /// @tparam Mode how to interpret the strictness flags.
    /// @param p the transverse coordinates.
    /// @param a the scan axis.
    /// @param lo,hi the inclusive axial bounds.
    /// @param first the first constraint to test. Earlier constraints must
    /// already hold on the entire candidate section.
    /// @return the inclusive interval, or std::nullopt for an empty section.
    template <SectionMode Mode>
    std::optional<Interval> section( Point p, Dimension a, const Integer& lo,
                                     const Integer& hi, std::size_t first ) const;

    /// Selects the longest axis of a nonempty closed box.
    /// @param lo,hi the inclusive box bounds.
    /// @return the first axis attaining the maximum extent.
    static Dimension longestAxis( const Point& lo, const Point& hi );

    /// Visits the nonempty sections of a box after clipping the axial bounds.
    /// @tparam Mode how to interpret the strictness flags.
    /// @param a the scan axis.
    /// @param lo,hi the inclusive scan box bounds.
    /// @param visit receives the line point and its inclusive interval.
    /// Return false from the visitor to end the traversal.
    template <SectionMode Mode, typename Visitor>
    void visitSections( Dimension a, Point lo, Point hi, Visitor visit ) const;

    /// Counts sections in a box, optionally stopping at a count threshold.
    /// @tparam Mode how to interpret the strictness flags.
    /// @param a the scan axis.
    /// @param lo,hi the inclusive scan box bounds.
    /// @param limit the stopping threshold, if any.
    /// @return the count, capped at @a limit when supplied.
    template <SectionMode Mode>
    std::size_t countSections( Dimension a, Point lo, Point hi,
                               std::optional<std::size_t> limit = {} ) const;

    /// Visits the two possible pieces of the boundary on each line.
    /// @param a the scan axis.
    /// @param visit receives the line point and an inclusive interval.
    template <typename Visitor>
    void visitBoundarySections( Dimension a, Visitor visit ) const;

    /// Appends all points from an inclusive section.
    /// @param[out] pts the destination point range.
    /// @param p the transverse coordinates.
    /// @param a the scan axis.
    /// @param interval the inclusive coordinate range along @a a.
    static void appendSection( PointRange& pts, Point p, Dimension a,
                               const Interval& interval );

  public:
    // --------------------------- protected data -----------------------------------
    /// The associated polytope.
    const Polytope* myPolytope = nullptr;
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

// The polytope's inline counting methods also include this header.
#if !defined BoundedLatticePolytope_h
#include "DGtal/geometry/volumes/BoundedLatticePolytope.h"
#endif
