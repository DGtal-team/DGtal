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
 * @file DigitalSetByUnorderedBlock.h
 * @brief A digital set with hashed blocks with 64-bit occupancy masks.
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5807), University of Savoie, France
 *
 * @date 2026/12/01
 *
 * Header file for type DigitalSetByUnorderedBlock.
 */

#pragma once

#include <cstdint>
#include "DGtal/kernel/UnorderedSetByBlock.h"
#include "DGtal/kernel/sets/DigitalSetByAssociativeContainer.h"

namespace DGtal
{
  /**
   * A model of concepts::CDigitalSet using hashed blocks with 64-bit occupancy masks.
   * @tparam TDomain the embedding domain (a model of concepts::CDomain).
   */
  template <typename TDomain>
  using DigitalSetByUnorderedBlock = DigitalSetByAssociativeContainer<
    TDomain, UnorderedSetByBlock<typename TDomain::Point,
      Splitter<typename TDomain::Point, std::uint64_t>>>;
}
