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
 * @file DigitalSetByIntervals.h
 * @brief A digital set with axis-aligned runs of consecutive integer points.
 * @author Jacques-Olivier Lachaud (\c jacques-olivier.lachaud@univ-savoie.fr )
 * Laboratory of Mathematics (CNRS, UMR 5807), University of Savoie, France
 *
 * @date 2026/12/01
 *
 * Header file for type DigitalSetByIntervals.
 */

#pragma once

#include "DGtal/kernel/LatticeSetByIntervals.h"
#include "DGtal/kernel/sets/DigitalSetByAssociativeContainer.h"

namespace DGtal
{
  /**
   * A model of concepts::CDigitalSet using axis-aligned runs of consecutive integer points.
   * @tparam TDomain the embedding domain (a model of concepts::CDomain).
   */
  template <typename TDomain>
  using DigitalSetByIntervals = DigitalSetByAssociativeContainer<
    TDomain, LatticeSetByIntervals<typename TDomain::Space>>;
}
