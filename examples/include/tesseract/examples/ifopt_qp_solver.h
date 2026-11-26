/**
 * @file ifopt_qp_solver.h
 * @brief The QP solver the TrajOpt Ifopt examples run with
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#ifndef TESSERACT_EXAMPLES_IFOPT_QP_SOLVER_H
#define TESSERACT_EXAMPLES_IFOPT_QP_SOLVER_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <cstdint>
#include <memory>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_profile.h>

namespace tesseract::examples
{
/** @brief The QP solver of a TrajOpt Ifopt example */
enum class IfoptQPSolver : std::uint8_t
{
  kOSQP,
  kPIQP,           ///< Requires trajopt_sqp built with PIQP
  kPIQPActiveSet,  ///< PIQP with active-set prediction; requires trajopt_sqp built with PIQP
};

/** @brief The solver's name, as used in benchmark output */
std::string toString(IfoptQPSolver qp_solver);

/**
 * @brief A solver profile for the given QP solver, without SQP parameters set
 * @throws std::runtime_error for a PIQP solver when trajopt_sqp was built without PIQP
 */
std::shared_ptr<tesseract::motion_planners::TrajOptIfoptSolverProfile>
createIfoptSolverProfile(IfoptQPSolver qp_solver);
}  // namespace tesseract::examples

#endif  // TESSERACT_EXAMPLES_IFOPT_QP_SOLVER_H
