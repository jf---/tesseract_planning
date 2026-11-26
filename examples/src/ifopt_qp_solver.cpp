/**
 * @file ifopt_qp_solver.cpp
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
#include <tesseract/examples/ifopt_qp_solver.h>

#include <stdexcept>

#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_osqp_solver_profile.h>
#ifdef TRAJOPT_SQP_HAS_PIQP
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_piqp_solver_profile.h>
#endif

namespace tesseract::examples
{
std::string toString(IfoptQPSolver qp_solver)
{
  switch (qp_solver)
  {
    case IfoptQPSolver::kOSQP:
      return "OSQP";
    case IfoptQPSolver::kPIQP:
      return "PIQP";
    case IfoptQPSolver::kPIQPActiveSet:
      return "PIQP_ACTIVE_SET";
  }
  return "UNKNOWN";
}

std::shared_ptr<tesseract::motion_planners::TrajOptIfoptSolverProfile> createIfoptSolverProfile(IfoptQPSolver qp_solver)
{
  if (qp_solver == IfoptQPSolver::kOSQP)
    return std::make_shared<tesseract::motion_planners::TrajOptIfoptOSQPSolverProfile>();

#ifdef TRAJOPT_SQP_HAS_PIQP
  auto profile = std::make_shared<tesseract::motion_planners::TrajOptIfoptPIQPSolverProfile>();
  profile->active_set_prediction = (qp_solver == IfoptQPSolver::kPIQPActiveSet);
  return profile;
#else
  throw std::runtime_error("createIfoptSolverProfile: trajopt_sqp was built without PIQP");
#endif
}
}  // namespace tesseract::examples
