/**
 * @file trajopt_ifopt_motion_planner_unit.cpp
 * @brief Unit tests for the TrajOpt Ifopt motion planner
 *
 * @author Jelle Feringa
 * @date December 11, 2026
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/motion_planners/trajopt_ifopt/trajopt_ifopt_motion_planner.h>
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_osqp_solver_profile.h>
#ifdef TRAJOPT_SQP_HAS_PIQP
#include <tesseract/motion_planners/trajopt_ifopt/profile/trajopt_ifopt_piqp_solver_profile.h>
#endif
#include <trajopt_sqp/trust_region_sqp_solver.h>

using namespace tesseract::motion_planners;

TEST(TesseractPlanningTrajOptIfoptMotionPlannerUnit, DefaultSolverProfile)  // NOLINT
{
  const auto profile = TrajOptIfoptMotionPlanner::createDefaultSolverProfile();
  ASSERT_NE(profile, nullptr);
#ifdef TRAJOPT_SQP_HAS_PIQP
  EXPECT_NE(std::dynamic_pointer_cast<const TrajOptIfoptPIQPSolverProfile>(profile), nullptr);
#else
  EXPECT_NE(std::dynamic_pointer_cast<const TrajOptIfoptOSQPSolverProfile>(profile), nullptr);
#endif
  EXPECT_NE(profile->create(false), nullptr);
}
