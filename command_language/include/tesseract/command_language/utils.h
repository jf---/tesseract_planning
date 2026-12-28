/**
 * @file utils/utils.h
 * @brief General utilities and all inclusive utility header
 *
 * @author Levi Armstrong
 * @date June 15, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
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
#ifndef TESSERACT_COMMAND_LANGUAGE_UTILS_UTILS_H
#define TESSERACT_COMMAND_LANGUAGE_UTILS_UTILS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <limits>
#include <string>
#include <vector>
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/fwd.h>
#include <tesseract/common/types.h>

namespace tesseract::command_language
{
class InstructionPoly;
class WaypointPoly;
class CompositeInstruction;

/**
 * @brief Convert instruction to a joint trajectory
 * @details See the composite overload for timing and Cartesian seed handling.
 * @param instruction The instruction to convert
 * @return A joint trajectory
 */
tesseract::common::JointTrajectory toJointTrajectory(const InstructionPoly& instruction);

/**
 * @brief Convert composite instruction to a joint trajectory
 * @details A child starting at zero uses elapsed time at entry as its origin. Other children inherit the enclosing
 * clock. After a child, its parent resumes its own clock. Joint waypoints and seeded Cartesian waypoints advance
 * one synthetic second. Cartesian waypoints without a seed are omitted.
 * @throws std::runtime_error for a negative, nonfinite or backwards state time. An identical pose resuming a parent
 * clock can absorb one representable step of roundoff from adding a restarted child's duration.
 * @param composite_instructions The composite instruction to convert
 * @return A joint trajectory
 */
tesseract::common::JointTrajectory toJointTrajectory(const CompositeInstruction& composite_instructions);

/**
 * @brief Gets joint position from waypoints that contain that information.
 *
 * Throws if waypoint does not directly contain that information
 * @param waypoint The waypoint to try and extract the joint position from
 * @return The joint values
 */
const Eigen::VectorXd& getJointPosition(const WaypointPoly& waypoint);

/**
 * @brief This prevent implicit cast to WaypointPoly
 * @details Since we are returning by reference if the type passed is converted
 * to a WaypointPoly then the object return is referencing a temporary value.
 */
template <class T>
const Eigen::VectorXd& getJointPosition(const T&) = delete;

/**
 * @brief Gets joint IDs from waypoints that contain that information.
 *
 * Throws if waypoint does not directly contain that information
 *
 * @param waypoint The waypoint to try and extract the joint IDs from
 * @return The joint IDs
 */
const std::vector<tesseract::common::JointId>& getJointIds(const WaypointPoly& waypoint);

/**
 * @brief This prevent implicit cast to WaypointPoly
 * @details Since we are returning by reference if the type passed is converted
 * to a WaypointPoly then the object return is referencing a temporary value.
 */
template <class T>
const std::vector<tesseract::common::JointId>& getJointIds(const T&) = delete;

/**
 * @brief Get the joint positions ordered by the provided joint ids
 *
 * Throws if waypoint does not directly contain that information
 *
 * Also this is an expensive call so the motion planners do not leverage this and they expect the order through out
 * the program all match.
 *
 * @param joint_ids The joint ids defining the order desired
 * @param waypoint The waypoint to
 * @return The joint values ordered by the provided joint_ids
 */
Eigen::VectorXd getJointPosition(const std::vector<tesseract::common::JointId>& joint_ids,
                                 const WaypointPoly& waypoint);

/**
 * @brief Format the waypoints joint ordered by the provided joint ids
 *
 * Throws if waypoint does not directly contain that information
 *
 * Also this is an expensive call so the motion planners do not leverage this and they expect the order through out
 * the program all match.
 *
 * @param joint_ids The joint ids defining the order desired
 * @param waypoint The waypoint to format
 * @return True if formatting was required, otherwise false.
 */
bool formatJointPosition(const std::vector<tesseract::common::JointId>& joint_ids, WaypointPoly& waypoint);

/**
 * @brief This prevent implicit cast to WaypointPoly
 * @details Since we are returning by reference if the type passed is converted
 * to a WaypointPoly then the object return is referencing a temporary value.
 */
template <class T>
bool formatJointPosition(const std::vector<tesseract::common::JointId>&, T&) = delete;

/**
 * @brief Check the waypoints joint order against the provided joint ids
 *
 * Throws if waypoint does not directly contain that information
 *
 * Also this is an expensive call so the motion planners do not leverage this and they expect the order through out
 * the program all match.
 *
 * @param joint_ids The joint ids defining the order desired
 * @param waypoint The waypoint to check format
 * @return True if waypoint format is correct, otherwise false.
 */
bool checkJointPositionFormat(const std::vector<tesseract::common::JointId>& joint_ids, const WaypointPoly& waypoint);

/**
 * @brief Set the joint position for waypoints that contain that information
 * @param waypoint Waypoint to set
 * @param position Joint position
 * @return true if successful (if the waypoint is a supported type)
 */
bool setJointPosition(WaypointPoly& waypoint, const Eigen::Ref<const Eigen::VectorXd>& position);

/**
 * @brief This prevent implicit cast to WaypointPoly
 * @details Since we are returning by reference if the type passed is converted
 * to a WaypointPoly then the object return is referencing a temporary value.
 */
template <class T>
bool setJointPosition(T& waypoint, const Eigen::Ref<const Eigen::VectorXd>&) = delete;

/**
 * @brief Checks if a waypoint is
 * @param wp Waypoint to be checked. Only checks if a JointPosition or State waypoint (otherwise returns true)
 * @param limits Matrix2d of limits with first column being lower limits and second column being upper limits
 * @return True if the waypoit falls within the joint limits
 */
bool isWithinJointLimits(const WaypointPoly& wp, const Eigen::Ref<const Eigen::MatrixX2d>& limits);

/**
 * @brief This prevent implicit cast to WaypointPoly
 * @details Since we are returning by reference if the type passed is converted
 * to a WaypointPoly then the object return is referencing a temporary value.
 */
template <class T>
bool isWithinJointLimits(const T&, const Eigen::Ref<const Eigen::MatrixX2d>&) = delete;

/**
 * @brief Clamps a waypoint to be within joint limits
 * @param wp Waypoint to be adjusted. Does nothing if not a JointPosition or State waypoint
 * @param limits Matrix2d of limits with first column being lower limits and second column being upper limits
 * @param max_deviation. Max deviation that will be clamped
 * @return True if successful or if the waypoint doesn't contain that information.
 */
#ifndef SWIG
bool clampToJointLimits(WaypointPoly& wp,
                        const Eigen::Ref<const Eigen::MatrixX2d>& limits,
                        double max_deviation = (std::numeric_limits<double>::max)());

/**
 * @brief This prevent implicit cast to WaypointPoly
 * @details Since we are returning by reference if the type passed is converted
 * to a WaypointPoly then the object return is referencing a temporary value.
 */
template <class T>
bool clampToJointLimits(T&,
                        const Eigen::Ref<const Eigen::MatrixX2d>&,
                        double max_deviation = (std::numeric_limits<double>::max)()) = delete;

#endif

/**
 * @brief Clamps a waypoint to be within joint limits
 * @param wp Waypoint to be adjusted. Does nothing if not a JointPosition or State waypoint
 * @param limits Matrix2d of limits with first column being lower limits and second column being upper limits
 * @param max_deviation. Max deviation that will be clamped
 * @return True if successful or if the waypoint doesn't contain that information.
 */
bool clampToJointLimits(WaypointPoly& wp,
                        const Eigen::Ref<const Eigen::MatrixX2d>& limits,
                        const Eigen::Ref<const Eigen::VectorXd>& max_deviation);

/**
 * @brief This prevent implicit cast to WaypointPoly
 * @details Since we are returning by reference if the type passed is converted
 * to a WaypointPoly then the object return is referencing a temporary value.
 */
template <class T>
bool clampToJointLimits(WaypointPoly&,
                        const Eigen::Ref<const Eigen::MatrixX2d>&,
                        const Eigen::Ref<const Eigen::VectorXd>&) = delete;

/**
 * @brief Write move positions in the first move's joint order. All-empty names retain positional order.
 * @throws std::runtime_error before opening the file if moves or joint data are missing, names are
 * ambiguous or inconsistent, or position counts differ from the header.
 * @param composite_instructions The CompositeInstruction to extract data from
 * @param file_path The location to save the file
 * @param separator The separator to use
 * @return true on success, false on file open, write or close failure
 */
bool toDelimitedFile(const CompositeInstruction& composite_instructions,
                     const std::string& file_path,
                     char separator = ',');

/**
 * @brief This loops over the instructions validates the structure
 *
 * Every plan instruction in /p composite_instruction should have a cooresponding CompositeInstruction
 *
 * @param composite_instructions
 * @param composite_seed
 * @return
 */
bool validateSeedStructure(const CompositeInstruction& composite_instructions,
                           const CompositeInstruction& composite_seed);

/**
 * @brief Normalize nested state times in place, preserving each enclosing clock.
 * @details A backwards local time starts a new segment in this explicit normalization operation.
 * All move waypoints must be states. Validate them before updating any times.
 * @param composite_instructions The composite instruction to modify
 */
void makeTimeMonotonicallyIncreasing(CompositeInstruction& composite_instructions);

}  // namespace tesseract::command_language

#endif  // TESSERACT_COMMAND_LANGUAGE_COMMAND_LANGUAGE_UTILS_H
