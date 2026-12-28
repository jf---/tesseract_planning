/**
 * @file utils.cpp
 * @brief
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <cmath>
#include <fstream>
#include <optional>
#include <set>
#include <stdexcept>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/kinematic_limits.h>
#include <tesseract/common/joint_state.h>
#include <tesseract/common/logging.h>
#include <tesseract/command_language/poly/move_instruction_poly.h>
#include <tesseract/command_language/poly/cartesian_waypoint_poly.h>
#include <tesseract/command_language/poly/joint_waypoint_poly.h>
#include <tesseract/command_language/poly/state_waypoint_poly.h>
#include <tesseract/command_language/composite_instruction.h>
#include <tesseract/command_language/utils.h>

namespace tesseract::command_language
{
tesseract::common::JointTrajectory toJointTrajectory(const InstructionPoly& instruction)
{
  using namespace tesseract::command_language;
  if (instruction.isCompositeInstruction())
  {
    const auto& ci = instruction.as<CompositeInstruction>();
    return toJointTrajectory(ci);
  }

  throw std::runtime_error("toJointTrajectory: Unsupported Instruction Type!");
}

namespace
{
// A scope starts with its first state, even when that state lives in a descendant.
// Only a zero start can establish a new origin during trajectory conversion.
struct ProgramClock
{
  ProgramClock* parent;
  std::optional<double> origin;
  std::optional<double> previous;
  // Inherited scopes share the unrounded local time of their clock.
  ProgramClock* frame{ this };

  double start(double local, double elapsed)
  {
    if (!origin)
    {
      // A zero starts a separate clock only if the enclosing clock has already started.
      const bool inherit = parent != nullptr && (local != 0.0 || !parent->origin);
      const double inherited = parent == nullptr ? 0.0 : parent->start(local, elapsed);
      origin = local == 0.0 ? elapsed : inherited;
      if (inherit)
        frame = parent->frame;
    }
    return *origin;
  }
};

bool sameJointPose(const tesseract::common::JointState& previous, const WaypointPoly& waypoint)
{
  const auto& ids = previous.joint_ids;
  const auto& next_ids = getJointIds(waypoint);
  if (ids.empty() || previous.position.size() != static_cast<Eigen::Index>(ids.size()) ||
      getJointPosition(waypoint).size() != previous.position.size() ||
      !std::is_permutation(ids.begin(), ids.end(), next_ids.begin(), next_ids.end()))
    return false;

  std::set<std::string> names;
  for (const auto& id : ids)
    if (id.name().empty() || !names.insert(id.name()).second)
      return false;

  return previous.position == getJointPosition(ids, waypoint);
}

// Return the origin of the final state's clock so its enclosing program can
// distinguish addition roundoff from a backwards step on one inherited clock.
std::optional<double> appendJointTrajectory(const CompositeInstruction& program,
                                            tesseract::common::JointTrajectory& trajectory,
                                            ProgramClock& clock,
                                            bool normalize_resets)
{
  std::optional<double> last_origin;
  bool resumed = false;
  for (const auto& instruction : program)
  {
    if (instruction.isCompositeInstruction())
    {
      const auto before = trajectory.size();
      ProgramClock child{ &clock, {}, {} };
      const auto origin =
          appendJointTrajectory(instruction.as<CompositeInstruction>(), trajectory, child, normalize_resets);
      if (trajectory.size() != before)
      {
        last_origin = origin;
        resumed = true;
      }
    }
    else if (instruction.isMoveInstruction())
    {
      const auto& pi = instruction.as<MoveInstructionPoly>();
      const double elapsed = trajectory.empty() ? 0.0 : trajectory.back().time;
      if (pi.getWaypoint().isJointWaypoint())
      {
        const auto& jwp = pi.getWaypoint().as<JointWaypointPoly>();
        tesseract::common::JointState joint_state;
        joint_state.joint_ids = jwp.getJointIds();
        joint_state.position = jwp.getPosition();
        last_origin.reset();
        joint_state.time = elapsed + 1.0;
        trajectory.push_back(joint_state);
      }
      else if (pi.getWaypoint().isStateWaypoint())
      {
        const auto& swp = pi.getWaypoint().as<StateWaypointPoly>();

        tesseract::common::JointState joint_state;
        joint_state.joint_ids = swp.getJointIds();
        joint_state.position = swp.getPosition();
        joint_state.velocity = swp.getVelocity();
        joint_state.acceleration = swp.getAcceleration();

        const double time = swp.getTime();
        const double origin = clock.start(time, elapsed);
        joint_state.time = origin + time;
        if (time < 0.0 || !std::isfinite(joint_state.time))
          throw std::runtime_error("toJointTrajectory: Invalid waypoint time");

        const auto& previous_time = clock.frame->previous;
        const bool backwards = previous_time && time < *previous_time;
        if (joint_state.time < elapsed || backwards)
        {
          const auto& previous = trajectory.back();
          const bool restart = resumed && last_origin && *last_origin > origin && elapsed > *last_origin;
          const bool repeat = !resumed && last_origin && previous_time && time == *previous_time;
          if (!backwards && (restart || repeat) && std::nextafter(joint_state.time, elapsed) == elapsed &&
              sameJointPose(previous, pi.getWaypoint()))
          {
            joint_state.time = elapsed;
          }
          else if (normalize_resets)
          {
            // The explicit mutator also accepts unmarked local segments in a flat list.
            clock.frame = &clock;
            clock.origin = elapsed;
            joint_state.time = elapsed + time;
            if (!std::isfinite(joint_state.time))
              throw std::runtime_error("makeTimeMonotonicallyIncreasing: Elapsed time overflow");
          }
          else
            throw std::runtime_error("toJointTrajectory: Waypoint time moved backwards");
        }
        clock.frame->previous = time;
        last_origin = clock.origin;
        trajectory.push_back(joint_state);
      }
      else if (pi.getWaypoint().isCartesianWaypoint())
      {
        const auto& cwp = pi.getWaypoint().as<CartesianWaypointPoly>();
        if (!cwp.hasSeed())
          continue;
        tesseract::common::JointState joint_state = cwp.getSeed();
        last_origin.reset();
        joint_state.time = elapsed + 1.0;
        trajectory.push_back(joint_state);
      }
      else
        continue;
      resumed = false;
    }
  }
  return last_origin;
}
}  // namespace

tesseract::common::JointTrajectory toJointTrajectory(const CompositeInstruction& composite_instructions)
{
  tesseract::common::JointTrajectory trajectory;
  trajectory.reserve(static_cast<std::size_t>(composite_instructions.getMoveInstructionCount()));
  trajectory.uuid = composite_instructions.getUUID();
  trajectory.description = composite_instructions.getDescription();
  ProgramClock clock{ nullptr, {}, {} };
  appendJointTrajectory(composite_instructions, trajectory, clock, false);
  return trajectory;
}

const Eigen::VectorXd& getJointPosition(const WaypointPoly& waypoint)
{
  if (waypoint.isJointWaypoint())
    return waypoint.as<JointWaypointPoly>().getPosition();

  if (waypoint.isStateWaypoint())
    return waypoint.as<StateWaypointPoly>().getPosition();

  if (waypoint.isCartesianWaypoint())
  {
    const auto& cwp = waypoint.as<CartesianWaypointPoly>();
    if (cwp.hasSeed())
      return cwp.getSeed().position;

    throw std::runtime_error("CartesianWaypoint does not have a seed.");
  }

  throw std::runtime_error("Unsupported waypoint type.");
}

const std::vector<tesseract::common::JointId>& getJointIds(const WaypointPoly& waypoint)
{
  if (waypoint.isJointWaypoint())
    return waypoint.as<JointWaypointPoly>().getJointIds();

  if (waypoint.isStateWaypoint())
    return waypoint.as<StateWaypointPoly>().getJointIds();

  if (waypoint.isCartesianWaypoint())
  {
    const auto& cwp = waypoint.as<CartesianWaypointPoly>();
    if (cwp.hasSeed())
      return cwp.getSeed().joint_ids;

    throw std::runtime_error("CartesianWaypoint does not have a seed.");
  }

  throw std::runtime_error("Unsupported waypoint type.");
}

Eigen::VectorXd getJointPosition(const std::vector<tesseract::common::JointId>& joint_ids, const WaypointPoly& waypoint)
{
  Eigen::VectorXd jv;
  std::vector<tesseract::common::JointId> current_ids;
  if (waypoint.isJointWaypoint())
  {
    const auto& jwp = waypoint.as<JointWaypointPoly>();
    jv = jwp.getPosition();
    current_ids = jwp.getJointIds();
  }
  else if (waypoint.isStateWaypoint())
  {
    const auto& swp = waypoint.as<StateWaypointPoly>();
    jv = swp.getPosition();
    current_ids = swp.getJointIds();
  }
  else if (waypoint.isCartesianWaypoint())
  {
    const auto& cwp = waypoint.as<CartesianWaypointPoly>();
    if (!cwp.hasSeed())
      throw std::runtime_error("Cartesian waypoint does not have a seed.");

    jv = cwp.getSeed().position;
    current_ids = cwp.getSeed().joint_ids;
  }
  else
  {
    throw std::runtime_error("Unsupported waypoint type.");
  }

  if (jv.size() != static_cast<Eigen::Index>(current_ids.size()))
    throw std::runtime_error("Joint position count does not match joint IDs");
  if (current_ids.size() != joint_ids.size())
    throw std::runtime_error("Joint ID sizes do not match!");

  if (joint_ids == current_ids)
    return jv;

  Eigen::VectorXd output = jv;
  for (std::size_t i = 0; i < joint_ids.size(); ++i)
  {
    if (joint_ids[i] == current_ids[i])
      continue;

    auto it = std::find(current_ids.begin(), current_ids.end(), joint_ids[i]);
    if (it == current_ids.end())
      throw std::runtime_error("Joint IDs do not match!");

    long idx = std::distance(current_ids.begin(), it);
    output(static_cast<long>(i)) = jv(idx);
  }

  return output;
}

namespace
{
/// @brief Build an index permutation such that out[i] = in[perm[i]] gives `in` reordered to `target_ids`.
/// Throws if sizes mismatch or a target id is absent from `current_ids`.
std::vector<std::size_t> buildJointPermutation(const std::vector<tesseract::common::JointId>& target_ids,
                                               const std::vector<tesseract::common::JointId>& current_ids)
{
  if (current_ids.size() != target_ids.size())
    throw std::runtime_error("Joint ID sizes do not match!");

  std::vector<std::size_t> perm(target_ids.size());
  for (std::size_t i = 0; i < target_ids.size(); ++i)
  {
    auto it = std::find(current_ids.begin(), current_ids.end(), target_ids[i]);
    if (it == current_ids.end())
      throw std::runtime_error("Joint IDs do not match!");
    perm[i] = static_cast<std::size_t>(std::distance(current_ids.begin(), it));
  }
  return perm;
}

/// @brief Apply `perm` to `vec` in-place. No-op when `vec` is empty.
/// Throws when `vec` is non-empty but its size does not match `perm`.
void applyJointPermutation(Eigen::VectorXd& vec, const std::vector<std::size_t>& perm)
{
  if (vec.size() == 0)
    return;
  if (static_cast<std::size_t>(vec.size()) != perm.size())
    throw std::runtime_error("Joint-correlated vector size does not match joint count!");

  Eigen::VectorXd out(vec.size());
  for (std::size_t i = 0; i < perm.size(); ++i)
    out(static_cast<Eigen::Index>(i)) = vec(static_cast<Eigen::Index>(perm[i]));
  vec = std::move(out);
}
}  // namespace

bool formatJointPosition(const std::vector<tesseract::common::JointId>& joint_ids, WaypointPoly& waypoint)
{
  if (waypoint.isJointWaypoint())
  {
    auto& jwp = waypoint.as<JointWaypointPoly>();
    const std::vector<tesseract::common::JointId>& current = jwp.getJointIds();
    if (current == joint_ids)
      return false;

    const std::vector<std::size_t> perm = buildJointPermutation(joint_ids, current);
    applyJointPermutation(jwp.getPosition(), perm);
    applyJointPermutation(jwp.getLowerTolerance(), perm);
    applyJointPermutation(jwp.getUpperTolerance(), perm);
    jwp.setJointIds(joint_ids);
    return true;
  }

  if (waypoint.isStateWaypoint())
  {
    auto& swp = waypoint.as<StateWaypointPoly>();
    const std::vector<tesseract::common::JointId>& current = swp.getJointIds();
    if (current == joint_ids)
      return false;

    const std::vector<std::size_t> perm = buildJointPermutation(joint_ids, current);
    applyJointPermutation(swp.getPosition(), perm);
    applyJointPermutation(swp.getVelocity(), perm);
    applyJointPermutation(swp.getAcceleration(), perm);
    applyJointPermutation(swp.getEffort(), perm);
    swp.setJointIds(joint_ids);
    return true;
  }

  if (waypoint.isCartesianWaypoint())
  {
    auto& cwp = waypoint.as<CartesianWaypointPoly>();
    if (!cwp.hasSeed())
      return false;

    auto& seed = cwp.getSeed();
    if (seed.joint_ids == joint_ids)
      return false;

    const std::vector<std::size_t> perm = buildJointPermutation(joint_ids, seed.joint_ids);
    applyJointPermutation(seed.position, perm);
    applyJointPermutation(seed.velocity, perm);
    applyJointPermutation(seed.acceleration, perm);
    applyJointPermutation(seed.effort, perm);
    seed.joint_ids = joint_ids;
    return true;
  }

  throw std::runtime_error("Unsupported waypoint type.");
}

bool checkJointPositionFormat(const std::vector<tesseract::common::JointId>& joint_ids, const WaypointPoly& waypoint)
{
  if (waypoint.isJointWaypoint())
    return (joint_ids == waypoint.as<JointWaypointPoly>().getJointIds());

  if (waypoint.isStateWaypoint())
    return (joint_ids == waypoint.as<StateWaypointPoly>().getJointIds());

  if (waypoint.isCartesianWaypoint())
  {
    const auto& cwp = waypoint.as<CartesianWaypointPoly>();
    if (cwp.hasSeed())
      return (joint_ids == waypoint.as<CartesianWaypointPoly>().getSeed().joint_ids);
  }

  throw std::runtime_error("Unsupported waypoint type.");
}

bool setJointPosition(WaypointPoly& waypoint, const Eigen::Ref<const Eigen::VectorXd>& position)
{
  if (waypoint.isJointWaypoint())
    waypoint.as<JointWaypointPoly>().setPosition(position);
  else if (waypoint.isStateWaypoint())
    waypoint.as<StateWaypointPoly>().setPosition(position);
  else if (waypoint.isCartesianWaypoint() && waypoint.as<CartesianWaypointPoly>().hasSeed())
    waypoint.as<CartesianWaypointPoly>().getSeed().position = position;
  else
    return false;

  return true;
}

bool isWithinJointLimits(const WaypointPoly& wp, const Eigen::Ref<const Eigen::MatrixX2d>& limits)
{
  if (wp.isJointWaypoint() || wp.isStateWaypoint())
  {
    const Eigen::VectorXd& cmd_pos = getJointPosition(wp);
    return tesseract::common::isWithinLimits<double>(cmd_pos, limits);
  }

  throw std::runtime_error("isWithinJointLimits, invalid waypoint type!");
}

bool clampToJointLimits(WaypointPoly& wp, const Eigen::Ref<const Eigen::MatrixX2d>& limits, double max_deviation)
{
  const Eigen::VectorXd deviation_vec = Eigen::VectorXd::Constant(limits.rows(), max_deviation);
  return clampToJointLimits(wp, limits, deviation_vec);
}

bool clampToJointLimits(WaypointPoly& wp,
                        const Eigen::Ref<const Eigen::MatrixX2d>& limits,
                        const Eigen::Ref<const Eigen::VectorXd>& max_deviation)
{
  if (wp.isJointWaypoint() || wp.isStateWaypoint())
  {
    Eigen::VectorXd cmd_pos = getJointPosition(wp);

    const Eigen::VectorXd max_rel_diff =
        Eigen::VectorXd::Constant(cmd_pos.size(), std::numeric_limits<double>::epsilon());
    if (!tesseract::common::satisfiesLimits<double>(cmd_pos, limits, max_deviation, max_rel_diff))
      return false;

    TESSERACT_LOG_DEBUG("Clamping Waypoint to joint limits");
    tesseract::common::enforceLimits<double>(cmd_pos, limits);
    return setJointPosition(wp, cmd_pos);
  }

  throw std::runtime_error("clampToJointLimits, invalid waypoint type!");
}

bool toDelimitedFile(const CompositeInstruction& composite_instructions, const std::string& file_path, char separator)
{
  const auto moves = composite_instructions.flatten(moveFilter);
  if (moves.empty())
    throw std::runtime_error("toDelimitedFile: no move instructions");

  const auto& joint_ids = getJointIds(moves.front().get().as<MoveInstructionPoly>().getWaypoint());
  if (joint_ids.empty())
    throw std::runtime_error("toDelimitedFile: no joint columns");

  std::set<std::string> names;
  for (const auto& id : joint_ids)
  {
    const auto& name = id.name();
    if (name.find(separator) != std::string::npos || name.find_first_of("\"\r\n") != std::string::npos)
      throw std::runtime_error("toDelimitedFile: joint name contains a delimiter, quote or line break");
    if (!name.empty() && !names.insert(name).second)
      throw std::runtime_error("toDelimitedFile: duplicate joint name");
  }
  if (!names.empty() && names.size() != joint_ids.size())
    throw std::runtime_error("toDelimitedFile: partially named joint columns");

  // Check every row before opening the file or indexing a reordered position vector.
  for (const auto& move : moves)
  {
    const auto& waypoint = move.get().as<MoveInstructionPoly>().getWaypoint();
    const auto& ids = getJointIds(waypoint);
    const auto& position = getJointPosition(waypoint);
    if (!position.allFinite())
      throw std::runtime_error("toDelimitedFile: nonfinite joint position");
    if (position.size() != static_cast<Eigen::Index>(joint_ids.size()))
      throw std::runtime_error("toDelimitedFile: position count does not match header");
    if (!std::is_permutation(joint_ids.begin(), joint_ids.end(), ids.begin(), ids.end()))
      throw std::runtime_error("toDelimitedFile: joint names do not match header");
  }

  std::ofstream myfile(file_path);
  if (!myfile)
    return false;

  for (std::size_t i = 0; i < joint_ids.size() - 1; ++i)
    myfile << joint_ids[i].name() << separator;

  myfile << joint_ids.back().name() << "\n";

  const Eigen::IOFormat eigen_format(Eigen::StreamPrecision, Eigen::DontAlignCols, "", std::string(1, separator));
  for (const auto& move : moves)
  {
    const auto& waypoint = move.get().as<MoveInstructionPoly>().getWaypoint();
    myfile << getJointPosition(joint_ids, waypoint).format(eigen_format) << "\n";
  }

  myfile.close();
  return myfile.good();
}

void makeTimeMonotonicallyIncreasing(CompositeInstruction& composite_instructions)
{
  const std::vector<std::reference_wrapper<InstructionPoly>> instructions = composite_instructions.flatten(moveFilter);
  std::vector<StateWaypointPoly*> states;
  states.reserve(instructions.size());
  for (const auto& instruction : instructions)
    states.push_back(&instruction.get().as<MoveInstructionPoly>().getWaypoint().as<StateWaypointPoly>());

  // Validate the entire sequence before changing any caller-owned time.
  tesseract::common::JointTrajectory trajectory;
  trajectory.reserve(states.size());
  ProgramClock clock{ nullptr, {}, {} };
  appendJointTrajectory(composite_instructions, trajectory, clock, true);
  for (std::size_t i = 0; i < states.size(); ++i)
    states[i]->setTime(trajectory.at(i).time);
}

}  // namespace tesseract::command_language
