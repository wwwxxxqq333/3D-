// Copyright 2026 manda
#ifndef WAYPOINT_ACTION_PUBLISHER__NEAR_RESULT_SAFETY_HPP_
#define WAYPOINT_ACTION_PUBLISHER__NEAR_RESULT_SAFETY_HPP_
#include "waypoint_action_publisher/near_branch.hpp"

namespace waypoint_nav
{
// Status and business code are independent. CANCELED always wins, including
// the cancellation race where the result payload still contains SUCCESS.
inline NearLegOutcome classifyExecuteLegResult(
  bool succeeded, bool aborted, bool canceled, bool has_result,
  uint8_t code, uint8_t no_candidate_code)
{
  if (canceled) {return NearLegOutcome::CANCELED;}
  if (!has_result) {return NearLegOutcome::FAILED;}
  const auto business = classifyExecuteLegCode(code);
  if (business == NearLegOutcome::CANCELED) {return business;}
  if (succeeded && business == NearLegOutcome::SUCCESS) {
    return NearLegOutcome::SUCCESS;
  }
  // This result is emitted before the first motion action; actual fallback
  // still requires fresh stop/mode/owner/localization confirmation.
  if (aborted && code == no_candidate_code) {return NearLegOutcome::REJECTED;}
  return NearLegOutcome::FAILED;
}

inline bool mayRecoverCrabToleranceFailure(
  NearLegOutcome outcome, uint8_t result_code, uint8_t failure_source,
  uint8_t cause_code, uint8_t final_tolerance_code, uint8_t crab_source_code,
  uint8_t no_progress_code, bool safe_handoff_ready, bool final_xy_accepted)
{
  if (outcome != NearLegOutcome::FAILED || !safe_handoff_ready) {
    return false;
  }
  if (result_code == final_tolerance_code) {
    return true;
  }
  return failure_source == crab_source_code &&
         cause_code == no_progress_code && final_xy_accepted;
}
}  // namespace waypoint_nav
#endif  // WAYPOINT_ACTION_PUBLISHER__NEAR_RESULT_SAFETY_HPP_
