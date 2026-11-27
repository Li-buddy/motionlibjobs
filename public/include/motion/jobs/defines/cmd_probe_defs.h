#pragma once
/// @file
///
/// This header file contains defines relevant for probe types
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <string>
#include <cstring>

#include "cmd_probe_defs_celix.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
namespace core
{
namespace cmd
{
namespace probe
{

/// @brief Get a string from probe signal select
/// @param[in] index drive based probe signal select index
/// @return          drive based probe signal select index as string
inline const char* probeIndexToString(ProbeIndex index)
{
  switch (index)
  {
    case ProbeIndex::PROBE_UNDEFINE:      return "undefine";
    case ProbeIndex::PROBE_1:             return "probe1";
    case ProbeIndex::PROBE_2:             return "probe2";
  }
  return "";
}

/// @brief Get the probe index from a string
/// @param[in] indexStr  index of probe as string
/// @return              the probe index
inline ProbeIndex stringToProbeIndex(const char* indexStr)
{
  if (strcmp(indexStr, "probe1") == 0)
  {
    return ProbeIndex::PROBE_1;
  }
  if (strcmp(indexStr, "probe2") == 0)
  {
    return ProbeIndex::PROBE_2;
  }
  return ProbeIndex::PROBE_UNDEFINE;
}

/// @brief Get a string from probe measuring signal source
/// @param[in] signal probe measuring signal source
/// @return           probe measuring signal source as string
inline const char* measuringSignalSelToString(MeasuringSignalSel signal)
{
  switch (signal)
  {
    case MeasuringSignalSel::SIGNAL_UNDEFINED:            return "undefine";
    case MeasuringSignalSel::POS_FEEDBACK_VAL_ENCODER_1:  return "encoder1";
    case MeasuringSignalSel::POS_FEEDBACK_VAL_ENCODER_2:  return "encoder2";
    case MeasuringSignalSel::SYSTEM_FINE_TIME:            return "finetime";
  }
  return "";
}

/// @brief Get probe measuring signal from a string
/// @param[in]  measurSigSelStr probe measuring signal source as string
/// @return                     probe measuring signal source
inline MeasuringSignalSel stringToMeasuringSignalSel(const char* measurSigSelStr)
{
  if (strcmp(measurSigSelStr, "encoder1") == 0)
  {
    return MeasuringSignalSel::POS_FEEDBACK_VAL_ENCODER_1;
  }
  if (strcmp(measurSigSelStr, "encoder2") == 0)
  {
    return MeasuringSignalSel::POS_FEEDBACK_VAL_ENCODER_2;
  }
  if (strcmp(measurSigSelStr, "finetime") == 0)
  {
    return MeasuringSignalSel::SYSTEM_FINE_TIME;
  }
  return MeasuringSignalSel::SIGNAL_UNDEFINED;
}

/// @brief get a string from probe measuring type
/// @param[in] type probe measuring type
/// @return         probe measuring type as string
inline const char* measuringTypeToString(MeasuringType type)
{
  switch (type)
  {
    case MeasuringType::UNDEFINE:    return "undefine";
    case MeasuringType::CONTINUOUS:  return "continuous";
    case MeasuringType::SINGLE_SHOT: return "singleShot";
  }
  return "";
}

/// @brief Get probe measuring type from a string
/// @param[in] measurTypeStr probe measuring type as string
/// @return                  probe measuring type
inline MeasuringType stringToMeasuringType(const char* measurTypeStr)
{
  if (strcmp(measurTypeStr, "continuous") == 0)
  {
    return MeasuringType::CONTINUOUS;
  }
  if (strcmp(measurTypeStr, "singleShot") == 0)
  {
    return MeasuringType::SINGLE_SHOT;
  }
  return MeasuringType::UNDEFINE;
}

/// @brief get a string from probe evaluated edge
/// @param[in] type probe evaluated edge
/// @return         probe evaluated edge as string
inline const char* evaluateEdgeTypeToString(EvaluateEdgeType type)
{
  switch (type)
  {
    case EvaluateEdgeType::EVAL_UNDEFINE:     return "undefine";
    case EvaluateEdgeType::EVAL_DISABLED:     return "disabled";
    case EvaluateEdgeType::EVAL_POS_EDGE:     return "posEdge";
    case EvaluateEdgeType::EVAL_NEG_EDGE:     return "negEdge";
    case EvaluateEdgeType::EVAL_POS_NEG_EDGE: return "posNeg";
  }
  return "";
}

/// @brief Get probe evaluated edge from a string
/// @param[in] evalEdgeTypeStr  probe evaluated edge as string
/// @return                     probe evaluated edge
inline EvaluateEdgeType stringToEvalEdgeType(const char* evalEdgeTypeStr)
{
  if (strcmp(evalEdgeTypeStr, "disabled") == 0)
  {
    return EvaluateEdgeType::EVAL_DISABLED;
  }
  if (strcmp(evalEdgeTypeStr, "posEdge") == 0)
  {
    return EvaluateEdgeType::EVAL_POS_EDGE;
  }
  if (strcmp(evalEdgeTypeStr, "negEdge") == 0)
  {
    return EvaluateEdgeType::EVAL_NEG_EDGE;
  }
  if (strcmp(evalEdgeTypeStr, "posNeg") == 0)
  {
    return EvaluateEdgeType::EVAL_POS_NEG_EDGE;
  }
  return EvaluateEdgeType::EVAL_UNDEFINE;
}

/// @brief get a string from edge difference calculate type
/// @param[in] type edge difference calculate type
/// @return         edge difference calculate type as string
inline const char* evaluateDiffTypeToString(EvaluateDiffType type)
{
  switch (type)
  {
    case EvaluateDiffType::EVAL_UNDEFINE:             return "undefine";
    case EvaluateDiffType::EVAL_DIFF_DISABLED:        return "disabled";
    case EvaluateDiffType::EVAL_DIFF_STANDARD_MODE:   return "standard";
    case EvaluateDiffType::EVAL_DIFF_NEG_TO_NEG_EDGE: return "negToNeg";
    case EvaluateDiffType::EVAL_DIFF_POS_TO_NEG_EDGE: return "posToNeg";
    case EvaluateDiffType::EVAL_DIFF_NEG_TO_POS_EDGE: return "negToPos";
    case EvaluateDiffType::EVAL_DIFF_POS_TO_POS_EDGE: return "posToPos";
  }
  return "";
}

/// @brief Get edge difference calculate type from a string
/// @param[in] evalDiffTypeStr  edge difference calculate type as string
/// @return                     edge difference calculate type
inline EvaluateDiffType stringToEvalDiffType(const char* evalDiffTypeStr)
{
  if (strcmp(evalDiffTypeStr, "disabled") == 0)
  {
    return EvaluateDiffType::EVAL_DIFF_DISABLED;
  }
  if (strcmp(evalDiffTypeStr, "standard") == 0)
  {
    return EvaluateDiffType::EVAL_DIFF_STANDARD_MODE;
  }
  if (strcmp(evalDiffTypeStr, "negToNeg") == 0)
  {
    return EvaluateDiffType::EVAL_DIFF_NEG_TO_NEG_EDGE;
  }
  if (strcmp(evalDiffTypeStr, "posToNeg") == 0)
  {
    return EvaluateDiffType::EVAL_DIFF_POS_TO_NEG_EDGE;
  }
  if (strcmp(evalDiffTypeStr, "negToPos") == 0)
  {
    return EvaluateDiffType::EVAL_DIFF_NEG_TO_POS_EDGE;
  }
  if (strcmp(evalDiffTypeStr, "posToPos") == 0)
  {
    return EvaluateDiffType::EVAL_DIFF_POS_TO_POS_EDGE;
  }
  return EvaluateDiffType::EVAL_UNDEFINE;
}

/// @brief get a string from the status of probe
/// @param[in] status the status of probe
/// @return           status of probe as string
inline const char* probeStatusToString(ProbeStatus status)
{
  switch (status)
  {
    case ProbeStatus::UNDEFINE:                   return "undefine";
    case ProbeStatus::PROBE_IDLE:                 return "idle";
    case ProbeStatus::PROBE_CONFIG:               return "config";
    case ProbeStatus::PROBE_ACTIVE:               return "active";
    case ProbeStatus::PROBE_ERROR:                return "error";
    case ProbeStatus::PROBE_ABORT:                return "abort";
  }
  return "";
}

/// @brief Get status of probe from a string
/// @param[in] probeStatusStr status of probe as string
/// @return                   the status of probe
inline ProbeStatus stringToProbeStatus(const char* probeStatusStr)
{
  if (strcmp(probeStatusStr, "idle") == 0)
  {
    return ProbeStatus::PROBE_IDLE;
  }
  if (strcmp(probeStatusStr, "config") == 0)
  {
    return ProbeStatus::PROBE_CONFIG;
  }
  if (strcmp(probeStatusStr, "active") == 0)
  {
    return ProbeStatus::PROBE_ACTIVE;
  }
  if (strcmp(probeStatusStr, "error") == 0)
  {
    return ProbeStatus::PROBE_ERROR;
  }
  return ProbeStatus::UNDEFINE;
}
}
}
}
}

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------
