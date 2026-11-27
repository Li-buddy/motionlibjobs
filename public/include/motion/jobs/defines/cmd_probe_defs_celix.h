#pragma once
/// @file
///
/// @brief Declaration of command probe definitions for celix interface
///
/// SPDX-FileCopyrightText: Copyright (c) 2024 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include <cstdint>

namespace motion
{
namespace core
{
namespace cmd
{
namespace probe
{
/// @brief Probe index select
enum class ProbeIndex
{
  PROBE_UNDEFINE = -1, ///< probe input undefined
  PROBE_1,             ///< probe 1
  PROBE_2              ///< probe 2
};
constexpr std::int32_t PROBE_INDEX_MAX = static_cast<std::int32_t>(ProbeIndex::PROBE_2); ///< maximum probe index

/// @brief Probe measuring signal select
enum class MeasuringSignalSel
{
  SIGNAL_UNDEFINED = -1,      ///< probe input undefined
  POS_FEEDBACK_VAL_ENCODER_1, ///< position feedback 1 value
  POS_FEEDBACK_VAL_ENCODER_2, ///< position feedback 2 value
  SYSTEM_FINE_TIME            ///< time measurement
};

/// @brief Probe measuring type
enum class MeasuringType
{
  UNDEFINE = -1, ///< measuring type undefined
  CONTINUOUS,    ///< continuous measurement
  SINGLE_SHOT    ///< single-shot measurement
};

/// @brief Describes the probe evaluated edge
enum class EvaluateEdgeType
{
  EVAL_UNDEFINE = -1, ///< evaluate edge undefined
  EVAL_DISABLED,      ///< evaluate disable
  EVAL_POS_EDGE,      ///< positive edge is evaluated
  EVAL_NEG_EDGE,      ///< negative edge is evaluated
  EVAL_POS_NEG_EDGE   ///< positive and negative edge are evaluated
};

/// @brief Describes the edge difference calculate type
enum class EvaluateDiffType
{
  EVAL_UNDEFINE = -1,        ///< evaluate difference undefined
  EVAL_DIFF_DISABLED,        ///< difference measurement is disabled
  EVAL_DIFF_STANDARD_MODE,   ///< difference last two measured values
  EVAL_DIFF_NEG_TO_NEG_EDGE, ///< negative edge to negative edge difference
  EVAL_DIFF_POS_TO_NEG_EDGE, ///< positive edge to negative edge difference
  EVAL_DIFF_NEG_TO_POS_EDGE, ///< negative edge to positive edge difference
  EVAL_DIFF_POS_TO_POS_EDGE  ///< positive edge to positive edge difference
};

/// @brief Describes the status of probe
enum class ProbeStatus
{
  UNDEFINE = -1, ///< probe status undefined
  PROBE_IDLE,    ///< probe do nothing
  PROBE_CONFIG,  ///< probe in configure
  PROBE_ACTIVE,  ///< probe is active
  PROBE_ERROR,   ///< probe is error
  PROBE_ABORT    ///< probe is aborted
};
}  // namespace probe

/// @brief data container for probe parameter
struct ProbeDataT
{
  probe::MeasuringSignalSel m_measuringSignalSel {probe::MeasuringSignalSel::POS_FEEDBACK_VAL_ENCODER_1}; ///< signal select source
  probe::MeasuringType m_measuringType {probe::MeasuringType::SINGLE_SHOT}; ///< selection of single shot or continuous measurement
  probe::EvaluateEdgeType m_evaluateEdgeType {probe::EvaluateEdgeType::EVAL_DISABLED}; ///< the selection which edge is evaluated
  probe::EvaluateDiffType m_evaluateDiffType {probe::EvaluateDiffType::EVAL_DIFF_DISABLED};///< for difference measuring type

  bool m_expectWindowEdgeEnable {false}; ///< enable of expectation window
  double m_expectWindowStart {0.0};      ///< start of the expectation window if the positive edge is evaluated
  double m_expectWindowEnd {0.0};        ///< end of the expectation window if the positive edge is evaluated

  bool m_enableMarkerFailure {false};    ///< enable lost mark check
  std::uint32_t m_maxNumberOfMarkerFailures {0};///< threshold for the registered number of marker failure

  bool m_timeCompensateEnable {false};   ///< touch probe dead time compensation enable
  double m_timeCompensatePosEdge {0.0};  ///< dead time compensation for the positive edge if evaluated
  double m_timeCompensateNegEdge {0.0};  ///< dead time compensation for the negative edge if evaluated

  bool m_levelMonitoringActive {false};  ///< switch-on level monitoring active,
                                         ///< only worked for drive based touch probe 1

  bool m_isAutoActivated {false};        ///< touch probe auto activated after config
};
}  // namespace cmd
}  // namespace core
}  // namespace motion
