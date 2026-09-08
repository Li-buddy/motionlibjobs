#pragma once

// ---------------------------------------------------------------------------
//
/// @file       i_safe_zones.h
///
/// @author     DC-AE/ESW2
///
/// @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
///
/// @version    1.0.0
///
/// @date       2021
//
// ---------------------------------------------------------------------------
//
/// This file is part of the motion library and implements an herlper interface for the job object for
/// safe_zones.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/ErOmXg">https://inside-docupedia.bosch.com/confluence/x/ErOmXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <string>
#include "motion/kinematics/defines/kin_basic_types_sdk_basic.h"
#include "motion/math/common/intersection_aabox.h"
#include "motion/jobs/defines/job_statusdefs.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------

namespace motion
{
  namespace core
  {
    namespace job
    {
      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      /// @brief Possible results of the basic work area check
      enum class BasicWorkAreaCheck
      {
        OK_COMPLETELY_INSIDE,          ///< line is completly inside the basic work area
        OK_OUSIDE_BUT_MOVE_TO,         ///< line is partly or completely outside the basic work area, but the motion is towards the "good" area
        NOT_OK_OUTSIDE_AND_MOVE_AWAY,  ///< line is partly or completely outside the basic work area and the motion is away from the "good" area
        ERR_ERROR                      ///< error during the check  
      };

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      /// @class ISafeZones
      /// This is the interface for the job object of safe zones.
      class ISafeZones
      {
      public: // methods

        /// @brief Destructor
        virtual ~ISafeZones() noexcept = default;

        /// @brief This function checks the given line against all active safe zones and work areas.
        /// 
        /// The detail code indicates the result of the check. When a 0 is returned, then there was no violation found.
        /// Otherwise, the detail code shows the kind of the violation (e.g. DETAILED_DIAG_SAFEZONE_UNCOVERED_BY_INCL_WORKAREA,
        /// DETAILED_DIAG_SAFEZONE_SAFE_ZONE_VIOLATED, DETAILED_DIAG_SAFEZONE_EXCL_WORKAREA_LEFT or
        /// DETAILED_DIAG_SAFEZONE_BASIC_WORKAREA_LEFT). The safeZoneName returns the name of the first violated zone, in
        /// uncovered the part of the line is returned, when its partly uncovered by inclusive work areas.
        /// 
        /// @param[in]  lineStart       start position of the line to be checked against all safe zones and work areas; position is given in PCS
        /// @param[in]  lineEnd         end position of the line to be checked against all safe zones and work areas; position is given in PCS
        /// @param[out] detailCode      returns the type of the violation or 0, when there is no violation
        /// @param[out] safeZoneName    returns the name of the zone, that is violated
        /// @param[out] uncovered       returns the uncovered the part of the line, when its partly uncovered by inclusive work areas
        /// @return  success (STS_OK or STS_CHECK_FAILED) or error (e.g. math error)
        virtual JobResult checkLinePCS(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd, std::uint32_t& detailCode, std::string& safeZoneName, motion::core::safe_zones::Uncovered& uncovered) = 0;



        /// @brief This function checks the given line against all active safe zones (but not work areas) in coordinate system PCS, WCS, MCS - but not ACS.
        ///
        /// The function checks the given line against all active safe zones. All line parts, that are not covered by the safe zones are returned in the remain vector.
        /// The sequence of the line parts in remain is the same as the sequence of the line parts in the input line.
        /// 
        /// * When there is no safe zone violation, that vector remain contains one single entry with the whole line and the function returns STS_OK.
        /// * When there is a safe zone violation, the function returns STS_CHECK_FAILED.
        ///   * When the line is completly inside a safe zone, the remain vector is empty.
        ///   * When the line is parly inside the safe zones, the remain vector contains the uncovered parts of the line.
        /// 
        /// @param[in]  lineStart       start position of the line to be checked against all safe zones; position is given in PCS
        /// @param[in]  lineEnd         end position of the line to be checked against all safe zones; position is given in PCS
        /// @param[out] remain          returns the parts of the line that are not inside a safe zone
        /// @return  success (STS_OK or STS_CHECK_FAILED) or error (e.g. math error)
        virtual JobResult checkLinePCSWithSafeZones(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd,
                                                    std::vector<std::pair<motion::core::cmd::PositionT, motion::core::cmd::PositionT>>& remain) = 0;


        /// @brief Check, if the given line would cause a basic work area violation.
        ///
        /// Note, it's not a violation, when the line is (partly or completely) outside, but moved back the "good" area.
        /// @param[in]  lineStart       start position of the line to be checked against all safe zones; position is given in PCS
        /// @param[in]  lineEnd         end position of the line to be checked against all safe zones; position is given in PCS
        /// @return 
        virtual BasicWorkAreaCheck checkMoveForBasicWorkArea(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd) = 0;

        /// @brief Get the name of the Basic work area (empty string, when there is none)
        /// @return the name of the Basic work area
        virtual std::string getBasicWorkAreaName() const = 0;
      };
    }
  }
}
