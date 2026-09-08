#pragma once

// ---------------------------------------------------------------------------
//
/// @file       job_obj_safe_zones.h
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
/// This file is part of the motion library and implements the job object for
/// safe_zones.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/ErOmXg">https://inside-docupedia.bosch.com/confluence/x/ErOmXg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_am_creatable.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/common/interface/i_dia.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/jobs/defines/cmd_opt_data_defs.h"
#include "motion/jobs/defines/cmd_basic_structs.h"
#include "motion/jobs/interface/i_kin_cmd.h"
#include "motion/core/extension/i_kin_unit_cfg.h"
#include "motion/core/extension/i_kin_safe_area_data.h"
#include "motion/jobs/interface/i_safe_zones.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------

constexpr std::size_t DIAG_POS_SIZE = 3;    ///< number of double values for a diagnosis position

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of data types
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
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      /// @class JobObjSafeZones
      /// This is the interface for the job object of safe zones.
      class JobObjSafeZones : public JobObjectBase, public ISafeZones
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjSafeZones() = default;
        /// @brief Destructor
        virtual ~JobObjSafeZones() noexcept override = default;

        JobResult addJobsToJoblist(IJobList* jobList, JobListTypes jobListType) final;
        JobResult registerOutputs( IJobDataHandler* handler) final;
        JobResult registerInputs(IJobDataHandler* handler) final;
        IAmCreatable *createNew( ) const final;
        IDType getID( ) const final;
        std::string getJobString( ) const final;


        JobResult setJobData(const IContainer* optValues) final;
        const IContainer* getJobData() const final;

        JobResult checkLinePCS(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd, std::uint32_t& detailCode, std::string& safeZoneName, safe_zones::Uncovered& uncovered) final;
        JobResult checkLinePCSWithSafeZones(const motion::core::cmd::PositionT& lineStartPCS, const motion::core::cmd::PositionT& lineEndPCS,
                                            std::vector<std::pair<motion::core::cmd::PositionT, motion::core::cmd::PositionT>>& remain) final;
        BasicWorkAreaCheck checkMoveForBasicWorkArea(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd) final;
        std::string getBasicWorkAreaName() const final;

      private: // methods

        /// @brief This method initializes the lines to check based on the start and end position of the command
        /// @return  Return value indicating success or error.
        JobResult initPathLinesJob();

        /// @brief This method implements the safe zones check based on the lines of the JobData
        /// @return  Return value indicating success or error.
        JobResult doSafeZoneCheckJob();

        /// @brief Get the names (comma separated) of all safe zones in the given vector
        /// @param[in,out]  names     add the names to this string
        /// @param[in]      cmdData   a vector with commanded safe zones
        static void getSafeZoneNames(std::string& names, const std::vector<cmd::OptionSingleSafeZoneT>& cmdData);

        /// @brief check the given lines against the given safe zones
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in]  linesPCS    the lines to be checked (in PCS)
        /// @param[in]  safeZones   the safe zones
        /// @param[in]  cos         the coordinate system of the safe zones
        /// @param[in]  doDiag      fill the diagnosis structures of the motion object with the error details or return just STS_CHECK_FAILED and keep the details in member variables?
        /// @return the result of the check
        JobResult checkSafeZones(const std::vector<cmd::SafeZoneLineT>& linesPCS, const std::vector<cmd::OptionSingleSafeZoneT>& safeZones, cmd::CoordSys cos, bool doDiag = true);

        /// @brief check the given lines against the given safe zones; safeZones is not empty and lines+safeZones are in the same coordinate system
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in]  lines       the lines to be checked
        /// @param[in]  safeZones   the safe zones
        /// @param[in]  isACS       is the safe zone in ACS? (required for diagnosis)
        /// @param[in]  doDiag      fill the diagnosis structures of the motion object with the error details or return just STS_CHECK_FAILED and keep the details in member variables?
        /// @return the result of the check
        JobResult checkSafeZones(const std::vector<safe_zones::Line>& lines, const std::vector<cmd::OptionSingleSafeZoneT>& safeZones, bool isACS, bool doDiag);

        /// @brief check the given lines against the given safe zone; lines+safe zone are in the same coordinate system
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in]  lines         the lines to be checked
        /// @param[in]  safeZone      the safe zone
        /// @return the result of the check
        JobResult checkSafeZone(const std::vector<safe_zones::Line>& lines, const cmd::OptionSingleSafeZoneT& safeZone, bool doDiag);

        /// @brief check the given lines against the given exclusive work area; lines+work area are in the same coordinate system
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in]  lines         the lines to be checked
        /// @param[in]  exclWorkArea  the exclusive work area
        /// @param[in]  doDiag      fill the diagnosis structures of the motion object with the error details or return just STS_CHECK_FAILED and keep the details in member variables?
        /// @param[in]  isBasicWorkArea  is this a basic work area? (required for diagnosis)
        /// @return the result of the check
        JobResult checkExclWorkArea(const std::vector<safe_zones::Line>& lines, const cmd::OptionSingleSafeZoneT& exclWorkArea, bool doDiag, bool isBasicWorkArea);

        /// @brief check the given lines against the given inclusive work areas; lines+work areas are in the same coordinate system
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in]  lines         the lines to be checked
        /// @param[in]  inclWorkAreas the inclusive work areas
        /// @param[in]  isACS         is the safe zone in ACS? (required for diagnosis)
        /// @param[in]  doDiag        fill the diagnosis structures of the motion object with the error details or return just STS_CHECK_FAILED and keep the details in member variables?
        /// @param[in]  first         the first inclusive work area in the checks (or nullptr)
        /// @return the result of the check
        JobResult checkInclWorkAreas(const std::vector<safe_zones::Line>& lines, const std::vector<safe_zones::AABox>& inclWorkAreas, bool isACS, bool doDiag, const cmd::OptionSingleSafeZoneT* first);

        /// @brief transform the lines (given in PCS) into the requested coordinate system (assuming the lines stay lines and are only defined by start and end point)
        /// 
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in,out]  lines     the lines to be tranformed (Input PCS, Output the requested coordinate system)
        /// @param[in]      cos       the requested coordinate system
        JobResult transformLines(std::vector<cmd::SafeZoneLineT>& lines, cmd::CoordSys cos);

        /// @brief transform a single line (given in PCS) into the requested coordinate system (assuming the line stays a line and is only defined by start and end point)
        /// 
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in,out]  line      the line to be tranformed (Input PCS, Output the requested coordinate system)
        /// @param[in]      cos       the requested coordinate system
        JobResult transformLine(cmd::SafeZoneLineT& line, cmd::CoordSys cos);

        /// @brief transform position (given in PCS) into the requested coordinate system
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in,out]  pos       the position to be tranformed (Input PCS, Output the requested coordinate system)
        /// @param[in]      cos       the requested coordinate system
        JobResult transformPosBwd(cmd::KinPose& pos, cmd::CoordSys cos);

        /// @brief transform position (given in ACS) into the PCS
        /// When a problem was found, the diagnosis data of the motion object is filled.
        /// @param[in,out]  pos       the position to be tranformed (Input ACS, Output PCS)
        JobResult transformPosFwd(cmd::KinPose& pos);

        /// @brief scale the given position with the configured units (only the first three values)
        /// @param[in]  posSI         the position to be scaled
        /// @param[out] posScaled     the scaled position (when an error occures, this is just a copy of posSI)
        /// @param[out] units         the units of the position (when an error occures, this are just empty strings)
        /// @param[in]  isACS         is this an ACS position (which means, we require the kinAxsCfg)
        void getScaledPosWithUnits(const double* posSI, double* posScaled, const char** units, bool isACS);

        /// @brief convert all the lines to the structures, that are used in the math lib
        /// @param[out] lines         the converted lines
        /// @param[in]  pathLines     the path lines, read from the JobData
        /// @param[in]  isACS         is this an ACS position? (then the axis array matters; for all other coordinate systems we take only Pose::XYZ)
        static void convertAllLines(std::vector<safe_zones::Line>& lines, const std::vector<cmd::SafeZoneLineT>& pathLines, bool isACS);

        /// @brief convert a single line to the structures, that is used in the math lib
        /// @param[out] line         the converted line
        /// @param[in]  pathLine     the path line, read from the JobData
        /// @param[in]  isACS         is this an ACS position? (then the axis array matters; for all other coordinate systems we take only Pose::XYZ)
        static void convertSingleLine(safe_zones::Line& line, const cmd::SafeZoneLineT& pathLines, bool isACS);

        /// @brief convert a single safe zone to the AABox structure, that is used in the math lib
        /// @param[out] box           the converted AABox
        /// @param[in]  safeZone      the safe zone, read from the command data
        static void convertToAABox(safe_zones::AABox& box, const cmd::OptionSingleSafeZoneT& safeZone);

        /// @brief check the given lines (remain) against the given safe zones
        /// The vector "remain" contains all parts of the full line, that are outside safe zones (always as values in [0;1]).
        /// @param[in]  lineStartPCS   start position (coordinates) the line to be checked (in PCS)
        /// @param[in]  lineEndPCS     end position (coordinates) the line to be checked (in PCS)
        /// @param[in]  safeZones      the safe zones
        /// @param[in]  cos            the coordinate system of the safe zones
        /// @param[out] remain         all parts of the full line, that are outside safe zones (always as values in [0;1])
        /// @return the result of the check
        JobResult checkSafeZone(const motion::core::cmd::PositionT& lineStartPCS, const motion::core::cmd::PositionT& lineEndPCS, const std::vector<cmd::OptionSingleSafeZoneT>& safeZones,
                                cmd::CoordSys cos, std::vector<std::pair<double, double>>& remain);

        /// @brief Transforms a line from PCS (give by Eigen start and end position) to the target coordinate system
        /// @param[in]  lineStartPCS   Start position of the line in PCS
        /// @param[in]  lineEndPCS     End position of the line in PCS
        /// @param[in]  cos            Target coordinate system
        /// @param[out] lineStart      Transformed start position in the target coordinate system
        /// @param[out] lineEnd        Transformed end position in the target coordinate system
        /// @return Return value indicating success or error
        JobResult lineToTargetCOS(const motion::core::cmd::PositionT& lineStartPCS, const motion::core::cmd::PositionT& lineEndPCS, cmd::CoordSys cos,
                                  motion::core::cmd::PositionT& lineStart, motion::core::cmd::PositionT& lineEnd);

        /// @brief Converts line segments defined by start-end points and remaining segments into individual line parts
        /// @param[in]  lineStart      Start position of the original line
        /// @param[in]  lineEnd        End position of the original line
        /// @param[in]  remain         Vector of parameter pairs (each in range [0;1]) indicating remaining line segments
        /// @param[out] lineParts      Resulting line parts as geometric Line objects
        static void getLinePartsBasedOnRemaining(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd,
                                                 const std::vector<std::pair<double, double>>& remain, std::vector<safe_zones::Line>& lineParts);

        /// @brief Checks if all line parts are outside of all safe zones
        ///
        /// The method returns in `lineParts` the parts of the line that are outside of all safe zones.
        /// 
        /// @param[in,out]  lineParts      The line parts to check and return of the line parts, that are outside of all safe zones
        /// @param[in]      safeZones      The safe zones to check against
        /// @return true if all line parts are outside all safe zones, false otherwise
        static bool checkLinePartsAgainstSafeZones(std::vector<safe_zones::Line>& lineParts, const std::vector<cmd::OptionSingleSafeZoneT>& safeZones);

        /// @brief Finds the index of the coordinate with the largest difference between start and end positions
        /// @param[in]  lineStart   Start position of the line
        /// @param[in]  lineEnd     End position of the line
        /// @return The index of the coordinate with the largest difference [0..2]
        static std::size_t getLargestDifIdx(const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd);

        /// @brief Converts geometric line parts back to parameter pairs for the remaining segments
        /// @param[in]  lineParts      The line parts as geometric Line objects
        /// @param[in]  lineStart      Start position of the original line
        /// @param[in]  lineEnd        End position of the original line
        /// @param[out] remain         Vector of parameter pairs (each in range [0;1]) indicating remaining line segments
        static void linePartsToRemain(const std::vector<safe_zones::Line>& lineParts, const motion::core::cmd::PositionT& lineStart, const motion::core::cmd::PositionT& lineEnd,
                                      std::vector<std::pair<double, double>>& remain);

      private: // data

        motion::core::cmd::OptSafeZones m_safeZonesJobData;  ///< all active save zones saved as JobData
        motion::core::cmd::OptionSafeZonesT m_safeZones;     ///< all active save zones

        std::uint32_t m_detailCode {};                            ///< holds the last detail code of a check (or 0 if no problem was found)
        std::string m_safeZoneName {};                       ///< holds the last violated safe zone name (or empty string)
        motion::core::safe_zones::Uncovered m_uncovered {};  ///< holds the uncovered part of a line
        double m_precision {motion::core::STD_EPS};          ///< default precision for the checks

        SafeZoneLines m_safeZoneLines {};                    ///< (OUTPUT) provide the safe zone lines based on the start and end position of the command as a mutable vector
        ISafeZonesPtr m_safeZonePtr {};                      ///< (OUTPUT) provide a interface for safe zone calculations
        IgnoreBasicWorkAreaInCheck m_ignoreBasicWorkAreaInCheck{}; ///< (MUTABLE OUTPUT) flag to ignore the basic work area in the safe zone check (can be modified by other JobObjects)
        cmd::kin::IKinCmd* m_cmd {};                         ///< (INPUT) cmd in which this job runs
        dia::IDia* m_dia {};                                 ///< (INPUT) diagnosis of the motion object

        const IGeometryReadPtr* m_geoIF {};                  ///< (INPUT) read-only geometry interface to determine start and end position of the command

        cfg::IKinUnitCfg* m_kinUnits {};                     ///< (INPUT) unit config of the kinematics (required for diagnosis messages)
        const KinAxsCfg* m_kinAxsCfg {};                     ///< (INPUT) Array for kinematics axes configuration access (required for diagnosis messages)
        motion::core::data::IKinSafeAreaData* m_safeZoneData {};  ///< (OUTPUT) safe zone data interface (for putting the name of the last violated safe zone)

        cmd::OptionSingleSafeZoneT* m_basicWorkArea {};      ///< pointer to the basic work area (might by nullptr, when no basic work area is set)
        safe_zones::AABox m_basicWorkAreaBBox;               ///< bounding box for basic work area (only set, when m_basicWorkArea is not nullptr)
        cmd::CoordSys m_basicWorkAreaCOS {};                 ///< coordinate system of basic work area (only set, when m_basicWorkArea is not nullptr)
      };
    }
  }
}
