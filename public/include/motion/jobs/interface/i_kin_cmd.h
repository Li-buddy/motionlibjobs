#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_kin_cmd.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This header file is part of the motion library and implements the interface
//! of all kinematics commands.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/defines/cmd_defs.h"
#include "motion/jobs/defines/cmd_statusdefs.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/kinematics/defines/kin_basic_types.h"
#include "motion/common/defines/motionsystem_statusdefs_celix.h"
#include "motion/jobs/interface/i_cmd_opt_handler.h"
#include "motion/jobs/interface/i_pre_corner.h"
// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion { namespace core { class IObjKin; } }
namespace motion { namespace core { namespace cmd { class ICmd; } } }
namespace motion { namespace core { namespace cmd { struct KinPose; } } }
namespace motion { namespace core { namespace job { class IJobSection; } } }

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace cmd
    {
      namespace kin
      {
        // ---------------------------------------------------------------------------
        // Declaration of symbolic constants
        // ---------------------------------------------------------------------------


        // ---------------------------------------------------------------------------
        // Declaration of macros
        // ---------------------------------------------------------------------------

        // ---------------------------------------------------------------------------
        // Declaration of data types
        // ---------------------------------------------------------------------------
        /// @brief Type for a lambda expression to re-command a previously commanded command option with the same parameters (to be stored in the previous command)
        using ReCommandCmdOptFct = std::function<MotionResult(const char* kinName)>;

        // ---------------------------------------------------------------------------
        // Declaration of classes and structures
        // ---------------------------------------------------------------------------

        //! @class IKinCmd
        //! This is the interface for all kinematics commands.
        class IKinCmd
        {
        public: // methods
          virtual ~IKinCmd() noexcept = default;

          //! @brief This method gets the command type.
          //! @return     Returns the command type
          virtual KinCmdType getCmdType() const = 0;

          //! @brief Run the geometry job list of this command
          //!
          //! The relevant preparation jobs should have been run before, that the job objects have all required data prepared.
          //! You get the result via job data handler in section s_geometryOutput.
          //! THIS METHOD IS NOT THREAD-SAFE!!!
          //!
          //! @param[in]   length     path length as input
          //! @return      result of the job list
          virtual job::JobResult runGeometryJobList(double length) = 0;

          //! @brief Run the backward transformation job list (PCS->ACS) of this command
          //!
          //! @param[in]   inputPos     pointer to the input position
          //! @param[out]  outputPos    destination, pointer where the calculated ouput position should be copied
          //! @param[in]   inCOS        coordinate system in which the inputPos is given (default is PCS)
          //! @param[in]   outCOS       coordinate system in which the outputPos is given (default is ACS)
          //! @return      result of the job list
          virtual job::JobResult runBwdTrafoJobList(const KinPose& inputPos, KinPose& outputPos, CoordSys inCOS = CoordSys::PCS, CoordSys outCOS = CoordSys::ACS) = 0;

          /// @brief Run the backward transformation job list (PCS->ACS) of this command with full capabilities and not with the current active one
          /// @param[in]   inputPos     pointer to the input position
          /// @param[out]  outputPos    destination, pointer where the calculated ouput position should be copied
          /// @param[in]   inCOS        coordinate system in which the inputPos is given (default is PCS)
          /// @param[in]   outCOS       coordinate system in which the outputPos is given (default is ACS)
          /// @return      result of the job list
          virtual job::JobResult runBwdTrafoJobListFullCap(const KinPose& inputPos, KinPose& outputPos, CoordSys inCOS = CoordSys::PCS, CoordSys outCOS = CoordSys::ACS) = 0;

          //! @brief Run the backward transformation job list (PCS->ACS) of this command with additional data, e.g. hints
          //!
          //! @param[in]   inputPos     pointer to the input position
          //! @param[out]  outputPos    destination, pointer where the calculated ouput position should be copied
          //! @param[in]   addData      additional data to consider for the bwdTrafo
          //! @param[in]   inCOS        coordinate system in which the inputPos is given (default is PCS)
          //! @param[in]   outCOS       coordinate system in which the outputPos is given (default is ACS)
          //! @return      result of the job list
          virtual job::JobResult runBwdTrafoJobListWithAddData(const KinPose& inputPos, KinPose& outputPos, const job::AdditionalDataForTrafoJobList& addData, CoordSys inCOS = CoordSys::PCS, CoordSys outCOS = CoordSys::ACS) = 0;

          //! @brief Run the forward transformation job list (ACS->PCS) of this command
          //!
          //! @param[in]   inputPos     pointer to the input position
          //! @param[out]  outputPos    destination, pointer where the calculated ouput position should be copied
          //! @param[in]   inCOS        coordinate system in which the inputPos is given (default is ACS)
          //! @param[in]   outCOS       coordinate system in which the outputPos is given (default is PCS)
          //! @return      result of the job list
          virtual job::JobResult runFwdTrafoJobList(const KinPose& inputPos, KinPose& outputPos, CoordSys inCOS = CoordSys::ACS, CoordSys outCOS = CoordSys::PCS) = 0;

          /// @brief Run the forward transformation job list (ACS->PCS) of this command with full capabilities and not with the current active one
          /// @param[in]   inputPos     pointer to the input position
          /// @param[out]  outputPos    destination, pointer where the calculated ouput position should be copied
          /// @param[in]   inCOS        coordinate system in which the inputPos is given (default is ACS)
          /// @param[in]   outCOS       coordinate system in which the outputPos is given (default is PCS)
          /// @return      result of the job list
          virtual job::JobResult runFwdTrafoJobListFullCap(const KinPose& inputPos, KinPose& outputPos, CoordSys inCOS = CoordSys::ACS, CoordSys outCOS = CoordSys::PCS) = 0;

          //! @brief cast this command to an ICmd
          //! @return The command interface.
          virtual ICmd* toICmd() = 0;

          //! @brief cast this command to an const ICmd
          //! @return The command interface.
          virtual const ICmd* toICmd() const = 0;

          //! @brief Get the SectionID of the start section of the geometry JobList
          //! @return    the SectionID of the start section of the geometry JobList
          virtual job::SectionID getGeometryJobListStart() const = 0;

          //! @brief Run the geometry job list of this command from an external thread
          //!
          //! The relevant preparation jobs should have been run before, that the job objects have all required data prepared.
          //! THIS METHOD IS THREAD-SAFE...
          //!
          //! Please note, that for limited kinematics (e.g. 2D robots), some of the position entries might be NaN.
          //!
          //! @param[in]   length     path length as input
          //! @param[out]  outputPos  destination, where the calculated ouput position should be copied
          //! @param[in]   outCOS     coordinate system in which the outputPos is given (default is ACS)
          //! @return      result of the job list
          virtual job::JobResult runGeometryJobListReentrant(double length, KinPose& outputPos, CoordSys outCOS = CoordSys::ACS) = 0;

          /// @brief get the counters for the coordinate system changes
          /// @return the counters for the coordinate system changes
          virtual const COSChangeCounter& getCOSChangeCounter() const = 0;

          /// @brief copy the counters for the coordinate system changes into the command
          /// This will be set by the cmdOptHandler.
          /// @param[in]  cosCounter   the counters for the coordinate system changes
          virtual void setCOSChangeCounter(const COSChangeCounter& cosCounter) = 0;

          /// @brief Run JobList for an inserted command to initialize basic functions/variables
          ///
          /// Every inserted command is prepared from the section, in which the parent command created the inserted command. That means, that all
          /// kind of initialisation jobs are not executed for such commands, when the preparation JobList is executed. The initialisation JobList
          /// is purposed for this use case. Running it, will call all relevant jobs and initialize all required variables.
          /// THIS METHOD IS NOT THREAD-SAFE!!!
          ///
          /// @return      result of the job list
          virtual job::JobResult runInsertCmdInitJobList() = 0;

          /// @brief Create a new command of the same type as this command and set the command values of the child command with the same values as the parent command got.
          /// Deprecated: Use cloneParameterContainer() instead. First get a copy of the parameter container and type of the parent command.
          /// Then create a new command of the same type and set the parameters via setCmdValues().
          ///
          /// This method is required, to create a copy of the command, when the command should be splitted. The first part of the split command is then the parent command,
          /// while the second part is the child command. Both command must be of the same type and both require the same command parameters.
          /// This function may be only called in the preparation and must be implemented for all motion commands. Commands, that does not implement this method,
          /// should return ERR_NOT_IMPLEMENTED (implemented for all kinematics commands in KinCmd class). This will tell the caller, that splitting of this command is not
          /// possible. This might then lead to an error or to a different behavior, depending on the use case.
          ///
          /// There are also non-buffered kinematics command. These cannot be split. Therefore, this method will never be called for a non-buffered command.
          /// Note, that this might change in the future. :-)
          ///
          /// @param[out] newCmd      return the new created kinematics command here
          ///
          /// @return success or error status code
          virtual CmdResult createCopyWithCmdData(IKinCmd*& newCmd) const = 0;


          /// @brief Set a command flag (modifies the command processing)
          ///
          /// Description is given in the CmdFlag enum (in motion.lib.jobs).
          ///
          /// @param[in]  flag            Selector, which flag should be set
          /// @param[in]  value           New value of the flag
          virtual void setCmdFlag(CmdFlag flag, bool value) = 0;

          /// @brief Get a command flag (modifies the command processing)
          ///
          /// Description is given in the CmdFlag enum (in motion.lib.jobs).
          ///
          /// @param[in]  flag            Selector, which flag should be read
          /// @return      Current value of the flag
          virtual bool getCmdFlag(CmdFlag flag) const = 0;


          /// @brief Set a string data for the interpreter to use it for its own purposes. The interpreter data is not used by the motion library itself.
          ///
          /// There is a DataLayer node to read the interpreter data of the active command.
          /// @param[in]  data         interpreter data as string (e.g. modal GCodes) to set for the command
          virtual void setInterpreterData(const char* data) = 0;

          /// @brief Get the string data for the interpreter to use it for its own purposes. The interpreter data is not used by the motion library itself.
          ///
          /// @return     interpreter data as string (e.g. modal GCodes) of the command
          virtual const std::string& getInterpreterData() const = 0;

          /// @brief Add a function pointer (typically a lambda expression) to re-command a command option to this command (used for ASUB)
          /// @param[in]  reCommandCmdOptFct    a lambda expression to re-command a command option to this command with the same parameters as the original commanding
          /// @return success or error status code
          virtual CmdResult addCmdOptForASUB(const ReCommandCmdOptFct& reCommandCmdOptFct) = 0;

          /// @brief Re-command all command options. Runs all lambda expression that are stored in this command (used for ASUB)
          /// @param[in]  kinName    name of the kinematic object
          /// @return success or error status code
          virtual CmdResult reCommandCmdOptsForASUB(const std::string& kinName ) = 0;

          /// @brief Copies all lambda expressions to re-command the command options from the original command to this command (used for ASUB)  
          /// @param[in]  origCmd     original command. The original command contains the lambda expressions to be copied.
          /// @return success or error status code
          virtual CmdResult copyCmdOptsForASUB(const motion::core::cmd::kin::IKinCmd& origCmd ) = 0;

          /// @brief Insert the the actual reference to command options backup from the command option handler.
          /// @param[in] optHandler   command option handler interface
          /// @return success or error status code
          virtual CmdResult insertCmdOptBackupRef(motion::core::cmd::ICmdOptHandler* optHandler) = 0;

          /// @brief Get the the actual reference to command options backup for this command.
          /// @param[out] cmdOptBackup     command options backup reference to be returned 
          /// @return success or error status code
          virtual CmdResult getCmdOptBackupRef(motion::core::cmd::ICmdOptHandler::ActiveCmdOptStateHandle &cmdOptBackup) const = 0;


          /// @brief This method returns r/w access to the pre-corner interface of this command.
          /// @return    r/w access to the pre-corner interface
          virtual IPreCorner& getPreCorner() = 0;

          /// @brief This method returns read-only access to the pre-corner interface of this command.
          /// @return read-only access to the pre-corner interface
          virtual const IPreCorner& getPreCorner() const = 0;
        };
      }
    }
  }
}
