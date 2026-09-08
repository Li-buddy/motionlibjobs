#pragma once

// ---------------------------------------------------------------------------
//
//! @file       prepare_zones.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the part of the job object for
//! continuous motion over multiple commands that prepares enough zones for the break ramps.
//! Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/hQdiY">https://inside-docupedia.bosch.com/confluence/x/hQdiY</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_object.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/jobs/interface/i_look_ahead.h"
#include "motion/math/interface/i_zone_manager.h"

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
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------

      constexpr std::size_t NUMBER_OF_LOOKAHEAD_STEPS = 20;     //!< do 20 look ahead steps per iteration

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
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class PrepareZones
      //! This is the interface for the part of continuous motion over multiple commands, that prepare the zones.
      class PrepareZones
      {
      public: // methods

        //! @brief Constructor
        PrepareZones() = default;
        //! @brief Destructor
        virtual ~PrepareZones() noexcept = default;

        /// @brief add job to preparation JobList
        /// @param[in]  jobList   pointer to the preparation JobList
        /// @return success or error
        JobResult addJobsToPrepare(IJobList* jobList);

        /// @brief register required inputs in JobDataHandler
        /// @param[in]  handler   pointer to the JobDataHandler
        /// @return success or error
        JobResult registerInputs(IJobDataHandler* handler);

        /// @brief set the number of look ahead steps
        /// @param[in]  lhSteps   new number of look ahead steps
        void setLookAheadSteps(std::size_t lhSteps)
        {
          m_lhSteps = lhSteps;
        }

        //! @brief little helper for getting all the inputs, that are fixed (obj, cmd, zoneMgr)
        //! @param[in]  jdh         pointer to the JobDataHandler
        //! @param[in]  section     section when to read
        //! @param[out] jobRes      JobResult of the action
        //! @param[out] dest        put the result here
        //! @param[in]  allowFail   is it okay, when the job data is not available (in this case dest will be not written)
        //! @return true on success
        template<typename JOB_DATA, typename RESULT>
        static bool getInput(IJobDataHandler* jdh, const IJobSection* section, JobResult& jobRes, RESULT& dest, bool allowFail = false);

      private: // methods

        //! @brief This method prepares enough Zones for the break ramp calculation of the ipo IVAJ.
        //! @return                     Return value indicating success (STS_OK or STS_LOOKAHED_REQUIRED) or error.
        JobResult zonePrepareJob();

        //! @brief continues to check the break ramp for some (given) commands
        //! @param[in]  allJDH   vector of JobDataHandlers from prepared commands
        //! @param[in]  lhResult result of the look ahead call
        //! @return                     Return value indicating success (STS_OK or STS_LOOKAHED_REQUIRED or STS_MORE_CMDS_REQUIRED) or error.
        JobResult breakRampCheckSomeCmds(const std::vector<IJobDataHandler*>& allJDH, JobResult lhResult);

        //! @brief continues to check the break ramp for a single (given) command
        //! @param[in]  zoneMgr   zone manager of the command
        //! @return true, when we reached a full stop (end of break ramp)
        bool breakRampCheckSingleCmd(ipo::IZoneManager* zoneMgr);

      private: // types

        //! Data of the break ramp calculation
        struct BreakRampData
        {
          double m_velStart {};     //!< initial velocity
          double m_accStart {};     //!< initial acceleration
          double m_decLim {};       //!< deceleration limit
          double m_jrkLim {};       //!< jerk limit
          double m_totalWay {};     //!< total way of the break ramp
          double m_coveredWay {};   //!< covered way so far
          bool m_init {false};      //!< is this structure initialized?

          //! @brief initialize the break ramp data struct
          //! @param[in]  zoneMgr    zone manager of the own command
          //! @param[in]  cmdDynLim  commanded dynamic limits
          //! @param[in]  cmdID      command ID of the own command
          //! @return false, when there is no Zone in the following command, which means, that we can't do a continuous motion
          bool init(ipo::IZoneManager* zoneMgr, const cmd::DynamicLimitsT& cmdDynLim, std::uint64_t cmdID);

          //! @brief update the total way based on the limits in the struct
          void updateTotalWay();
        };

      private: // data

        cmd::ICmd* m_newestPreparedCmd {};                //!< pointer to the newest successful prepared command, in which the raw ipo created Zones and determined the dynamic limits
        std::vector<IJobDataHandler*> m_jdh;              //!< vector of job data handlers, to avoid multiple reserves in multiple look ahead calls
        BreakRampData m_breakRamp;                        //!< the break ramp data
        std::size_t m_lhSteps {NUMBER_OF_LOOKAHEAD_STEPS};  //!< number of look ahead steps
        std::size_t m_sumLookahead {};                    //!< sum of look ahead steps done (for diagnosis)
        std::uint64_t m_prepareBufferSize {};             //!< configured size of the preparation buffer (for diagnosis)

        ILookAhead* m_lookAhead {};                       //!< (INPUT) pointer to the look ahead object of the motion object
        cmd::ICmd* m_myCmd {};                            //!< (INPUT) pointer to the own command
        ipo::IZoneManager* m_zoneMgr {};                  //!< (INPUT) zone manager (required to get Zone data and determine how much look ahead is required)
        const cmd::DynamicLimits* m_dynLim {};            //!< (INPUT) dynamic limits of the command
        IObj* m_obj {};                                   //!< (INPUT) pointer to the own motion object
      };




      // --------------------------------------------------------------------------------------------------------
      // -----------------------------------                    -------------------------------------------------
      // -----------------------------------   Implementation   -------------------------------------------------
      // -----------------------------------                    -------------------------------------------------
      // --------------------------------------------------------------------------------------------------------



      template<typename JOB_DATA, typename RESULT>
      bool PrepareZones::getInput(IJobDataHandler* jdh, const IJobSection* section, JobResult& jobRes, RESULT& dest, bool allowFail)
      {
        const JOB_DATA* jobData;
        jobRes = JOB_DATA::readWhenAvailable(jdh, section, SectionMatchMode::MATCH_SECTION_EXACT, jobData);
        if (jobStatusFailed(jobRes))
        {
          return allowFail;
        }
        dest = jobData->get();
        if (!dest)
        {
          jobRes = JobResult::ERR_INVALID_POINTER;
          return false;
        }
        return true;
      }

    }
  }
}
