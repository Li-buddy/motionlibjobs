#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_obj_ipo_axs.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2018
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and defines a job object for
//! all interpolator types of an axis object. 
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/job_object_base.h"
#include "motion/jobs/defines/job_data_defs.h"

#include "motion/math/interface/i_ipo.h"
#include "motion/base/defines/ipo_defs.h"
#include "motion/common/interface/i_dia.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace data
    {
      class IAxsData;
      class IOverrideData;
    }
  }
}


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace ipo
    {
      // ---------------------------------------------------------------------------
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------
      //! This macro prints the given parameter as string.
      #define _CLASS_NAME_(x)   (           # x )
      //! This macro maps the given parameter to a macro that prints it as string.
      #define CLASS_NAME(x)     (_CLASS_NAME_(x))


      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------


      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      //! @class JobObjIpoAxs
      //! This class serves as a wrapper/adapter for all interpolator types and is used as
      //! the interpolator job object of each axis.
      //! It holds an object the active interpolator and allows switching between interpolators in preparation phase.
      //! Also, it write the current actual interpolated set values (pos, vel, acc, jerk) to the axis data class and is
      //! used to increment the interpolation time depending on the interpolation step time during execution.
      class JobObjIpoAxs : public job::JobObjectBase
      {
      public: // methods

        //! @brief Constructor.
        explicit JobObjIpoAxs();

        //! @brief Destructor.
        virtual ~JobObjIpoAxs() noexcept;

        //! delete unwanted Copy Constructor.
        JobObjIpoAxs(const JobObjIpoAxs&) = delete;
        //! delete unwanted assignment Constructor.
        JobObjIpoAxs& operator=(JobObjIpoAxs const&) = delete;

        //! @brief This method returns the class name.
        //!
        //! @return                      Return class name.
        static const char* getClassName(void) { return (CLASS_NAME(JobObjIpoAxs)); }

        job::JobResult addJobsToJoblist(job::IJobList* jobList, job::JobListTypes jobListType) final;
        job::JobResult registerOutputs(job::IJobDataHandler* handler) final;
        job::JobResult registerInputs(job::IJobDataHandler* handler) final;
        IAmCreatable *createNew() const final;
        IDType getID() const final;
        std::string getJobString( ) const final;

        //! Copies the commanded motion values into the active interpolator.
        //! The command values are handled via the jobDataHandler.
        //! 
        //! @return                     Return value indicating success or error. 
        job::JobResult copyDataToIpo();

        //! @brief This method calls the prepare method of active interpolator.
        //!
        //! @return                     Return value indicating success or error.
        job::JobResult prepare();

        //! @brief This method calls the execute method of the active interpolator.
        //!
        //! The result of the active interpolator is used set the ipo values
        //! in the axis data object after each execution step.
        //! Also the ipoTime is incremented here, depending on the ipoStepTime.
        //!
        //! @return                     Return value indicating success or error.
        job::JobResult execute();
        
        //! @brief This function allows the interpolator to be recalculated.
        //!
        //! The interpolation time is reset, and the start position is set to
        //! the current ipo pos of the axis via the axis data object.
        //!
        //! @param[in]  useCurrentStartPos   should we use the current IPO pos as start position? (or do we use
        //!                                  the commanded position - IPO target distance?)
        //! @return                     Return value indicating success or error.
        job::JobResult activateRecalculation(bool useCurrentStartPos);

        //! @brief This method gets the current state of the interpolator.
        //!
        //! Indicates if the interpolator is still in motion/execution, stand still or done.
        //!
        //! @return     IpoState        State of the interpolator.
        IpoState getState() const;

        //! @brief Set the active interpolator (internally), if not set already
        //! @return                     Return value indicating success or error.
        job::JobResult chooseActiveIpoObject();

        //! @brief Calculates the actual command velocty including override and limits
        //! @return                     Return actual command velocity for axis
        double getActCommandVelocity();

        //! @brief Calculates the actual command acceleration including acceleration override and limits
        //! @return                     Return actual command acceleration for axis
        double getActCommandAcceleration();

        bool copyToInsertCmd() const final { return false;}

        /// @brief Change the internal ipo. Only for testing!
        /// @param[in]   ipo      new ipo to be set   
        void setIpoForTesting(const std::unique_ptr<ipo::IIpo>& ipo)
        {
          m_activeIpo = ipo.get();
          recalculate(true); // delete old saved values
        };

      private: // methods
        //! @brief Checks that the interpolation has reached its target states
        //! e.g. the original target distance
        //! @param[in]  recursiveCall   true: JobObject is called from recursiveInterpolation (blending)
        //! @return                     Returns true when the interpolation is finished
        bool ipoFinished(bool recursiveCall);

        void checkAndSetVelLimDiag( double &maxCmdVel, const char* diagTxt );

        job::JobResult recalculate(bool fromPreparation);

      private: // data

        IIpo* m_activeIpo{};                 //!< pointer to active interpolator (VA, VAJ, ...)
        IIpo* m_ipoVA;                       //!< ipo va
        IIpo* m_ipoVAJ;                      //!< ipo vaj

        double m_currentTime{};              //!< Elapsed interpolation time during interpolation phase.
        double m_coveredTime{};              //!< Already covered interpolation time from the command start. Needed when interpolation is interrupted e.g. by override change.
        double m_totalTime{};                //!< Total time of all sections of the active interpolator
        double m_prvCmdVel{};                //!< Actual command velocity factor of the last execution cycle
        double m_prvCmdAcc{};                //!< Actual command acceleration factor of the last execution cycle
        double m_currentDistance{};          //!< Actual ipo distance calculated during interpolation phase. (0..D)
        double m_coveredDistance{};          //!< Sum of already covered distances during one interpolation. Needed when interpolation is interrupted e.g. by override change.
        double m_fixStartPos{};              //!< Fixed position at the start of the interpolation phase. (S)
        double m_currentVelLimit{};          //!< Calculated direction dependent velocity limit
        double m_absDistance{};              //!< Absolute distance
        double m_moveDirection = 1.0;        //!< Move direction (1.0: positive movement, -1.0: negative movement)
        bool m_currentVelLimitValid = false; //!< Valid state of calculated direction dependent velocity limit

        // input
        const TargetIpoDistance* m_targetIpoDistance{};    //!< (INPUT) Target ipo distance. (D)
        const cmd::CmdAxisPosition* m_cmdPos {};           //!< (INPUT) Commanded Axis Position.
        const cmd::DynamicLimits* m_cmdDynamicLimits {};   //!< (INPUT) Commanded motion values.
        const ICmdPtr* m_cmd {};                           //!< (INPUT) cmd in which this job runs.
        const ObjAxsData* m_iAxsData {};                   //!< (INPUT) Interface of state data
        const ObjAxsCfg* m_iAxsCfg {};                     //!< (INPUT) Interface of axis cfg
        const IObjPtr* m_iObjPtr {};                       //!< (INPUT) Interface of the motion object
        const data::IOverrideData* m_velOvr {};            //!< velocity override
        const data::IOverrideData* m_accOvr {};            //!< acceleration override

        // output
        InterpolatedTime m_ipoTime;     //!< (OUTPUT) the interpolated time
        IpoAxsPos m_ipoAxsPos;          //!< (OUTPUT) interpolated position
        IpoAxsVel m_ipoAxsVel;          //!< (OUTPUT) interpolated velocity
        IpoAxsAcc m_ipoAxsAcc;          //!< (OUTPUT) interpolated acceleration
        IpoAxsJrk m_ipoAxsJrk;          //!< (OUTPUT) interpolated jerk
      };
    }
  }
}
