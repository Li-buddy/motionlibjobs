#pragma once

// ---------------------------------------------------------------------------
//
/// @file       job_obj_ipo_kin_async.h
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
/// This file is part of the motion library and defines very special interpolator
/// object for the KinMoveDirectAsync.
/// Link to the concept: <a href="https://inside-docupedia.bosch.com/confluence/x/lR9gYg">https://inside-docupedia.bosch.com/confluence/x/lR9gYg</a>
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/jobs/interface/i_job_obj_ipo_kin.h"
#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/geo_defs.h"
#include "ipo_kin_async.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion::core::data
{
  class IOverrideData;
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

      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

      /// @class JobObjIpoKinAsync
      /// This is the job object class for the very special interpolator for the KinMoveDirectAsync.
      class JobObjIpoKinAsync : public IJobObjIpoKin
      {
      public: // methods

        /// @brief Constructor.
        explicit JobObjIpoKinAsync() = default;
        /// @brief Destructor.
        virtual ~JobObjIpoKinAsync() noexcept = default;

        /// delete unwanted Copy Constructor.
        JobObjIpoKinAsync(const JobObjIpoKinAsync&) = delete;
        /// delete unwanted assignment Constructor.
        JobObjIpoKinAsync& operator=(JobObjIpoKinAsync const&) = delete;

        job::JobResult addJobsToJoblist(job::IJobList* jobList, job::JobListTypes jobListType) final;
        job::JobResult registerOutputs(job::IJobDataHandler *handler) final;
        job::JobResult registerInputs(job::IJobDataHandler *handler) final;
        std::string getJobString( ) const final;

        IAmCreatable *createNew() const final;
        IDType getID() const final;


        IIpo *getIpoCopy() const final;
        IpoResult executeAbs(IIpo* ipo, double timeAbs, double& pos, double& vel, double& acc, double& jrk) final;
        motion::core::job::JobResult prepareAbs(IIpo* ipo) final;

        bool copyToInsertCmd() const final { return false;}

        /// @brief Change the internal ipo. Only for testing!
        /// @param[in]   ipo      new ipo to be set   
        void setIpoForTesting(std::unique_ptr<ipo::IIpoKinAsync>& ipo)
        {
          m_ipo = std::move(ipo);
        };

        /// @brief Get the internal ipo. Only for testing!
        /// @param[in]   pointer to ipo
        ipo::IIpoKinAsync* getIpoForTesting()
        {
          return m_ipo.get();
        };

      private: // methods

        // ---------------------------- Jobs -----------------------------------

        /// @brief Execution job (calculate the interpolated position of the kinematics + the path length)
        ///
        /// @return     STATUS_OK, when okay.
        job::JobResult executionJob();

        /// @brief Prepare job (calculate the section times)
        ///
        /// @return     STATUS_OK, when okay.
        job::JobResult prepareJob();

        /// @brief Prepare job for a start veloctity != 0 (recalculate the section times)
        ///
        /// @return     STATUS_OK, when okay.
        job::JobResult setPathStartVelJob();

        /// @brief Job of the geometry JobList (get the interpolated position of the kinematics)
        /// When the path length is the same value as calculated in the executionJob(), the it will return the
        /// there calculated ipoPos. When it's an other length, it will return an ipoPos, that assumes a linear interpolation.
        ///
        /// @return     STATUS_OK, when okay.
        job::JobResult calculateIPOPoint();

        /// @brief Job of the geometry JobList (get the interpolated position of the kinematics) when used from an external thread
        /// @param[in] context     context of the request
        /// @return     STATUS_OK, when okay.
        job::JobResult calculateIPOPoint(const job::JobListContext& context);

        /// @brief Prepare job (calculate additional lines for safe zone check)
        /// @return     STATUS_OK, when okay.
        job::JobResult calcAdditionalSafeZoneLinesJob();

        // ---------------------------- internal methods ------------------------

        /// @brief This method calls the prepare method of interpolator and initializes some variables.
        /// @param[in] startPos    start the interpolation from this position
        /// @param[in] velFactor   current velocity factor from the override
        /// @param[in] accFactor   current acceleration factor from the override
        /// @param[in] safeOpMode  current safety operation mode read from drives in execution task
        /// @return                     Return value indicating success or error.
        job::JobResult replan(const double* startPos, double velFactor, double accFactor, DriveSafetyOperationMode safeOpMode);

        /// @brief Checks that the interpolation has reached its target states
        /// e.g. the original target distance
        /// @param[in]  recursiveCall   true: JobObject is called from recursiveInterpolation (blending)
        /// @return                     Returns true when the interpolation is finished
        bool ipoFinished(bool recursiveCall);

        /// @brief internal method to calculate an interpolated position (typically uses the one, that was calculated in the executionJob()
        /// @param[in]  way             path way of the requested position
        /// @param[out] dest            put the result here
        /// @return                     Return value indicating success or error.
        job::JobResult calculateIPOPoint(double way, motion::core::cmd::KinPose& dest) const;

        /// @brief read sls data and store into class members 
        job::JobResult prepareDriveSLSData();

      private: // data

        std::unique_ptr<ipo::IIpoKinAsync> m_ipo {new ipo::IpoKinAsync()};         ///< special interpolator for the command

        double m_currentTime{};         ///< Elapsed interpolation time during interpolation phase.
        double m_coveredTime{};         ///< Already covered interpolation time from the command start. Needed when interpolation is interrupted e.g. by override change.
        double m_prvVelFactor{1.0};     ///< Override velocity factor of the last execution cycle
        double m_prvAccFactor {1.0};    ///< Override acceleration factor of the last execution cycle
        double m_internalIpoPos[MAX_AXES_PER_KIN] {};               ///< internal storage of the calculated kinematics position
        std::array<double, MAX_AXES_PER_KIN> m_velAxsDriveSLS {};   ///< configured safe axis velocity for every axis
        std::array<bool, MAX_AXES_PER_KIN> m_flagDriveSLS {};       ///< configured safe enable state for every axis
        DriveSafetyOperationMode m_prvSafeOpMode {DriveSafetyOperationMode::SOM_NORMAL_MODE}; ///< previous safety operation mode read from drives in last execution cycle

        

        // inputs of job object
        const IObjPtr* m_iObjPtr {};                          ///< (INPUT) Interface of the motion object
        const ObjKinData* m_kinData {};                       ///< (INPUT) kinematics object data
        const ICmdPtr* m_iCmd {};                             ///< (INPUT) cmd in which this job object runs.
        const cmd::CmdKinPosition* m_cmdEndPosACS{};          ///< (INPUT) absolute ACS target position of the cmd (preparation)
        const cmd::DynamicLimitsFact* m_cmdDynamicLimits{};   ///< (INPUT) commanded motion limits as factors
        const KinStartPos* m_cmdStartPosACS {};               ///< (INPUT) start position of the command (copied from the previous command) in ACS
        const cmd::CmdKinPosition* m_cmdKinPosition {};       ///< (INPUT) commanded target position of the command (in some coordinate system)
        const KinCmdTargetCOS* m_cmdTargetCOS {};             ///< (INPUT) commanded target coordinate system
        const KinAxsCfg* m_kinAxsCfg {};                      ///< (INPUT) pointers to the axis configurations
        SafeZoneLines* m_safeZoneLines {};                    ///< (INPUT/OUTPUT) current safe zone lines AND added safe zone lines based on the commanded motion
        const RequestedPathVelStart* m_pathStartVel {};       ///< (INPUT) the requested start path velocity for the command
        const data::IOverrideData* m_velOvr {};               ///< velocity override
        const data::IOverrideData* m_accOvr {};               ///< acceleration override


        // outputs of job object
        IJobObjIpoKinPtr m_ipoJobObject;    ///< (OUTPUT) IJobObjIpoKin interface (preparation)
        TargetIpoDistance m_pathLength;     ///< (OUTPUT) the total path length (assuming a linear interpolation) (preparation)

        InterpolatedLength m_ipoLength;     ///< (OUTPUT) the interpolated length (execution)
        InterpolatedTime m_ipoTime;         ///< (OUTPUT) the interpolated time (execution)
        IpoKinVel m_ipoKinVel;              ///< (OUTPUT) interpolated velocity (execution)
        IpoKinAcc m_ipoKinAcc;              ///< (OUTPUT) interpolated acceleration (execution)
        IpoKinJrk m_ipoKinJrk;              ///< (OUTPUT) interpolated jerk (execution)

        // **************** Geometry data **************************
        const GeometryInputLength* m_wayGeometry {};              ///< (INPUT) interpolated length as input parameter of the geometry JobList.
        KinematicsPos m_ipoPos;                                   ///< (OUTPUT) the interpolated kinematics position in ACS (execution)
        const job::PathType m_geoPathType {job::PathType::ASYNC}; ///< (OUTPUT) path type of the job
      };
    }
  }
}
