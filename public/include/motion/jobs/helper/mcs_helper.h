#pragma once

/// @file
///
/// This file is part of the motion library and defines a helper for the job object MCS.
/// It can be used, to implement unit tests, that use a joint transformation.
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

#include <memory>

#include "motion/base/interface/i_obj_factory.h"
#include "motion/jobs/interface/i_job_datahandler.h"
#include "motion/jobs/interface/i_job_list.h"
#include "motion/jobs/interface/i_job_object.h"
#include "motion/jobs/defines/job_data_defs.h"

#include "motion/core/extension/i_obj_kin.h"

// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------

#ifndef _HRESULT_DEFINED
#define _HRESULT_DEFINED
typedef long HRESULT;
#endif // !_HRESULT_DEFINED


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

namespace motion::core
{
  class IObjKin;
}
  


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace test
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
  // Forward references
  // ---------------------------------------------------------------------------

  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------

  /// @brief This is the job object class for the feedGroup functionality.
  ///
  /// Purpose: Use this helper in your unit test of a JobObject, when you want a JointTrafo active.
  ///
  /// Usage: Just create the helper for each test case. Provide kinematics object, JobDataHandler and JobLists
  ///        in the constructor.
  ///        Then call "initAll(JntTrafoType jntTrafoType)". This will instanciate a JobObject MCS, register a
  ///        joint trafo mockup and set all data for the JobObject MCS. The JobObject MCS will register its jobs
  ///        in the JobLists. Dummy data is put into the MasterObject of the kinematics. You can select the type
  ///        of the joint trafo with the parameter in "initAll".
  ///        Then, you can simply call the JobLists and all the MCS jobs are executed.
  ///
  /// Joint trafo data:
  ///        XYZ axes (linear) are in the axes array at index 13,14,15
  ///        Ori axes (rotational) are in the axes array at index 10,11,12
  ///        Add axis 1 (linear) is in the axes array at index 8
  ///        Add axis 2 (rotational) is in the axes array at index 9
  ///
  ///        Forward trafo: multiply the axis values with 10
  ///        Axis zero point offsets are {{"X", 100}, {"Y", 100}, {"Z", 100}, {"O1", 1}, {"O2", 1}, {"O3", 1}, {"Add1", 200}, {"Add2", 200}}.
  /// 
  class MCSHelper
  {
  public: // types

    /// @brief select, which axes are part of the joint transformation
    enum class JntTrafoType
    {
      XYZ,              ///< only have Cartesian coordinates
      XYZ_ORI,          ///< have Cartesian coordinates and Euler angles
    };

  public: // methods

    /// @brief Constructor with external data.
    /// When your unit test already have objects for the kinematics or the JobLists, then you should use them here too. Just provide pointers to these objects in the constructor call.
    /// All objects, that are not given here, are created internally and free'd with the destructor.
    /// @param[in] kinObj         kinematics object (IMPORTANT! must contain the MockObjMaster object)
    /// @param[in] jdh            JobDataHandler
    /// @param[in] prepJL         Preparation JobList
    /// @param[in] geoJL          Geometry JobList
    /// @param[in] fwdTrafoJL     Forward trafo JobList
    /// @param[in] bwdTrafoJL     Backward trafo JobList
    explicit MCSHelper(::motion::core::IObjKin* kinObj = nullptr, ::motion::core::job::IJobDataHandler* jdh = nullptr,
                       ::motion::core::job::IJobList* prepJL = nullptr, ::motion::core::job::IJobList* geoJL = nullptr,
                       ::motion::core::job::IJobList* fwdTrafoJL = nullptr, ::motion::core::job::IJobList* bwdTrafoJL = nullptr);
    /// @brief Destructor.
    virtual ~MCSHelper() noexcept;

    /// delete unwanted Copy Constructor.
    MCSHelper(const MCSHelper&) = delete;
    /// delete unwanted assignment Constructor.
    MCSHelper& operator=(MCSHelper const&) = delete;

    /// @brief Init the JobObject MCS and all internal data
    /// @param[in] jntTrafoType    type of the joint trafo
    /// @return success or error
    HRESULT initAll(JntTrafoType jntTrafoType);


    //------------------------------ sub calls of "initAll(JntTrafoType jntTrafoType)" ----------------------

    /// @brief Register the joint trafo in the object factory
    /// @return success or error
    HRESULT registerJntTrafo();

    /// @brief Set the parameters of the MCS JobObject
    /// @param[in] jntTrafoType    type of the joint trafo
    /// @return success or error
    HRESULT setMCSParameter(JntTrafoType jntTrafoType);

    /// @brief Call registerInputs of the MCS JobObject
    /// @return success or error
    HRESULT registerInputs();

    /// @brief Call registerOutputs of the MCS JobObject
    /// @return success or error
    HRESULT registerOutputs();

    /// @brief Call addJobsToJoblist of the MCS JobObject
    /// @return success or error
    HRESULT addJobsToJoblist();

  public: // data
    ::motion::core::job::IJobList* m_prepJLuse {};          ///< pointer to the preparation JobList to be used
    ::motion::core::job::IJobList* m_geoJLuse {};           ///< pointer to the geometry JobList to be used
    ::motion::core::job::IJobList* m_fwdTrafoJLuse {};      ///< pointer to the forward trafo JobList to be used
    ::motion::core::job::IJobList* m_bwdTrafoJLuse {};      ///< pointer to the forward trafo JobList to be used
    ::motion::core::job::IJobDataHandler* m_jdhUse {};      ///< pointer to the JobDataHandler to be used
    ::motion::core::IObjKin* m_kinObjUse {};                ///< pointer to the kinematics object to be used

    ::motion::core::KinematicsPos m_kinPosGeo {};               ///< job data for the geometry JobList, that is used as input
    ::motion::core::KinStartPos m_kinStartPos {};               ///< job data, that is used to initialize the JobObject MCS, when the command is init

  private: // data
    ::motion::core::JointTrafoCapabilities m_capabilities {};   ///< joint trafo capabilities (required by the JobObject MCS)
    ::motion::core::IObjPtr m_objPtr {};                        ///< job data for the motion object
    ::motion::core::ObjKinData m_kinData {};                    ///< job data for the kinematics data

    std::unique_ptr<::motion::core::job::IJobList> m_prepJL {};         ///< own preparation JobList
    std::unique_ptr<::motion::core::job::IJobList> m_geoJL {};          ///< own geometry JobList
    std::unique_ptr<::motion::core::job::IJobList> m_fwdTrafoJL {};     ///< own forward trafo JobList
    std::unique_ptr<::motion::core::job::IJobList> m_bwdTrafoJL {};     ///< own forward trafo JobList
    std::unique_ptr<::motion::core::job::IJobDataHandler> m_jdh {};     ///< own JobDataHandler
    std::unique_ptr<::motion::core::IObjKin> m_kinObj {};               ///< own kinematics object
    std::unique_ptr<::motion::core::job::IJobObject> m_mcsJO {};        ///< own JobObject MCS
    std::unique_ptr<::motion::core::IObjFactory> m_objFact {};          ///< own object factory
  };
}
