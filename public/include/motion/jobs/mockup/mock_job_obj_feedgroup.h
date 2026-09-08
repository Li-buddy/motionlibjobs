#pragma once

/// @file
///
/// This file is part of the motion library and implements a mockup for the job object feedgroup.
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
#include "motion/jobs/interface/i_job_feedgroup.h"
#include "motion/jobs/mockup/mock_job_object.h"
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
  ///Return value identifier for the mockup of the job object feedgroup
  enum class RetValJOFeedGroupIdentifier : std::uint32_t
  {
    STRIP_KIN_POSE,                   ///< ID of return value for stripKinPose
    CHECK_PART_OF_FEEDGROUP,          ///< ID of return value for checkPartOfFeedGroup
    COUNT                             ///< number of entries here
  };
  // ---------------------------------------------------------------------------
  // Forward references
  // ---------------------------------------------------------------------------

  // ---------------------------------------------------------------------------
  // Declaration of classes and structures
  // ---------------------------------------------------------------------------
  /// This is the mockup for job object feedGroup
  class MockJOFeedGroup: public motion::core::job::IJobObjFeedGroup, public test::MockJobObject
  {
  public: // methods

    /// @brief Constructor
    MockJOFeedGroup(): MockJobObject()
    {
      m_jobObjectID = "test::MockJOFeedGroup";
    }

    /// @brief Destructor
    virtual ~MockJOFeedGroup() noexcept = default;

    motion::core::IAmCreatable* createNew() const override { return new MockJOFeedGroup(); }

    virtual motion::core::job::JobResult stripKinPose(motion::core::cmd::KinPose& /*kinPose*/) override
    {
      return m_returnResults[static_cast<std::uint32_t> (RetValJOFeedGroupIdentifier::STRIP_KIN_POSE)];
    };

    /// @brief set a kinematic pose which is used as out data by stripKinPose().
    /// @param[in]  kinPose    Position values
    virtual void setKinPose(const ::motion::core::cmd::KinPose& kinPose)
    {
      m_kinPose = kinPose;
    };

    virtual motion::core::job::JobResult checkPartOfFeedGroup(bool& isPart, motion::core::job::KinPoseSubset const /*subset*/) const override
    {
      isPart = m_isPart;
      return m_returnResults[static_cast<std::uint32_t> (RetValJOFeedGroupIdentifier::CHECK_PART_OF_FEEDGROUP)];
    }

    /// @brief set the value isPart (bool) which is used as out data by checkPartOfFeedGroup().
    /// @param[in]  isPart   out data by checkPartOfFeedGroup()
    virtual void setIsPart(const bool isPart)
    {
      m_isPart = isPart;
    };

    virtual motion::core::job::JobResult overwriteFeedGroup(::motion::core::cfg::FeedGroup /*feedGroup*/) override
    { return motion::core::job::JobResult::STS_OK; }

    virtual motion::core::job::JobResult addToFeedGroup(::motion::core::job::KinPoseSubset /*addSubset*/) override
    { return motion::core::job::JobResult::STS_OK; }

    /// @brief set a kinematic pose info which is used as out data by mergeFeedGroupToKinPoseInfo().
    /// @param[in]  kinPose    Position values
    virtual void setKinPoseInfo(const ::motion::core::cmd::KinPoseInfo& kinPoseInfo)
    {
      m_kinPoseInfo = kinPoseInfo;
    };

    virtual motion::core::job::JobResult mergeFeedGroupToKinPoseInfo(::motion::core::cmd::KinPoseInfo& kinPoseInfo) const override
    {
      kinPoseInfo = m_kinPoseInfo;
      return motion::core::job::JobResult::STS_OK;
    }

    /// @brief set a new return value for the given job object feedGroup method
    /// @param[in]  returnID      select the method, that should get a new return value
    /// @param[in]  returnValue   the new return value
    void setReturnValue(RetValJOFeedGroupIdentifier returnID, motion::core::job::JobResult returnValue)
    {
      if (returnID < RetValJOFeedGroupIdentifier::COUNT)
      {
        m_returnResults[static_cast<std::uint32_t> (returnID)] = returnValue;
      }
    }

    virtual void setFlagExtendedFG(bool flag) override
    {
      m_flagExtendedFG = flag;
    }

    virtual bool getFlagExtendedFG() const override
    {
      return m_flagExtendedFG;
    }

    virtual void setFactorExtendedFG(double factor) override
    {
      m_factorExtendedFG = factor;
    }

    virtual double getFactorExtendedFG() const override
    {
      return m_factorExtendedFG;
    }

    ///// @brief set a new return value for the given method
    ///// @param[in]  returnID      select the method, that should get a new return value
    ///// @param[in]  returnValue   the new return value
    //void setReturnValue(ReturnValueIdentifier returnID, motion::core::job::JobResult returnValue)
    //{
    //  this->MockJobObject::setReturnValue(returnID, returnValue);
    //}

  private:
    motion::core::cmd::KinPose m_kinPose {};                          ///< kin pose which is written to the out parameter by stripKinPose()
    motion::core::cmd::KinPoseInfo m_kinPoseInfo {};                  ///< kin pose info which is written to the out parameter by mergeFeedGroupToKinPoseInfo()
    bool m_isPart {};                                                 ///< is part (bool) which is written to the out parameter by checkPartOfFeedGroup()
    motion::core::job::JobResult m_returnResults[static_cast<std::size_t>(RetValJOFeedGroupIdentifier::COUNT)] {motion::core::job::JobResult::STS_OK};   ///< Return values of job object feedGroup methods
    bool m_flagExtendedFG {false};                      ///< flag if the FeedGroup was extended because of no movement at orig FG
    double m_factorExtendedFG {1.0};                    ///< factor between orig and extended FG resulting ipoWays (is used to increase dynamics)
  };
}
