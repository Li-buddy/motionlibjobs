#pragma once

#include <vector>
#include "xTST_Test.h"
#include "motion/jobs/job_named_type.h"
#include "motion/jobs/interface/job_object_base.h"
#include "motion/common/interface/i_dia.h"


namespace motion
{
  namespace core
  {
    class IContainer;

    namespace job
    {
      class JobDataHandler;
    }
  }
}

// define some additional data types for the test

//! array for axis positions (just for test)
struct TSTchannelPos
{
  /// @brief Constructor
  TSTchannelPos() {};

  /// @brief Constructor
  /// @param[in]  pos1    pos1
  /// @param[in]  pos2    pos2
  TSTchannelPos(double pos1, double pos2)
  {
    m_pos[0] = pos1;
    m_pos[1] = pos2;
  }

  /// @brief Copy constructor
  /// @param[in]  pos     Source of data
  TSTchannelPos(const TSTchannelPos& pos)
  {
    m_pos[0] = pos.m_pos[0];
    m_pos[1] = pos.m_pos[1];
  }

  //! @brief some test operator
  //! @param[in]  pos   the source
  //! @return some test result
  TSTchannelPos& operator=(const TSTchannelPos& pos)
  {
    m_pos[0] = pos.m_pos[0];
    m_pos[1] = pos.m_pos[1];

    return *this;
  }

  //! @brief some test operator
  //! @param[in]  pos   the source
  //! @return some test result
  TSTchannelPos operator+(const TSTchannelPos& pos) const
  {
    TSTchannelPos output;

    output.m_pos[0] = m_pos[0] + pos.m_pos[0];
    output.m_pos[1] = m_pos[1] + pos.m_pos[1];

    return output;
  }

  //! @brief some test operator
  //! @param[in]  pos   the source
  //! @return some test result
  bool operator==(const TSTchannelPos& pos) const
  {
    if ((pos.m_pos[0] == m_pos[0]) &&
      (pos.m_pos[1] == m_pos[1]))
    {
      return true;
    }
    return false;
  }

  //! the array itself
  double m_pos[2] = {0.0};
};

//! simple struct (just for test)
struct TSTsimpleStruct
{
  std::uint32_t m_someInt;    //!< some integer value
  double m_someDouble;   //!< some double value
  wchar_t m_name[20];    //!< a char array
};

// define named types for the test
DECLARE_JOB_DATA_TYPE(TST_TargetPos, TSTchannelPos);
DECLARE_JOB_DATA_TYPE(TST_PathLength, double);
DECLARE_JOB_DATA_TYPE(TST_CurrentTime, double);
DECLARE_JOB_DATA_TYPE(TST_InterpolatedLength, double);
DECLARE_JOB_DATA_TYPE(TST_InterpolatedVelocity, double);
DECLARE_JOB_DATA_TYPE(TST_InterpolatedPos, TSTchannelPos);
DECLARE_JOB_DATA_TYPE(TST_MetaData, TSTsimpleStruct);


DECLARE_JOB_DATA_TYPE(TST_Mutable, int);


//! @class TestJobDataHandler
//! Test class for the job-data-handler.
class TestJobDataHandler : public xTST_Test2
{
public: // methods

  //! C'tor.
  TestJobDataHandler() = default;

  //! D'tor.
  virtual ~TestJobDataHandler() noexcept = default;

  //! Name of test.
  TEST_DECLARE_NAME("Job.JobDataHandler");

  //! Description of test.
  TEST_DECLARE_DESCRIPTION("Test of job data handler.");

  //! Timeout of test.
  TEST_DECLARE_TIMEOUT_MINUTES(1);

  //! Responsible developer.
  TEST_DECLARE_RESPONSIBLE_EMAIL(EMAIL_TS);

  //! Substitute developer.
  TEST_DECLARE_SUBSTITUTE_EMAIL(EMAIL_RAK);

  //! Entry method for test.
  //!
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT doTest();

private: // methods

  //! @brief simple test1
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT test1();
  //! @brief simple test2
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT test2();
  //! @brief simple test3
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT test3();
  //! @brief simple test4
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT test4();
  //! @brief simple test5
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT test5();

  //! @brief Test accessing several JobData
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT testJobData();

  //! @brief Test mutable JobData
  //! @return       Return value indicating success (>=0) or error (<0).
  HRESULT testMutableJobData();

  //! @brief dump the current content of the job data handler to the output
  //! @param[in] handler   pointer to the job data handler
  void dumpDataHandler(motion::core::job::JobDataHandler *handler);

  //! @brief dump the current content of the job data handler to the output
  //! @param[in] handler   pointer to the job data handler
  void dumpGraph(motion::core::job::JobDataHandler *handler);

private: // data

  const TSTchannelPos m_targetPosition{54.0, 23.0};           //!< Test value for target position.
  const double m_pathLength{17.3};                            //!< Test value for path length.
  const double m_currentTime{0.450};                          //!< Test value for current time.
  const double m_interpolatedLength{0.12345};                 //!< Test value for interpolated length.
  const TSTchannelPos m_interpolatedPosition{24.12, -273.15}; //!< Test value for interpolated position.
  const TSTchannelPos m_offset{10.0, 20.0};                   //!< Test value for position offset.

private: // class defs

  class DummyPath : public motion::core::job::JobObjectBase
  {
  public:
    explicit DummyPath(const xTST_Test *base) : m_base(base), m_targPos(nullptr), m_ipoLength(nullptr) {}
    virtual ~DummyPath() noexcept = default;

    motion::core::job::JobResult registerOutputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult registerInputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) final { return motion::core::job::JobResult::STS_OK; }

    motion::core::IAmCreatable *createNew() const final { return new DummyPath(this->m_base); }
    motion::core::IAmCreatable::IDType getID() const final { return "DummyPath"; }

    void prepareGeometryJob(const double pathLength, const TSTchannelPos& expectedTargetPos);
    void calcIpoPositionJob(const TSTchannelPos& ipoPosition, const double expectedIpoLength);

  private:
    const xTST_Test *m_base{};

    const TST_TargetPos *m_targPos{};
    const TST_InterpolatedLength *m_ipoLength{};

    TST_PathLength m_pathLength{};
    TST_InterpolatedPos m_ipoPos{};
  };

  class DummyIpo : public motion::core::job::JobObjectBase
  {
  public:
    explicit DummyIpo(const xTST_Test *base) : m_base(base), m_pathLength(nullptr), m_time(nullptr) { }
    virtual ~DummyIpo() noexcept = default;

    motion::core::job::JobResult registerOutputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult registerInputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) final { return motion::core::job::JobResult::STS_OK; }

    motion::core::IAmCreatable *createNew() const final { return new DummyIpo(this->m_base); }
    motion::core::IAmCreatable::IDType getID() const final { return "DummyIpo"; }

    void calculateVelocityProfileJob(const double expectedPathLength);
    void executeVelocityProfileJob(const double ipoLength, const double expectedCurrentTime);

  private:
    const xTST_Test *m_base{};

    const TST_PathLength *m_pathLength{};
    const TST_CurrentTime *m_time{};

    TST_InterpolatedLength m_ipoLength{};
  };

  class DummyOffset : public motion::core::job::JobObjectBase
  {
  public:
    explicit DummyOffset(const xTST_Test *base) : m_base(base), m_targPosIn(nullptr) {}
    virtual ~DummyOffset() noexcept = default;

    motion::core::job::JobResult registerOutputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult registerInputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) { return motion::core::job::JobResult::STS_OK; }

    motion::core::IAmCreatable *createNew() const final { return new DummyOffset(this->m_base); }
    motion::core::IAmCreatable::IDType getID() const final { return "DummyOffset"; }

    void addGeometryOffsetJob(const TSTchannelPos& offset, const TSTchannelPos& expectedTargetPos);

  private:
    const xTST_Test *m_base{};

    const TST_TargetPos *m_targPosIn{};

    TST_TargetPos m_targPosOut{};
  };

  class DummySender : public motion::core::job::JobObjectBase
  {
  public:
    explicit DummySender(const xTST_Test *base) : m_base(base), m_targPos(nullptr) {}
    virtual ~DummySender() noexcept = default;

    motion::core::job::JobResult registerOutputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult registerInputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) final { return motion::core::job::JobResult::STS_OK; }

    motion::core::IAmCreatable *createNew() const final { return new DummySender(this->m_base); }
    motion::core::IAmCreatable::IDType getID() const final { return "DummySender"; }

    void sendSignalJob(const TSTchannelPos& expectedTargetPos);

  private:
    const xTST_Test *m_base{};

    const TST_TargetPos *m_targPos{};
  };

  class ErrorPath : public motion::core::job::JobObjectBase
  {
  public:
    explicit ErrorPath(const xTST_Test *base) : m_base(base), m_targPos(nullptr), m_ipoLength(nullptr) {}
    virtual ~ErrorPath() noexcept = default;

    motion::core::job::JobResult registerOutputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult registerInputs(motion::core::job::IJobDataHandler *handler) final;
    motion::core::job::JobResult addJobsToJoblist(motion::core::job::IJobList* /*jobList*/, motion::core::job::JobListTypes /*jobListType*/) final { return motion::core::job::JobResult::STS_OK; }

    motion::core::IAmCreatable *createNew() const final { return new ErrorPath(this->m_base); }
    motion::core::IAmCreatable::IDType getID() const final { return "ErrorPath"; }

    void job1(const double pathLength, const TSTchannelPos& expectedTargetPos);
    void job2(const TSTchannelPos& ipoPosition, const double expectedIpoLength);

  private:
    const xTST_Test *m_base{};

    const TST_TargetPos *m_targPos{};
    const TST_InterpolatedLength *m_ipoLength{};

    TST_PathLength m_pathLength{};
    TST_InterpolatedPos m_ipoPos{};
  };

};


