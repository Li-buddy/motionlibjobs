#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <map>
#include <functional>
#include "motion/base/types/i_named_type.h"


#ifndef _HRESULT_DEFINED
#define _HRESULT_DEFINED
typedef long HRESULT;
#endif // !_HRESULT_DEFINED


// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

class xTST_Test;
namespace motion
{
  namespace core
  {
    class IContainer;

    namespace job
    {
      class IJobDataHandler;
      class IJobObject;
      enum class JobListTypes: std::uint32_t;
      enum class JobResult : std::uint32_t;
    }
  }
}


namespace test
{
  /// @brief Defines a single test case for registering jobs in a JobList (call of method addJobsToJoblist() of a JobObject)
  struct JobListTestData
  {
    ::motion::core::job::JobListTypes m_type;   ///< type of the JobList for the test case
    ::motion::core::job::JobResult m_expRes;    ///< expected result of the addJobsToJoblist() call with the defined JobListType
  };


  //! @brief Helper functions for job-data (based on JobDataHandler).
  class JobDataHelper
  {
  public: // data
    //! @brief defines the type of the job members, that are put into the job list
    typedef std::function<std::string(const motion::core::IContainer *)> Container2String;


  public: // methods
    //! @brief destructor
    virtual ~JobDataHelper() noexcept = default;

    /// @brief Run several simple test cases for the addJobsToJoblist() method of a JobObject
    /// @param[in]  test              test class, for log and error outputs
    /// @param[in]  jobObject         JobObject, to be tested
    /// @param[in]  testCases         test cases, that define, in which JobList, what result is expected
    /// @return success or error
    static HRESULT testAddJobsToJoblist(xTST_Test* test, ::motion::core::job::IJobObject& jobObject, const std::vector<JobListTestData>& testCases);

    //! @brief dump the current content of the job data handler
    //! @param[in] handler   pointer to the job data handler
    //! @param[in] cont2Str  handler for container data
    //! @return    the dump as string
    static std::string dumpDataHandler(motion::core::job::IJobDataHandler *handler, Container2String cont2Str=nullptr);

    //! @brief get the content of a container as string (only implemented for the TST_* data types)
    //! @param[in] container   pointer to the job data container
    //! @param[in] cont2Str  handler for container data
    //! @return    the data as string
    static std::string toString(const motion::core::IContainer *container, Container2String cont2Str = nullptr);

    //! @brief dump the current content of the job data handler as dot graph
    //! @param[in] handler   pointer to the job data handler
    //! @param[in] cont2Str  handler for container data
    //! @return    the dump as dot graph
    static std::string dumpGraph(motion::core::job::IJobDataHandler *handler, Container2String cont2Str = nullptr);

  private:
    //! @brief Save the links from a consumer to a producer here
    struct Link
    {
      std::string m_srcNodeName;    //!< node name of the output node
      std::uint32_t m_containerIdx;      //!< index of the container in the output node
    };

    //! @brief Save every node of the graph here
    struct Node
    {
      std::string m_name;           //!< name of the input/output function
      std::string m_section;        //!< section of the node (input/output)
      std::uint32_t m_sectSequ;          //!< section sequence number
      std::string m_nodeName;       //!< name of the node (id in dot output)
      std::vector<Link> m_inputs;   //!< all inputs of this node
      std::vector<const motion::core::IContainer *> m_outputs; //!< all outputs of this node
      bool operator < (const Node& other) const   //!< operator for sorting by sequence number
      {
        return (m_sectSequ < other.m_sectSequ);
      }
    };


    //! @brief internal function to create the dot string for the graph
    static std::string createGraph(const std::vector<Node> &allNodes, const std::map<std::uint32_t, std::string> &sections, Container2String cont2Str);
  };

}
