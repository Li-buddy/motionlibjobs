#include "stdafx.h"
#include "xTST_Test.h"
#include <algorithm>

#include "motion/jobs/helper/jobdata_helper.h"

#include "job/job_section_mgr.h"
#include "job/job_datahandler.h"
#include "job/job_data_id_mgr.h"
#include "motion/jobs/defines/job_defs.h"
#include "motion/jobs/defines/job_data_defs.h"
#include "motion/test/result_helper.h"
#include "motion/test/string_helper.h"
#include "mockup_pool.h"

using namespace test;
using namespace motion::core::job;

namespace safefmt
{
  // safe sprintf
  template< class ...Args >
  std::string sprintf(const char *fmt, Args && ...args)
  {
    int size = snprintf(nullptr, 0, fmt, args...);
    std::string res;
    res.resize(size);
    snprintf(&res[0], size + 1, fmt, args...);
    return res;
  }

}

HRESULT JobDataHelper::testAddJobsToJoblist(xTST_Test* test, IJobObject& jobObject, const std::vector<JobListTestData>& testCases)
{
  test->log(L"\nDo some tests with addJobsToJoblist()...");

  HRESULT sumRes = S_OK;

  test->log(L"\n\tcall with nullptr jobList ...");
  JobResult res = jobObject.addJobsToJoblist(nullptr, JobListTypes::JOB_JOBLISTTYPE_PREPARATION);
  LOG_TEST_RESULT_BASE(test, res, L"joblist should return an error.", JobResult::ERR_INVALID_POINTER);
  if (res != JobResult::ERR_INVALID_POINTER) sumRes = E_FAIL;

  MockJobList jobList;
  test->log(L"\n\tcall with invalid jobList type ...");
  res = jobObject.addJobsToJoblist(&jobList, static_cast<JobListTypes>(1234));
  LOG_TEST_RESULT_BASE(test, res, L"joblist should return an error.", JobResult::ERR_JOB_NOT_FOUND);
  if (res != JobResult::ERR_JOB_NOT_FOUND) sumRes = E_FAIL;

  for (const auto& testCase : testCases)
  {
    test->log(L"\n\tcall with jobList type %u ...", testCase.m_type);
    res = jobObject.addJobsToJoblist(&jobList, testCase.m_type);
    LOG_TEST_RESULT_BASE(test, res, L"unexpected result from addJobsToJoblist() call.", testCase.m_expRes);
    if (res != testCase.m_expRes) sumRes = E_FAIL;
  }

  return sumRes;
}

std::string JobDataHelper::dumpDataHandler(motion::core::job::IJobDataHandler *hnd, Container2String cont2Str)
{
  motion::core::job::JobDataHandler *handler = static_cast<motion::core::job::JobDataHandler *>(hnd);
  const std::vector<motion::core::job::JobDataHandler::DataEntry> &writerMap = handler->getMap();
  const std::vector<motion::core::job::JobDataHandler::JobDataReaderEntry > &readerMap = handler->getReaders();
  std::string result;

  for (auto &data : writerMap)
  {
    const char *name = motion::core::job::JobDataIDMgr::getInstance()->getName(data.m_dataID);
    result += std::string("  Data ") + std::string(name) + std::string(" (") + std::to_string(data.m_dataID) + std::string("):\n");
    for (auto &section : data.m_sectionsAndContainers)
    {
      const char *sctName = motion::core::job::SectionManager::getMgr()->getName(section.m_mapKey.m_sectionID);
      auto container = JobDataHandler::getConstContainer(section.m_data.m_container);
      result += safefmt::sprintf("    publish in section %s (ID=%u, sequence=%u) container %p  value: %s (written by %s)\n", sctName, section.m_mapKey.m_sectionID,
        section.m_mapKey.m_sequenceNr, container, toString(container, cont2Str).c_str(), section.m_data.m_name);
    }
  }
  result += std::string("\nReader:\n");
  for (auto &reader : readerMap)
  {
    std::uint32_t readerSectSequ;
    const char *readerSctName = motion::core::job::SectionManager::getMgr()->getName(reader.m_readerSectionID);
    motion::core::job::SectionManager::getMgr()->getSeqNr(reader.m_readerSectionID, readerSectSequ);
    std::uint32_t readSectSequ;
    const char* readSctName = motion::core::job::SectionManager::getMgr()->getName(reader.m_readSectionID);
    motion::core::job::SectionManager::getMgr()->getSeqNr(reader.m_readSectionID, readSectSequ);
    result += safefmt::sprintf("  Read in section %s (ID=%u, sequence=%u) container %p (that was published in section %s (ID=%u, sequence=%u)) value: %s (read by %s)\n",
                               readerSctName, reader.m_readerSectionID, readerSectSequ,
                               reader.m_container,
                               readSctName, reader.m_readSectionID, readSectSequ,
                               toString(reader.m_container, cont2Str).c_str(), reader.m_name);
  }

  return result;
}

std::string JobDataHelper::toString(const motion::core::IContainer *container, Container2String cont2Str)
{
  if (cont2Str != nullptr)
  {
    std::string contValue = cont2Str(container);
    if (!contValue.empty())
    {
      return contValue;
    }
  }

  motion::core::DataID data = container->getID();
 
  const char *name = ::motion::core::job::JobDataIDMgr::getInstance( )->getName( data );
  if ( name )
  {
    if ( data == ::motion::core::KinStartPos::getMyID( ) )
    {
      const ::motion::core::KinStartPos *p = static_cast<const ::motion::core::KinStartPos*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ).m_axes[0] ) + "; " + std::to_string( p->get( ).m_axes[1] ) + "; " + std::to_string( p->get( ).m_axes[2] ) + ")";
    }
    if ( data == ::motion::core::cmd::CmdKinPosition::getMyID( ) )
    {
      const ::motion::core::cmd::CmdKinPosition *p = static_cast<const ::motion::core::cmd::CmdKinPosition*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ).m_axes[0] ) + "; " + std::to_string( p->get( ).m_axes[1] ) + "; " + std::to_string( p->get( ).m_axes[2] ) + ")";
    }
    if ( data == ::motion::core::KinematicsPos::getMyID( ) )
    {
      const ::motion::core::KinematicsPos *p = static_cast<const ::motion::core::KinematicsPos*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ).m_axes[0] ) + "; " + std::to_string( p->get( ).m_axes[1] ) + "; " + std::to_string( p->get( ).m_axes[2] ) + ")";
    }
    if ( data == ::motion::core::TargetIpoDistance::getMyID( ) )
    {
      const ::motion::core::TargetIpoDistance *p = static_cast<const ::motion::core::TargetIpoDistance*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ) ) + ")";
    }
    if ( data == ::motion::core::InterpolatedLength::getMyID( ) )
    {
      const ::motion::core::InterpolatedLength *p = static_cast<const ::motion::core::InterpolatedLength*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ) ) + ")";
    }
    if ( data == ::motion::core::IpoKinPos::getMyID( ) )
    {
      const ::motion::core::IpoKinPos *p = static_cast<const ::motion::core::IpoKinPos*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ).m_axes[0] ) + "; " + std::to_string( p->get( ).m_axes[1] ) + "; " + std::to_string( p->get( ).m_axes[2] ) + ")";
    }
    if ( data == ::motion::core::IpoKinVel::getMyID( ) )
    {
      const ::motion::core::IpoKinVel *p = static_cast<const ::motion::core::IpoKinVel*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ) ) + ")";
    }
    if ( data == ::motion::core::IpoKinAcc::getMyID( ) )
    {
      const ::motion::core::IpoKinAcc *p = static_cast<const ::motion::core::IpoKinAcc*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ) ) + ")";
    }
    if ( data == ::motion::core::IpoKinJrk::getMyID( ) )
    {
      const ::motion::core::IpoKinJrk *p = static_cast<const ::motion::core::IpoKinJrk*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ) ) + ")";
    }
    if ( data == ::motion::core::GeometryInputLength::getMyID( ) )
    {
      const ::motion::core::GeometryInputLength *p = static_cast<const ::motion::core::GeometryInputLength*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ) ) + ")";
    }
    if ( data == ::motion::core::BwdTrafoPos::getMyID( ) )
    {
      const ::motion::core::BwdTrafoPos *p = static_cast<const ::motion::core::BwdTrafoPos*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ).m_axes[0] ) + "; " + std::to_string( p->get( ).m_axes[1] ) + "; " + std::to_string( p->get( ).m_axes[2] ) + ")";
    }
    if ( data == ::motion::core::FwdTrafoPos::getMyID( ) )
    {
      const ::motion::core::FwdTrafoPos *p = static_cast<const ::motion::core::FwdTrafoPos*>( container );
      return std::string( name ) + " (" + std::to_string( p->get( ).m_axes[0] ) + "; " + std::to_string( p->get( ).m_axes[1] ) + "; " + std::to_string( p->get( ).m_axes[2] ) + ")";
    }
    return std::string( name ) + std::string( " (??" "?)" );  // Prevent trigraph warning...
  }

  return std::string("Unknown");
}

std::string JobDataHelper::dumpGraph(motion::core::job::IJobDataHandler *hnd, Container2String cont2Str)
{
  motion::core::job::JobDataHandler *handler = static_cast<motion::core::job::JobDataHandler *>(hnd);

  const std::vector<motion::core::job::JobDataHandler::DataEntry>& writerMap = handler->getMap();
  const std::vector<motion::core::job::JobDataHandler::JobDataReaderEntry > &readerMap = handler->getReaders();

  std::vector<Node> allNodes;

  //! @brief Just an additional helper for the sections (sorted by the sequence)
  std::map<std::uint32_t, std::string> sections;

  std::uint32_t cnt = 0;
  // put all writers into the node vector
  for (auto &data : writerMap)
  {
    for (auto &section : data.m_sectionsAndContainers)
    {
      sections[section.m_mapKey.m_sequenceNr] = motion::core::job::SectionManager::getMgr()->getName(section.m_mapKey.m_sectionID);
      Node node;
      node.m_name = section.m_data.m_name;
      node.m_section = motion::core::job::SectionManager::getMgr()->getName(section.m_mapKey.m_sectionID);
      node.m_sectSequ = section.m_mapKey.m_sequenceNr;
      node.m_nodeName = std::string("Node_") + std::to_string(cnt);

      // only insert, if the node was not found already
      auto it = std::find_if(allNodes.begin(), allNodes.end(), [node](const Node & check) { return ((check.m_name == node.m_name) && (check.m_sectSequ == node.m_sectSequ)); });
      if (it == allNodes.end())
      {
        node.m_outputs.push_back(JobDataHandler::getConstContainer(section.m_data.m_container));
        allNodes.push_back(node);
      }
      else
      {
        it->m_outputs.push_back(JobDataHandler::getConstContainer(section.m_data.m_container));
      }
      cnt++;
    }
  }

  // put all readers into the node vector
  for (auto &reader : readerMap)
  {
    std::uint32_t sectSequ;
    motion::core::job::SectionManager::getMgr()->getSeqNr(reader.m_readerSectionID, sectSequ);
    sections[sectSequ] = motion::core::job::SectionManager::getMgr()->getName(reader.m_readerSectionID);
    Node node;
    node.m_name = reader.m_name;
    node.m_section = motion::core::job::SectionManager::getMgr()->getName(reader.m_readerSectionID);
    node.m_sectSequ = sectSequ;
    node.m_nodeName = std::string("Node_") + std::to_string(cnt);

    // check, which data is read
    std::uint32_t readSectSequ;
    motion::core::job::SectionManager::getMgr()->getSeqNr(reader.m_readSectionID, readSectSequ);
    for (const auto& existingNode : allNodes)
    {
      if (existingNode.m_sectSequ == readSectSequ)
      {
        for (std::uint32_t outIdx = 0; outIdx < existingNode.m_outputs.size(); ++outIdx)
        {
          if (reader.m_container->getID() == existingNode.m_outputs[outIdx]->getID())
          {
            Link l;
            l.m_srcNodeName = existingNode.m_nodeName;
            l.m_containerIdx = outIdx;
            node.m_inputs.push_back(l);
            break;
          }
        }
      }
    }
    // only insert, if the node was not found already
    auto it = std::find_if(allNodes.begin(), allNodes.end(), [node](const Node & check) { return ((check.m_name == node.m_name) && (check.m_sectSequ == node.m_sectSequ)); });
    if (it == allNodes.end())
    {
      allNodes.push_back(node);
    }
    else
    {
      for (auto &l : node.m_inputs)
      {
        it->m_inputs.push_back(l);
      }
    }
    cnt++;
  }

  // create the graph from the data vectors
  return createGraph(allNodes, sections, cont2Str);
}

std::string JobDataHelper::createGraph(const std::vector<Node> &allNodes, const std::map<std::uint32_t, std::string> &sections, Container2String cont2Str)
{
  std::string dot =
    "digraph R{\n"
    "\tranksep=.5;\n"
    "\tgraph [resolution=100, fontname=\"Times-roman\", fontcolor=blue, fontsize = 10];\n"
    "\tnode[fontcolor = blue, fontname=\"Times-roman\", fontsize = 9]; \n"
    "\tedge[fontcolor = black, fontname=\"Times-roman\", fontsize = 8];\n";
  std::string sectEdges;

  for (const auto &sect : sections)
  {
    dot += std::string("\n\tSect_") + sect.second + std::string("[label=\"") + sect.second + std::string(" (") + std::to_string(sect.first) + std::string(")\"];");
    if (!sectEdges.empty())
    {
      sectEdges += "->";
    }
    sectEdges += std::string("Sect_") + sect.second;
  }
  dot += std::string("\n\t") + sectEdges;
  for (const auto &node : allNodes)
  {
    dot += std::string("\n\t") + node.m_nodeName + std::string("[shape = record label=\"{") + node.m_name + std::string("|") + node.m_section + std::string("}\"];");
  }
  for (const auto &sect : sections)
  {
    std::string sameRank = std::string("\"") + std::string("Sect_") + sect.second + std::string("\"; ");
    for (const auto &node : allNodes)
    {
      if (node.m_section == sect.second)
      {
        sameRank += node.m_nodeName + std::string("; ");
      }
    }
    dot += std::string("\n\t{ rank = same; ") + sameRank + std::string("}");
  }
  for (auto &node : allNodes)
  {
    for (auto &inp : node.m_inputs)
    {
      auto it = std::find_if(allNodes.begin(), allNodes.end(), [name = inp.m_srcNodeName](const Node & check) { return (check.m_nodeName == name); });
      const std::vector<const motion::core::IContainer *> &outp = it->m_outputs;
      std::string contName = "not set";
      if (outp.size() > inp.m_containerIdx)
      {
        contName = toString(outp[inp.m_containerIdx], cont2Str);
      }
      dot += std::string("\n\t") + inp.m_srcNodeName + std::string(" -> ") + node.m_nodeName + std::string(" [label=\"") + contName + std::string("\"];");
    }
  }

  dot += std::string("\n}");

  return dot;
}
