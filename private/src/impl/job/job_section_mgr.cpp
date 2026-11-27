
// ---------------------------------------------------------------------------
//
//! @file       section_manager.cpp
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
//! File description belongs here:
//! This file is part of the motion library and does...
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_section_mgr.h"

#include <algorithm>
#include <assert.h>
#include <vector>

#include "motion/jobs/defines/job_statusdefs.h"
#include "motion/jobs/defines/job_section_defs.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion::core::job
{

SectionManager *SectionManager::s_manager = nullptr;

SectionManager *SectionManager::getMgr()
{
  if (!s_manager)
  {
    s_manager = new SectionManager();
  }
  return s_manager;
}

JobResult SectionManager::getSeqNr(SectionID secID, std::uint32_t &secSeq) const
{
  if (m_seqNr.empty())
  {
    // no section sequence file has been read
    secSeq = static_cast<std::uint32_t>(secID);
    return JobResult::STS_OK;
  }
  std::uint32_t idx = static_cast<std::uint32_t>(secID);
  if (idx >= m_seqNr.size())
  {
    return JobResult::ERR_SECTION_NOT_FOUND;
  }
  secSeq = m_seqNr[idx];
  if (secSeq == NOT_DEFINED)
  {
    return JobResult::ERR_SECTION_NOT_LISTED;
  }
  return JobResult::STS_OK;
}

JobResult SectionManager::getSectId(std::uint32_t secSeq, SectionID& secId) const
{
  if (m_seqNr.empty())
  {
    // no section sequence file has been read
    secId = secSeq;
    return JobResult::STS_OK;
  }
  auto it = std::find(m_seqNr.begin(), m_seqNr.end(), secSeq);
  if (it == m_seqNr.end())
  {
    secId = 0;
    return JobResult::ERR_SECTION_NOT_LISTED;
  }
  secId = static_cast<SectionID>(std::distance(m_seqNr.begin(), it));
  return JobResult::STS_OK;
}

void SectionManager::registerSection(IJobSection *section)
{
  if (section->m_id != NO_SECTION_FINISHED)
  {
    assert(false);  // section is already registered!
    return;
  }
  // For some reason sections are registered twice in the gcov build :(
  SectionID id;
  if (!findID(section->m_name, id))
  {
    section->m_id = static_cast<std::uint32_t>(m_sectionList.size());
    m_sectionList[section->m_id] = section;
    addID(section->m_id, section->m_name);
  }
  else
  {
    section->m_id = id;
    assert(!addID(section->m_id, section->m_name));  // this should have been registered before
  }
}

IJobSection* SectionManager::findSection(const char* sectionName) const
{
  SectionID secID;
  if (findID(sectionName, secID))
  {
    auto it = m_sectionList.find(secID);
    if (it != m_sectionList.end())
    {
      return it->second;
    }
  }
  return nullptr;
}

IJobSection* SectionManager::findBySeq(SectionSeq seqNr) const
{
  if (m_seqNr.empty())
  {
    // no section sequence file has been read --> sequenceNr == sectionID
    auto it = m_sectionList.find(static_cast<SectionID>(seqNr));
    if (it != m_sectionList.end())
    {
      return it->second;
    }
    return nullptr;
  }

  std::uint32_t idx = 0;
  for (const auto &seq : m_seqNr)
  {
    if (seq == seqNr)
    {
      // idx is the sectionID
      auto it = m_sectionList.find(static_cast<SectionID>(idx));
      if (it != m_sectionList.end())
      {
        return it->second;
      }
      return nullptr;
    }
    ++idx;
  }
  return nullptr;
}

void SectionManager::splitString(const char *input, const char *delimiter, std::vector<std::string> &result)
{
  result.clear();

  std::string work(input);
  std::string splt(delimiter);

  size_t pos = 0;
  while ((pos = work.find(splt)) != std::string::npos) {
    auto token = work.substr(0, pos);
    if (token.length() > 0)
    {
      result.push_back(token);
    }
    work.erase(0, pos + splt.length());
  }
  if (work.length() > 0)
  {
    result.push_back(work);
  }
}

JobResult SectionManager::readSectionSequence(const char *sectNames )
{
  if (!sectNames )
  {
    m_seqNr.clear();
    return JobResult::STS_OK;
  }

  std::vector<std::string> sections;
  splitString( sectNames, "\n", sections);

  return readSectionSequence(sections);
}

JobResult SectionManager::readSectionSequence( const std::vector<std::string> &sectNames )
{
  size_t size = getTypeMap().size();
  m_seqNr = std::vector<std::uint32_t>( size, NOT_DEFINED );
  std::uint32_t counter = 0;
  for (const auto &sectName : sectNames )
  {
    SectionID secID;
    if ( !findID( sectName.c_str(), secID ) )
    {
      // the section name is not known
      return JobResult::ERR_SECTION_NOT_FOUND;
    }
    m_seqNr[ secID ] = counter;
    counter++;
  }
  return JobResult::STS_OK;
}

std::string SectionManager::toString(bool sortBySequence) const
{
  std::vector<Data> data = toDataVec( sortBySequence );
  std::string result;

  for (const auto &str : data)
  {
    std::string seqNr = std::to_string( str.m_seqNr );
    if ( str.m_seqNr == NOT_DEFINED )
    {
      seqNr = "NOT DEFINED";
    }
    result += str.m_name + ": ID=" + std::to_string( str.m_id ) + "  SeqNr=" +  seqNr + "\n";
  }

  return result;
}

std::vector<SectionManager::Data> SectionManager::toDataVec( bool sortBySequence, bool validSeqNr ) const
{
  std::vector<Data> data;

  for ( auto &entry : getTypeMap() )
  {
    Data newData;
    newData.m_name = std::string( entry.first );
    newData.m_id = static_cast<std::uint32_t>( entry.second );

    if ( m_seqNr.empty() )
    {
      newData.m_seqNr = entry.second;
    }
    else
    {
      if ( ( entry.second >= m_seqNr.size() ) || ( m_seqNr[ entry.second ] == NOT_DEFINED ) )
      {
        newData.m_seqNr = NOT_DEFINED;
      }
      else
      {
        newData.m_seqNr = m_seqNr[ entry.second ];
      }
    }

    if ( ( newData.m_seqNr != NOT_DEFINED ) || !validSeqNr )
    {
      data.push_back( newData );
    }
  }

  if ( sortBySequence )
  {
    std::sort( data.begin(), data.end(), []( const Data& lhs, const Data& rhs )
    {
      return lhs.m_seqNr < rhs.m_seqNr;
    } );
  }

  return data;
}

std::vector<std::string> SectionManager::toStringVec( bool sortBySequence, bool validSeqNr ) const
{
  std::vector<Data> data = toDataVec( sortBySequence, validSeqNr );
  std::vector<std::string> strVec;

  for ( const auto& str : data )
  {
    strVec.push_back( str.m_name );
  }

  return strVec;
}

bool SectionManager::isSectionEarlier(SectionID check, SectionID ref) const
{
  std::uint32_t secSeqCheck {};
  std::uint32_t secSeqRef {};
  auto res1 = getSeqNr(check, secSeqCheck);
  auto res2 = getSeqNr(ref, secSeqRef);
  if ((res1 != JobResult::STS_OK) || (res2 != JobResult::STS_OK))
  {
    return false;
  }
  return secSeqCheck < secSeqRef;
}

extern "C" motion::core::job::ISectionManager *getSectionMgr()
{
  return motion::core::job::SectionManager::getMgr();
}

}  // namespace motion::core::job
