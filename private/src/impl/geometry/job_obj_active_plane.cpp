
/// @file
///
/// This file is part of the motion library and implements the JobObject for the active plane (for kinematics command option).
///
/// SPDX-FileCopyrightText: Copyright (C) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_active_plane.h"
#include "motion/jobs/defines/job_section_defs.h"
#include "motion/jobs/interface/i_geometry_read.h"
#include "motion/common/debug_trace.h"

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
// Name Spaces
// ---------------------------------------------------------------------------

using namespace motion::core::job;
using namespace motion::core;

// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

JobResult JobObjActivePlane::addJobsToJoblist(IJobList* jobList, JobListTypes /*jobListType*/)
{
  return !jobList ? JobResult::ERR_INVALID_POINTER : JobResult::ERR_JOBLIST_IS_EMPTY;   // we don't have any jobs
}

JobResult JobObjActivePlane::registerOutputs(IJobDataHandler* handler)
{
  m_actPlaneIf.set(this);
  return !handler ? JobResult::ERR_INVALID_POINTER :
    IActivePlanePtr::registerPublish(handler, &SectionNameList::g_cmdData, "JobObjActivePlane::registerOutputs()", &m_actPlaneIf);
}

JobResult JobObjActivePlane::registerInputs(IJobDataHandler* handler)
{
  if (!handler)
  {
    return JobResult::ERR_INVALID_POINTER;
  }

  const IGeometryReadPtr* iGeoIf {};
  auto res = IGeometryReadPtr::registerRead(handler, &SectionNameList::g_cmdData, SectionMatchMode::MATCH_SECTION_EXACT, "JobObjActivePlane::registerInputs()", iGeoIf);
  if (iGeoIf)
  {
    m_iGeoIf = iGeoIf->get();
  }
  return res;
}

IAmCreatable* JobObjActivePlane::createNew() const
{
  return new JobObjActivePlane();
}

IAmCreatable::IDType JobObjActivePlane::getID() const
{
  return "motion::core::job::JobObjActivePlane";
}

std::string JobObjActivePlane::getJobString() const
{
  return std::string("activePlane(") + cmd::activePlaneToString(m_cmdData.get().m_plane) + ")";
}

JobResult JobObjActivePlane::setJobData(const IContainer* optValues)
{
  auto param = cmd::OptActivePlaneData::safeCast(optValues);
  if (!param)
  {
    return JobResult::ERR_INVALID_PARAMETER;
  }

  m_cmdData.set(param->get());
  return JobResult::STS_OK;
}

const IContainer* JobObjActivePlane::getJobData() const
{
  return &m_cmdData;
}

cmd::PositionT JobObjActivePlane::getPlaneCoordFromPos3(const cmd::PositionT& posPCS) const
{
  auto idx = getPlaneCoordIdx();
  return {UNSET_IDX != idx[0] ? posPCS[idx[0]] : 0.0,
          UNSET_IDX != idx[1] ? posPCS[idx[1]] : 0.0,
          UNSET_IDX != idx[2] ? posPCS[idx[2]] : 0.0};
}

cmd::Position2DT JobObjActivePlane::getPlaneCoordFromPos2(const cmd::PositionT& posPCS) const
{
  auto idx = getPlaneCoordIdx();
  return {UNSET_IDX != idx[0] ? posPCS[idx[0]] : 0.0,
          UNSET_IDX != idx[1] ? posPCS[idx[1]] : 0.0};
}

std::array<std::uint8_t, MAX_POS_CRDS> JobObjActivePlane::getCoordIdxInternal() const
{
  switch (m_cmdData.get().m_plane)
  {
    case cmd::ActivePlane::XY_PLANE: return {0, 1, 2};
    case cmd::ActivePlane::YZ_PLANE: return {1, 2, 0};
    case cmd::ActivePlane::ZX_PLANE: return {2, 0, 1};
    default:
      break;
  }
  MOTION_CORE_TRACE_ERROR("Invalid active plane %u! Return (0,1,2) as index!", m_cmdData.get());
  return {0, 1, 2};
}

std::array<std::uint8_t, MAX_POS_CRDS> JobObjActivePlane::getPlaneCoordIdx() const
{
  auto allIdx = getCoordIdxInternal();
  for (std::uint8_t idx = 0; idx < MAX_POS_CRDS; ++idx)
  {
    if (!isPlaneCoordAvailable(allIdx[idx]))
    {
      allIdx[idx] = UNSET_IDX;
    }
  }

  return allIdx;
}

double JobObjActivePlane::getPlaneCoordFromPos(const cmd::PositionT& posPCS, cmd::ActivePlaneCoordIdx idx) const
{
  std::uint32_t getIdx = getPlaneCoordIdx(idx);
  return UNSET_IDX != getIdx ? posPCS[getIdx] : 0.0;
}

std::uint8_t JobObjActivePlane::getPlaneCoordIdx(cmd::ActivePlaneCoordIdx idx) const
{
  if (idx > cmd::ActivePlaneCoordIdx::PERPENDICULAR_COORD)
  {
    MOTION_CORE_TRACE_ERROR("Invalid active plane index %u requested! Return 0 as index!", idx);
    return UNSET_IDX;
  }
  auto allIdx = getPlaneCoordIdx();
  return allIdx[static_cast<std::uint32_t>(idx)];
}

std::uint8_t JobObjActivePlane::getCoordIdxInternal(cmd::ActivePlaneCoordIdx idx) const
{
  switch (m_cmdData.get().m_plane)
  {
    case cmd::ActivePlane::XY_PLANE:
    case cmd::ActivePlane::UNDEF:
      switch (idx)
      {
        case cmd::ActivePlaneCoordIdx::PRIMARY_COORD:       return 0;
        case cmd::ActivePlaneCoordIdx::SECONDARY_COORD:     return 1;
        case cmd::ActivePlaneCoordIdx::PERPENDICULAR_COORD: return 2;
      }
      break;

    case cmd::ActivePlane::YZ_PLANE:
      switch (idx)
      {
        case cmd::ActivePlaneCoordIdx::PRIMARY_COORD:       return 1;
        case cmd::ActivePlaneCoordIdx::SECONDARY_COORD:     return 2;
        case cmd::ActivePlaneCoordIdx::PERPENDICULAR_COORD: return 0;
      }
      break;

    case cmd::ActivePlane::ZX_PLANE:
      switch (idx)
      {
        case cmd::ActivePlaneCoordIdx::PRIMARY_COORD:       return 2;
        case cmd::ActivePlaneCoordIdx::SECONDARY_COORD:     return 0;
        case cmd::ActivePlaneCoordIdx::PERPENDICULAR_COORD: return 1;
      }
      break;
  }

  MOTION_CORE_TRACE_ERROR("Invalid active plane index %u requested! Return 0 as index!", idx);
  return 0;
}

bool JobObjActivePlane::isPlaneCoordAvailable(std::uint8_t idx) const
{
  return m_iGeoIf ? posCapHasCoord(m_iGeoIf->getKinPoseInfo().m_posCap, 1u << idx) : false;
}

bool JobObjActivePlane::isPlaneCoordAvailable(cmd::ActivePlaneCoordIdx idx) const
{
  if (idx > cmd::ActivePlaneCoordIdx::PERPENDICULAR_COORD)
  {
    MOTION_CORE_TRACE_ERROR("Invalid active plane index %u requested! Return false!", idx);
    return false;
  }

  std::uint8_t crdIdx {getCoordIdxInternal(idx)};
  return isPlaneCoordAvailable(crdIdx);
}

void JobObjActivePlane::setPosFromPlaneCoord3(const cmd::PositionT& newCoords, cmd::PositionT& posPCS) const
{
  auto allIdx = getPlaneCoordIdx();
  auto idxIt = allIdx.begin();
  for (const auto& newValue : newCoords)
  {
    if (UNSET_IDX != *idxIt)
    {
      posPCS[*idxIt] = newValue;
    }
    ++idxIt;
  }
}

void JobObjActivePlane::setPosFromPlaneCoord2(const cmd::Position2DT& newCoords, cmd::PositionT& posPCS) const
{
  auto allIdx = getPlaneCoordIdx();
  for (std::uint32_t i = 0; i < 2; ++i)
  {
    if (UNSET_IDX != allIdx[i])
    {
      posPCS[allIdx[i]] = newCoords[i];
    }
  }
}
