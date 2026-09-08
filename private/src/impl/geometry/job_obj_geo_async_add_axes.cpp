
/// @file
///
/// This file is part of the motion library and implements the job object
/// for asynchronous geometry additional axes.
///
/// @copyright (C) 2022 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.
///
///  


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "job_obj_geo_async_add_axes.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::core::job;

// ---------------------------------------------------------------------------
// Declaration of constants
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Forward function references
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Class implementation
// ---------------------------------------------------------------------------

// ***********************************************************************
//   Implementation of IAmCreatable interface
// ***********************************************************************

motion::core::IAmCreatable* JobObjGeoAsyncAddAxes::createNew() const
{
  return new JobObjGeoAsyncAddAxes();
}


motion::core::IAmCreatable::IDType JobObjGeoAsyncAddAxes::getID() const
{
  return "motion::core::job::JobObjGeoAsyncAddAxes";
}


// ***********************************************************************
//   Implementation of IGeoAddAxes interface
// ***********************************************************************

motion::core::job::GeoAddAxesPathType JobObjGeoAsyncAddAxes::getGeoAddAxesPathType() const
{
  return m_geoAddAxesPathType;
}
