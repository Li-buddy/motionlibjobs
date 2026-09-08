// ---------------------------------------------------------------------------
//
//! @file       ext_dep_mgr.cpp
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2020
//
// ---------------------------------------------------------------------------
//
//! This file implements the frame for external dependency pointer injection
//! from the motion.core bundle into this library.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_obj_factory.h"

#include "motion/jobs/ext_dep_mgr.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
using namespace motion::jobs;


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

ExtDepMgr* ExtDepMgr::getInstance()
{
  static ExtDepMgr m_instance;    //!< holds the single instance and is destroyed by compiler
  return &m_instance;
}

void ExtDepMgr::setObjectManager(motion::core::obj_manager::IObjectManager *objManager)
{
  m_objManager = objManager;
}

motion::core::obj_manager::IObjectManager *ExtDepMgr::getObjectManager() const
{
  return m_objManager;
}

void ExtDepMgr::setObjFactory(motion::core::IObjFactory* objFactory)
{
  m_objFactory = objFactory;
}

motion::core::IObjFactory* ExtDepMgr::getObjFactory() const
{
  return m_objFactory;
}

void ExtDepMgr::setPreparationTrigger(const std::function<void()>& triggerFunc)
{
  m_triggerPreparationFunc = triggerFunc;
}

std::function<void()> ExtDepMgr::getPreparationTrigger() const
{
  return m_triggerPreparationFunc;
}

void ExtDepMgr::setSysCfg(motion::core::cfg::SysFlatConfig* sysCfg)
{
  m_sysCfg = sysCfg;
}

motion::core::cfg::SysFlatConfig* ExtDepMgr::getSysCfg() const
{
  return m_sysCfg;
}
