
#pragma once

// ---------------------------------------------------------------------------
//
//! @file       ext_dep_mgr.h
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
//! This header file serves as a frame for external dependency pointers injected
//! from the motion.core bundle into this library.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <string>
#include <functional>

#include "motion/common/interface/sys_cfg_flat_items.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

namespace motion
{
  namespace core
  {
    class IObjFactory;

    namespace obj_manager
    {
      class IObjectManager;
    }

    namespace cfg
    {
      /// @brief System flat config.
      typedef FlatItemsTemplate<SysCfgFlatItemsEnum, SYS_CFG_FLAT_ITEMS_SIZE> SysFlatConfig;
    }
  }
}
// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace jobs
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

    //! @class ExtDepMgr 
    //! @brief The external dependency manager for injecting external dependencies (such as celix) from motion.core into motion.lib.job 
    class ExtDepMgr
    {
    public:
      //! @brief Get instance of the singleton dependency manager
      //!
      //! ThreadSafe: see https://stackoverflow.com/questions/449436/singleton-instance-declared-as-static-variable-of-getinstance-method-is-it-thre/449823#449823
      //! @return instance of the singleton frame
      static ExtDepMgr *getInstance();

      //! @brief Constructor
      ExtDepMgr() = default;
      //! @brief Destructor
      virtual ~ExtDepMgr() = default;

      //! delete unwanted copy constructor and assignment
      ExtDepMgr(const ExtDepMgr&) = delete;
      ExtDepMgr & operator=(const ExtDepMgr&) = delete;

      //! @brief Set the motion core ObjectManager
      //! @param[in]    objManager    pointer to the motion core ObjectManager
      void setObjectManager(motion::core::obj_manager::IObjectManager *objManager);

      //! @brief Get the motion core ObjectManager
      //! @return the motion core ObjectManager
      motion::core::obj_manager::IObjectManager *getObjectManager() const;

      //! @brief Set the motion core ObjFactory
      //! @param[in]    objFactory    pointer to the motion core ObjFactory
      void setObjFactory(motion::core::IObjFactory* objFactory);

      //! @brief Get the motion core ObjFactory
      //! @return the motion core ObjFactory
      motion::core::IObjFactory* getObjFactory() const;

      /// @brief Set the preparation trigger function
      /// @param[in]    triggerFunc   function pointer to the preparation trigger function
      void setPreparationTrigger(const std::function<void()>& triggerFunc);
     
      /// @brief Get the preparation trigger function
      /// @return function pointer to the preparation trigger function
      std::function<void()> getPreparationTrigger() const;
     
      /// @brief Set the interface for the system configuration.
      /// @param[in]    sysCfg    the interface for the system configuration.
      void setSysCfg(motion::core::cfg::SysFlatConfig* sysCfg);

      /// @brief Get interface for the system configuration.
      /// @return the interface for the system configuration.
      motion::core::cfg::SysFlatConfig* getSysCfg() const;

    private:

      motion::core::obj_manager::IObjectManager *m_objManager{};            //!< object manager
      motion::core::IObjFactory* m_objFactory{};                            //!< object factory
      std::function<void()> m_triggerPreparationFunc {};                    ///< pointer to the preparation trigger function
      motion::core::cfg::SysFlatConfig* m_sysCfg {};                        ///< system configuration
    };
  }
}

