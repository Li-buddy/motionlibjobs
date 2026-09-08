#pragma once

// ---------------------------------------------------------------------------
//
//! @file       obj_register.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2019
//
// ---------------------------------------------------------------------------
//
//! This header file is part of the motion library and implements the interface
//! of the objects registration in the creatable object factory.
//
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/base/interface/i_obj_factory.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------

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
    
    //! @class ObjRegister
    //! This is the objects registration in the creatable object factory.
    class ObjRegister
    {    
    public: // methods
    
      //! @brief Destructor
      virtual ~ObjRegister() noexcept = default;

      //! @brief Register all objects in the creatable object factory
      //! @param[in]   factory   pointer to the object factory
      //! @return  Success or error code.
      static motion::core::ObjFactoryResult registerAllObj(motion::core::IObjFactory *factory );

    private:

      //! @brief simple struct to contain object data
      struct SingleObj
      {
        motion::core::IAmCreatable* m_objPtr;     //!< pointer to the object
        motion::core::ObjFactoryType m_type;      //!< type of the object
      };

    };
  }
}
