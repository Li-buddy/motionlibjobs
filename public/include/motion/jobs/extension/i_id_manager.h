#pragma once

// ---------------------------------------------------------------------------
//
//! @file       i_id_manager.h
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
//! This file is part of the motion library and defines the interface of the
//! ID manager.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <string>

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {


    // ---------------------------------------------------------------------------
    // Declaration of classes and structures
    // ---------------------------------------------------------------------------

    //! @class IIDManager
    //! This is the interface of the ID Manager template.
    template< typename ID_TYPE >
    class IIDManager
    {
    public: // methods
      //! @brief Destructor is default (nothing to do)
      virtual ~IIDManager() noexcept = default;

      //! @brief Store the given id and its name.
      //!
      //! @param[in]  id    Unique identifier representing the name.
      //! @param[in]  name  Unique name of a datatype.
      //!
      //! @retval true    The id and dataName are unique.
      //! @retval false   Failed to add the ID.
      virtual bool addID(ID_TYPE id, const char* name) = 0;

      //! @brief This method returns the id of the given Name.
      //!
      //! @param[in]     name      Pointer to the name
      //! @param[out]    id        Result: the ID
      //! @return                  true, when the name is known
      virtual bool findID(const char *name, ID_TYPE &id) const = 0;

      //! @brief This method returns the name of the given id.
      //!
      //! @param[in]     id      ID to find the name
      //! @return                The name of the given id.
      virtual const char *getName(ID_TYPE id) const = 0;

      //! @brief This method returns the whole map as a string.
      //! @return                    the whole map as a string.
      virtual std::string toString() const = 0;
    };



  }
}
