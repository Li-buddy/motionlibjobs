#pragma once
/// @file
///
/// @brief id manager template definition file.
///
/// @copyright (C) 2018 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>
#include <assert.h>
#include <map>

#include "extension/i_id_manager.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
class TestJobSectionMgr;


// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
namespace core
{
// ---------------------------------------------------------------------------
// Declaration of symbolic constants
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Declaration of macros
// ---------------------------------------------------------------------------
//! This macro prints the given parameter as string.
#define _CLASS_NAME_(x)   (           # x )
//! This macro maps the given parameter to a macro that prints it as string.
#define CLASS_NAME(x)     (_CLASS_NAME_(x))


// ---------------------------------------------------------------------------
// Declaration of data types
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Declaration of classes and structures
// ---------------------------------------------------------------------------

//! @class IDManager
//! This is the ID Manager template.
template< typename ID_TYPE >
class IDManager: public IIDManager< ID_TYPE >
{
  friend class ::TestJobSectionMgr;

public:  // methods
  //! @brief Destructor is default (nothing to do)
  virtual ~IDManager() noexcept = default;

  //! @brief This method returns the class name.
  //!
  //! @return                      Return class name.
  static const char* getClassName(void) { return (CLASS_NAME(IDManager)); }

  bool addID(ID_TYPE id, const char* name) final;

  //! @brief This method returns the id of the given Data Name.
  //!
  //! @param[in]     name      Pointer to the data name
  //! @param[out]    id        Result: the data ID
  //! @return                      true, when the name is known
  bool findID(const char* name, ID_TYPE& id) const final;

  //! @brief This method returns the name of the given id.
  //!
  //! @param[in]     dataID      ID to find the name
  //! @return                    The data name of the given id.
  const char* getName(ID_TYPE dataID) const final;

  //! @brief This method returns the whole map as a string.
  //! @return                    the whole map as a string.
  std::string toString() const override final;

protected:
  //! @brief get reading access to the typemap
  //! @return reading access to the typemap
  const std::map<const std::string, ID_TYPE>& getTypeMap() const { return m_typeMap; }

private:
  //! @brief hold the already defined ids (sorted by names), this is the master!
  std::map<const std::string, ID_TYPE> m_typeMap;

  //! @brief hold the already defined ids (sorted by IDs)
  std::map<ID_TYPE, const char*> m_nameMap;
};


// -------------------------------------------------------------------------------
// -------------------------------Implementation----------------------------------
// ------------------------------------------------------------------------------

template< typename ID_TYPE >
bool IDManager< ID_TYPE >::addID(ID_TYPE id, const char* dataName)
{
  auto it = m_nameMap.find(id);
  if (it != m_nameMap.end())
  {
    return false;
  }
  m_typeMap[dataName] = id;
  m_nameMap[id] = dataName;
  return true;
}

template< typename ID_TYPE >
bool IDManager< ID_TYPE >::findID(const char* dataName, ID_TYPE& dataID) const
{
  auto it = m_typeMap.find(dataName);
  if (it != m_typeMap.end())
  {
    dataID = it->second;
    return true;
  }
  //assert(false);
  return false;
}

template< typename ID_TYPE >
const char* IDManager< ID_TYPE >::getName(ID_TYPE dataID) const
{
  auto it = m_nameMap.find(dataID);
  if (it != m_nameMap.end())
  {
    return it->second;
  }
  return nullptr;
}

template< typename ID_TYPE >
std::string IDManager< ID_TYPE >::toString() const
{
  std::string result;
  for (auto& entry : m_typeMap)
  {
    result += std::string(entry.first) + std::string(": ") + std::to_string(static_cast<std::uint32_t>(entry.second)) + std::string("\n");
  }
  return result;
}
}
}
