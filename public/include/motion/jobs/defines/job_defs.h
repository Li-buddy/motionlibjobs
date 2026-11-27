#pragma once

// ---------------------------------------------------------------------------
//
//! @file       job_defs.h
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
//! This header file is part of the motion library and contains defines relevant
//! for jobs. Status defines are placed in a separate header file.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include <cstdint>

#include "motion/jobs/defines/job_defs_sdk_full.h"
#include  "motion/kinematics/defines/kin_basic_types_sdk_basic.h"

// ---------------------------------------------------------------------------
// Forward references
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    class IContainer;
  }
}

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace job
    {

      // ---------------------------------------------------------------------------
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------
      static const std::uint32_t BLENDINGS_MAX = 2;                     //!< maximum allowed blendings.
      static const std::uint32_t BLENDING_CMDS_MAX = BLENDINGS_MAX + 1; //!< maximum number of allowed commands which are doing simultaneously blending

      constexpr std::uint64_t USE_ACTIVE_POS_CAPABILITY = 0x01;   ///< Bit mask for the flag if the current active pos capability should be used or the full cap
      constexpr std::uint64_t USE_ACTIVE_ORI_CAPABILITY = 0x02;   ///< Bit mask for the flag if the current active ori capability should be used or the full cap
      constexpr std::uint64_t USE_ACTIVE_CAPABILITY = USE_ACTIVE_POS_CAPABILITY | USE_ACTIVE_ORI_CAPABILITY;   ///< Bit mask for the flag if the current active capability should be used or the full cap

      // ---------------------------------------------------------------------------
      // Declaration of macros
      // ---------------------------------------------------------------------------

      //! @brief Declare a Named Data type (kind of 'strong data type'), used for type-safe data sharing.
      //!
      //! It will declare a specialization of the JobNamedType template class
      //! and declare a type name for this specialization in the current scope.
      //!
      //! @param[in] NAME      Name of the type. Must be unique in the current scope.
      //! @param[in] BASETYPE  The actual storage data type encapsulated by this named data type.
      //!                      Can be a simple data type(e.g. double or int) or struct or class.
      //!
      //! @note  Use REGISTER_DATA_TYPE to register the type.
      #ifdef WIN32
        #define DECLARE_JOB_DATA_TYPE(NAME, BASETYPE) \
          extern template class ::motion::core::NamedType<BASETYPE, struct NAME ## ___t>;\
          extern template class ::motion::core::job::JobNamedType<BASETYPE, struct NAME ## ___t>;\
          using NAME = ::motion::core::job::JobNamedType<BASETYPE, struct NAME ## ___t>
      #else
        #define DECLARE_JOB_DATA_TYPE(NAME, BASETYPE) \
          using NAME = ::motion::core::job::JobNamedType<BASETYPE, struct NAME ## ___t>
      #endif

      //! @brief Register a named type in a IJobDataIDMgr.
      //!
      //! @param[in] NAME         (full qualified) Name of the new data type as declared in DECLARE_JOB_DATA_TYPE().
      //! @param[in] DATA_ID_MGR  IJobDataIDMgr pointer to register the unique id of NAME.
      #define REGISTER_DATA_TYPE(NAME, DATA_ID_MGR)  \
        (DATA_ID_MGR)->addID(NAME::getMyID(), #NAME)

      /// @brief Checks if a bit is set in a bit field
      /// @param[in]  bitField   The bit field to check
      /// @param[in]  bitMask    The bit mask to check against
      /// @return     True if the bit is set, false otherwise
      inline bool isBitSet(const std::uint64_t bitField, const uint64_t bitMask)
      {
        return ((bitField & bitMask) == bitMask);
      }

      /// @brief Determines the capabilities for a transformation calculation based on the additional data bit field and the original capabilities.
      /// @param[in] addDataBitField  Additional data bit field that contains flags to determine which capabilities to use.
      /// @param[in] capOrig          Original capabilities depending the current kinematics config.
      /// @return Resulting capabilities for the transformation calculation.
      inline cmd::KinCapabilitiesT determineCapForTrafo(const std::uint64_t& addDataBitField, const cmd::KinCapabilitiesT& capOrig)
      {
        // check if the active or full capabilities should be used for transformation
        cmd::KinCapabilitiesT cap {};
        cap.m_posCap = isBitSet(addDataBitField, USE_ACTIVE_POS_CAPABILITY) ? capOrig.m_posCap : cmd::PosCap::POS_3D;
        cap.m_oriCap = isBitSet(addDataBitField, USE_ACTIVE_ORI_CAPABILITY) ? capOrig.m_oriCap : cmd::OriCap::ORI_3D;
        return cap;
      }

      // ---------------------------------------------------------------------------
      // Declaration of data types
      // ---------------------------------------------------------------------------
      typedef std::uint32_t SectionSeq;      //!< The section sequence number type (the higher the number, the later the section)

      constexpr SectionSeq NO_SECTION_FINISHED = static_cast<SectionSeq>( -1 );     //!< return value of getLastFinishedSectionSeq(), when no section was finished
      constexpr SectionSeq LAST_SECTION_FINISHED = static_cast<SectionSeq>( -2 );   //!< run the jobs of all sections


      //! @brief type of the context of a reentrant job list
      struct JobListContext
      {
        const IContainer *m_input{};    //!< input of the job list
        IContainer *m_work{};           //!< work data of the job list
        const IContainer *m_addData {}; //!< additional data as input for the job list
      };

      struct TrafoHints
      {
        double m_values[MAX_AXES_PER_KIN] {0.0};      //!< hints for the transformation calculation
        bool m_hintValid[MAX_AXES_PER_KIN] {false};   //!< flags for the validity of the hints
      };

      struct AdditionalDataForTrafoJobList
      {
        std::uint64_t m_options {0};           //!< bit field for additional options, e.g. capabilities
        std::optional<TrafoHints> m_hints {};  //!< hints for the backward transformation calculation, m_hints==nullopt means that no hints are explicitly given (the joblist might use its own hints), m_hints!=nullopt means that the joblist should use the given hints (even if the hints are empty, i.e. all m_hintValid flags are false)
      };

      // ---------------------------------------------------------------------------
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------

    }
  }
}
