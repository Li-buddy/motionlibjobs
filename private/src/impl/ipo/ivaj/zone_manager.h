#pragma once

// ---------------------------------------------------------------------------
//
//! @file       zone_manager.h
//!
//! @author     DC-AE/ESW2
//!
//! @copyright  Bosch Rexroth Corporation http://www.boschrexroth.com
//!
//! @version    1.0.0
//!
//! @date       2021
//
// ---------------------------------------------------------------------------
//
//! This file is part of the motion library and implements the zone manager for
//! the ipo IVAJ.
//
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------
#include "motion/math/interface/i_zone_manager.h"
#include "motion/jobs/interface/i_cmd_frame.h"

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
      // Declaration of classes and structures
      // ---------------------------------------------------------------------------
      //! @class ZoneManager
      //! This is the interface for the zone manager of the ipo IVAJ.
      class ZoneManager : public motion::core::ipo::IZoneManager
      {
      public: // methods

        //! @brief Constructor
        explicit ZoneManager() = default;
        //! @brief Destructor
        virtual ~ZoneManager() noexcept = default;

        void clearZoneVector() final;
        motion::core::ipo::Zone* getFirstZoneOfCmd() final;
        motion::core::ipo::Zone* getLastZoneOfCmd() final;
        motion::core::ipo::Zone* getNextZone(const motion::core::ipo::Zone* actZone) final;
        motion::core::ipo::Zone* getPrevZone(const motion::core::ipo::Zone* actZone) final;
        motion::core::ipo::Zone* splitZone(double way, const motion::core::ipo::Zone* actZone) final;
        motion::core::ipo::Zone* mergeZones(const motion::core::ipo::Zone* firstZone) final;
        motion::core::ipo::Zone* getZoneOfCmd(std::size_t idx) final;
        motion::core::cmd::ICmdFrame* getCmdFrame() const final;
        std::uint64_t getCmdId() const final;
        void resizeZoneVector(std::size_t newsize) final;

        /// @brief initializes the zone manager
        /// @param[in]   cmdPtr   pointer to the own command (frame)
        /// @param[in]   zone     initial zone
        void init(motion::core::cmd::ICmdFrame* cmdPtr, const ::motion::core::ipo::Zone& zone);

      private: // methods


      private: // data

        std::vector<motion::core::ipo::Zone> m_zoneVector;     //!< internal data of the zones
        motion::core::cmd::ICmdFrame* m_myCmd {};              //!< pointer to the own command (frame)

      };
    }
  }
}
