#pragma once

/// @file
///
/// This header file is part of the motion library and defines the job object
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
#include "job_obj_geo_linear_add_axes.h"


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

      /// @brief This is the interface for all jobs.
      class JobObjGeoAsyncAddAxes : public JobObjGeoLinearAddAxes
      {
      public: // methods

        /// @brief Constructor
        explicit JobObjGeoAsyncAddAxes() = default;
        /// @brief Destructor
        virtual ~JobObjGeoAsyncAddAxes() noexcept override = default;

        // Implementation of IAmCreatable interface
        // *****************************************

        IAmCreatable* createNew() const final;
        IDType getID() const final;

        // Implementation of IGeoAddAxes interface
        // *****************************************
        GeoAddAxesPathType getGeoAddAxesPathType() const final;

      private: // data

        const GeoAddAxesPathType m_geoAddAxesPathType {GeoAddAxesPathType::ASYNC};     ///< path type of async movement


      };
    }
  }
}
