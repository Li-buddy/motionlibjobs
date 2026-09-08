#pragma once

/// @file
///
/// This file is part of the motion library and defines an interface for functions, that modify the path at a command transition (e.g. PolyTrans).
/// 
/// SPDX-FileCopyrightText: Copyright (c) 2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

namespace motion::core::job
{

  /// @brief This is the interface for a path adation function, that works at a command transition (e.g. PolyTrans)
  class ITransitionPathAdaptFct
  {
  public: // methods

    /// @brief Destructor
    virtual ~ITransitionPathAdaptFct() noexcept = default;

    /// @brief Get distance parameters of the transition path adaptation function.
    ///
    /// This function may only return correct values, if you call it in section g_geoModReady or later.
    /// The function will return values only for the inserted command itself. It will return zeros for all other commands.
    ///
    /// @param[out] d1    distance parameter 1 (e.g. for PolyTrans the distance from the start of the transition path to the original command transition point)
    /// @param[out] d2    distance parameter 2 (e.g. for PolyTrans the distance from the end of the transition path to the original command transition point)
    virtual void getDistances(double& d1, double& d2) const = 0;
  };


} // namespace motion::core::job
