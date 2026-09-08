#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the reparametrization between two parametrizations way1 and way2.
///
/// Details at <a href="https://inside-docupedia.bosch.com/confluence/x/fTkqsQ">https://inside-docupedia.bosch.com/confluence/x/fTkqsQ</a>
///
/// SPDX-FileCopyrightText: Copyright (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.


// ---------------------------------------------------------------------------
// Include Files
// ---------------------------------------------------------------------------

#include <optional>
#include "i_reparametrization.h"

// ---------------------------------------------------------------------------
// Name Spaces
// ---------------------------------------------------------------------------
namespace motion
{
  namespace core
  {
    namespace geo
    {
      // ---------------------------------------------------------------------------
      // Declaration of symbolic constants
      // ---------------------------------------------------------------------------

      const ::motion::core::cmd::KinPose KIN_POSE_ZERO {{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}}, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
      const ::motion::core::cmd::KinPose KIN_POSE_DERIV_ZERO {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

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

      /// @brief This is the class for the reparametrization between two parametrizations way1 and way2
      class Reparametrization : public IReparametrization
      {
      private: // types

        /// @brief tuple of relation between par1 and par2 at a specific scan point
        struct TupelPar1Par2
        {
          double m_par1 {};                                                     ///< parameter par1 (could have different physically meanings, is defined by user)
          double m_par2 {};                                                     ///< parameter par2 (could have different physically meanings, is defined by user)
        };

        /// @brief Helper data to prevent multiple recalculations of the same derivatives
        struct CalcData
        {
          std::optional<double> m_deriv1Par2AccordPar1;   ///< first derivative of par2 according par1 (dpar2/dpar1)
          std::optional<double> m_deriv2Par2AccordPar1;   ///< second derivative of par2 according par1 (d^2par2/dpar1^2)
        };

      public: // methods

       /// @brief Constructor.
        Reparametrization() = default;

        /// @brief Destructor
        virtual ~Reparametrization() noexcept override = default;

        job::JobResult init(const double par1Max, const cmd::KinPoseInfo& kinPoseInfo, const double rotToLinConv, const GeoKinPoseDerivFunc& kinPoseFunc) final;

        double getPar1Max() const final
        {
          return m_par1Max;
        }

        double getPar2Max() const final
        {
          return m_par2Max;
        }

        double getPar2ByPar1(double par1) const final;

        double getPar1ByPar2(double par2) const final;

        job::JobResult convDerivsPar1ToDerivsPar2(const ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar1, ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar2) const final;

        bool getFlagIsLinearReparametrization() const final
        {
          return m_flagIsLin;
        }

        /// @brief initialize the reparametrization manually as linear by given par1Max and par2Max
        /// @param par1Max        maximum value of parameter par1
        /// @param par2Max        maximum value of parameter par2
        /// @param kinPoseInfo    capabilities of considered kinPose
        /// @param rotToLinConv   conversion factor to bring rotation to same dimension as translation
        void initLinearRepametrizationManually(const double par1Max, const double par2Max, const cmd::KinPoseInfo& kinPoseInfo, const double rotToLinConv);

      private: // methods

        /// @brief This method calculates the derivative of par2 according to par1 using the passed
        /// derivatives of kinPose.
        /// @param[in]  order                 order of wanted derivation
        /// @param[out] derivPar2AccordPar1   calculated derivation
        /// @param[in]  kinPoseDerivsPar1     derivations of kinPose (must be suitable to given order) according to par1
        /// @param[in/out]  calcData          already calculated derivative from previous calls at the same parameter for faster calculations
        /// @return     STS_OK when call was successful, else see error code
        job::JobResult calcDerivPar2AccordPar1(const math::DerivOrder order, double& derivPar2AccordPar1, const ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar1, CalcData& calcData) const;


        /// @brief This method calculates the derivative of par1 according to par2 using the passed
        /// derivatives of kinPose.
        /// @param[in]  order                 order of wanted derivation
        /// @param[out] derivPar1AccordPar2   calculated derivation
        /// @param[in]  kinPoseDerivsPar1     derivations of kinPose (must be suitable to given order)
        /// @param[in/out]  calcData          already calculated derivative from previous calls at the same parameter for faster calculations
        /// @return     STS_OK when call was successful, else see error code
        job::JobResult calcDerivPar1AccordPar2(const math::DerivOrder order, double& derivPar1AccordPar2, const ::motion::core::cmd::KinPoseDerivs& kinPoseDerivsPar1, CalcData& calcData) const;

        /// @brief This method checks and if the current reparametrization is a linear one and sets object flag.
        /// We can save lots of calculation time in such a case.
        /// @param[in]  kinPoseFunc     function to get a kinPose or derivative by parameter par1
        /// @return   STS_OK when call was successful, else see error code
        job::JobResult checkLinRepara(const GeoKinPoseDerivFunc& kinPoseFunc);

      private: // data
        std::vector<TupelPar1Par2> m_reparamTable;  ///< table of tuple describing relation between par1 and par2
        double m_par1Max {};                        ///< maximum value of par1 (is given in init function)
        double m_par2Max {};                        ///< maximum value of par2 (has to be calculated)
        size_t m_maxTableIdx {};                    ///< maximum index in generated table
        cmd::KinPoseInfo m_kinPoseInfo {};          ///< kinPose info about axis types and axes capabilities
        double m_rotToLinConv {};                   ///< factor which is applied when combining orientation or rotational axes with position or linear axes

        bool m_flagIsLin {false};                   ///< flag if the reparametrization between par1 and par2 is a linear one
      };
    }
  }
}
