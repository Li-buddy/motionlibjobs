#pragma once
/// @file
///
/// @brief job and job data related type definitions, that are part of the MExA full SDK
///
/// SPDX-FileCopyrightText: Copyright (c) 2024-2026 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design.

#include <cstdint>

namespace motion::core::job
{

///@brief enum for all job list types
 enum class JobListTypes: std::uint32_t
 {
   JOB_JOBLISTTYPE_EXECUTION = 0,      ///< Execution job list (run in the execution)
   JOB_JOBLISTTYPE_PREEXECUTION,       ///< PreExecution job list (run in the execution, before the execution job list)
   JOB_JOBLISTTYPE_PREPARATION,        ///< Preparation job list (run in the preparation)
   JOB_JOBLISTTYPE_GEOMETRY,           ///< Geometry job list (run in the preparation/execution of kinematics)
   JOB_JOBLISTTYPE_GEOMETRY_REENTRANT, ///< reentrant geometry job list (run in external threads)
   JOB_JOBLISTTYPE_BWDTRAFO,           ///< Backward transformation job list (run in the preparation/execution of kinematics)
   JOB_JOBLISTTYPE_FWDTRAFO,           ///< Forward transformation job list (run in the preparation/execution of kinematics)
   JOB_JOBLISTTYPE_INSERT_CMD_INIT,    ///< Initialization of inserted command job list (run for an inserted command to initialize basic functions/variables of kinematics)
   JOB_JOBLISTTYPE_BWDTRAFO2,          ///< Secondary backward transformation job list (run in the preparation/execution of kinematics)
   JOB_JOBLISTTYPE_FWDTRAFO2,          ///< Secondary forward transformation job list (run in the preparation/execution of kinematics)
 };

 ///@brief Enum from with command option context a job got added.
 enum class OptMetaInfo: std::uint32_t
 {
   OPT_PERM_FIRST = 0,                 ///< job object gets added the first time in a permanent sequence
   OPT_PERM_AVERAGE,                   ///< job object gets added another time in a permanent sequence
   OPT_PERM_RECOMMAND,                 ///< job object gets added with new parameters in a permanent sequence
   OPT_ONCE_FIRST,                     ///< job object gets added temporary for the first time
   OPT_ONCE_SECOND,                    ///< job object gets added temporary for the second time
   OPT_ONCE_BOTH,                      ///< job object gets added temporary and got recommanded after first add, thus resulting as middle object in a sequence of three
   OPT_ONCE_FIRST_SEQ,                 ///< job object gets added temporary for the first time and interrupts a permanent sequence
   OPT_ONCE_SECOND_SEQ,                ///< job object gets added temporary for the second time and interrupts a permanent sequence
   OPT_ONCE_BOTH_SEQ,                  ///< job object gets added temporary and got recommanded after first add, thus resulting as middle object in a sequence of three, and all in a permanent sequence
   OPT_ONCE_AND_PERM_FIRST,            ///< job object gets added temporary and permanent for the first time
   OPT_PERM_INSERT,                    ///< job object gets added to an insert command after cmd with option the first time in a permanent sequence
   OPT_ONCE_INSERT,                    ///< job object gets added to an insert command after cmd with option temporary for the first time
   OPT_ONCE_AND_PERM_INSERT,           ///< job object gets added to an insert command after cmd with option temporary and permanent for the first time
   OPT_PERM_FINAL,                     ///< job object gets added temporary one more time after permOff
 };

 /// @brief Enum to select the search mode when registering to read job data
 enum class SectionMatchMode : std::uint32_t
 {
   MATCH_SECTION_BEFORE = 0,      ///< Request to read the job data container that was published in a section 
                                  ///< that occurs before the section the read is being done.
   MATCH_SECTION_EXACT,           ///< Request to read the job data container that was published in 
                                  ///< the same section as the section the read is being done.
 };

 /// @brief Type for the id of motion core job sections 
 using SectionID = std::uint32_t; 
}

namespace motion::sdk
{
  /// @brief Available job sections for SDK users.
  enum class JobSection : std::uint32_t
  {
    POS_ACS_READY     = 0, ///< Section in which the positions in ACS are available and can be read.
    EXEC_FINAL        = 1, ///< Section where all execution results are available.
    SAFE_ZONE_CHECK   = 2  ///< Section where the GeometryRead data is available during preparation.
  };
}

