#pragma once

/// @file
///
/// @brief This file is part of the motion library and defines the current version.
/// It's modified during the build process.
///
/// SPDX-FileCopyrightText: Copyright (c) 2023 Bosch Rexroth AG
///
/// The reproduction, distribution and utilization of this file as well as the communication of its contents to others
/// without express authorization is prohibited. Offenders will be held liable for the payment of damages.
/// All rights reserved in the event of the grant of a patent, utility model or design. 


// ---------------------------------------------------------------------------
// Include Files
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

    struct VersionT
    {
      const unsigned int VERSION_MAJOR;     //!< major version
      const unsigned int VERSION_MINOR;     //!< minor version
      const unsigned int VERSION_PATCH;     //!< patch version
      const unsigned int VERSION_BUILD;     //!< build version
      const char *BRANCH;                   //!< current branch
      const char *VERSION_STRING;           //!< complete version as string
      const char *GIT_COMMIT;               //!< git commit
    };

    const static VersionT VERSION{
      // DON'T REMOVE THE NEXT LINE !!!
      // VERSION_DEFINES_START
      0,                                                //!< major version
      0,                                                //!< major version
      1,                                                //!< major version
      999,                                              //!< major version
      "local_build",                                    //!< current branch
      "0.0.1-local_build.999",                          //!< complete version as string
      "d1403afe8fdf63fbc83e7d628ad5ea42fce7ced0"        //!< git commit
      // VERSION_DEFINES_END
      // DON'T REMOVE THE PREVIOUS LINE !!!
    };
  }
}
