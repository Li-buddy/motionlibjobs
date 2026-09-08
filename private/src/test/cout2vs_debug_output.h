#pragma once

#include <iostream>
#include <Windows.h>


/// @brief Helper for debug output
class DebugStreambuf : public std::streambuf
{
public:
  /// @brief Constructor
  DebugStreambuf( ) = default;
  /// @brief Destructor
  virtual ~DebugStreambuf() = default;

  /// @brief output method
  /// @param[in]  c   output character
  /// @return output character
  int_type overflow(int_type c = EOF) override
  {
    if ( m_enabled && (c != EOF) )
    {
      TCHAR buf[] = {static_cast<TCHAR>(c), '\0'};
      OutputDebugString(buf);
    }
    return c;
  }

  //! @brief set, if the debug output should be enabled
  //! @param[in]  ena   new state for enabled
  void setEnabled( bool ena ) { m_enabled = ena; }

private:
  bool m_enabled{ false };    //!< is debug output enabled?
};

/// @brief Helper for debug output
class Cout2VisualStudioDebugOutput
{
private:
  DebugStreambuf m_debugStream;     ///< debug stream
  std::streambuf* m_defaultStream;  ///< pointer to the original debug stream

public:
  /// @brief Constructor
  /// @param[in] enabled   should the debug output be enabled?
  explicit Cout2VisualStudioDebugOutput( bool enabled )
  {
    m_debugStream.setEnabled( enabled );
    m_defaultStream = std::cout.rdbuf(&m_debugStream);
  }

  /// @brief Destructor
  virtual ~Cout2VisualStudioDebugOutput()
  {
    std::cout.rdbuf(m_defaultStream);
  }
};

/// @brief Helper for debug output
class Cerr2VisualStudioDebugOutput
{
private:
  DebugStreambuf m_debugStream;     ///< debug stream
  std::streambuf* m_defaultStream;  ///< pointer to the original debug stream

public:
  /// @brief Constructor
  /// @param[in] enabled   should the debug output be enabled?
  explicit Cerr2VisualStudioDebugOutput( bool enabled )
  {
    m_debugStream.setEnabled( enabled );
    m_defaultStream = std::cerr.rdbuf(&m_debugStream);
  }

  /// @brief Destructor
  virtual ~Cerr2VisualStudioDebugOutput()
  {
    std::cerr.rdbuf(m_defaultStream);
  }
};
