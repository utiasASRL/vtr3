/**
 * \file crash_report.hpp
 * \brief Records why the navigator process died, so the next one can tell the GUI.
 *
 * An exception that escapes any navigator thread, or a fatal signal, ends the process:
 * its threads share state that can't be trusted afterwards. Before it goes, a handler
 * writes the reason and the pose graph that was loaded to a crash file. The launch
 * respawns the process, and the new NavigatorManager reads the file and reports it.
 */
#pragma once

#include <optional>
#include <string>

namespace vtr {
namespace navigation {

struct CrashReport {
  long time = 0;         ///< unix time of the crash, in seconds
  std::string data_dir;  ///< the pose graph loaded then, or empty
  std::string message;   ///< what went wrong
};

/**
 * \brief Write a crash report to `file` if the process dies from an uncaught exception
 * or a fatal signal (SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT). The process still dies.
 */
void installCrashHandlers(const std::string& file);

/** \brief The pose graph loaded now, named in a crash report; empty for none. */
void setCrashContext(const std::string& data_dir);

/** \brief Read and delete the report a previous process left in `file`, if any. */
std::optional<CrashReport> takeCrashReport(const std::string& file);

}  // namespace navigation
}  // namespace vtr
