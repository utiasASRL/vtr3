/**
 * \file crash_report.cpp
 *
 * The report is three parts: the unix time, the loaded data_dir, and the message, one
 * per line (the message may run over several). The signal handler may only use
 * async-signal-safe calls, so everything it writes is prepared in fixed buffers first.
 */
#include "vtr_navigation/crash_report.hpp"

#include <cxxabi.h>
#include <fcntl.h>
#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <exception>
#include <fstream>
#include <sstream>

namespace vtr {
namespace navigation {

namespace {

constexpr size_t PATH_MAX_LEN = 4096;
char crash_file_[PATH_MAX_LEN] = {0};
char data_dir_[PATH_MAX_LEN] = {0};
std::atomic<bool> reported_{false};  // the terminate handler wrote a report; abort() shouldn't overwrite it

constexpr int SIGNALS[] = {SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT};
struct sigaction previous_[sizeof(SIGNALS) / sizeof(SIGNALS[0])];

void writeAll(int fd, const char* s, size_t n) {
  while (n > 0) {
    const ssize_t w = ::write(fd, s, n);
    if (w <= 0) return;
    s += w;
    n -= static_cast<size_t>(w);
  }
}
void writeStr(int fd, const char* s) { writeAll(fd, s, std::strlen(s)); }

/** Async-signal-safe: open, write and close only. */
void writeReport(const char* message) {
  if (crash_file_[0] == '\0') return;
  const int fd = ::open(crash_file_, O_WRONLY | O_CREAT | O_TRUNC, 0644);
  if (fd < 0) return;
  // unix time, by hand: snprintf isn't async-signal-safe
  char digits[24];
  int n = 0;
  for (long t = static_cast<long>(::time(nullptr)); t > 0 && n < 23; t /= 10) digits[n++] = static_cast<char>('0' + t % 10);
  if (n == 0) digits[n++] = '0';
  char line[24];
  for (int i = 0; i < n; ++i) line[i] = digits[n - 1 - i];
  line[n] = '\n';
  writeAll(fd, line, n + 1);
  writeStr(fd, data_dir_);
  writeStr(fd, "\n");
  writeStr(fd, message);
  writeStr(fd, "\n");
  ::close(fd);
}

const char* signalMessage(int sig) {
  switch (sig) {
    case SIGSEGV: return "The navigator crashed: segmentation fault (SIGSEGV).";
    case SIGBUS: return "The navigator crashed: bus error (SIGBUS).";
    case SIGFPE: return "The navigator crashed: arithmetic error (SIGFPE).";
    case SIGILL: return "The navigator crashed: illegal instruction (SIGILL).";
    case SIGABRT: return "The navigator aborted (SIGABRT), e.g. a failed assertion. See its log for the reason.";
    default: return "The navigator crashed on a fatal signal.";
  }
}

void onSignal(int sig) {
  if (!reported_.exchange(true)) writeReport(signalMessage(sig));
  // hand the signal on to whatever handled it before (normally the default: die, dump core)
  for (size_t i = 0; i < sizeof(SIGNALS) / sizeof(SIGNALS[0]); ++i)
    if (SIGNALS[i] == sig) ::sigaction(sig, &previous_[i], nullptr);
  ::raise(sig);
}

void onTerminate() {
  std::string message = "The navigator stopped: std::terminate was called without an exception.";
  if (const auto e = std::current_exception()) {
    std::string type = "unknown type";
    if (const auto* ti = abi::__cxa_current_exception_type()) {
      int status = 0;
      char* name = abi::__cxa_demangle(ti->name(), nullptr, nullptr, &status);
      type = (status == 0 && name) ? name : ti->name();
      std::free(name);
    }
    try {
      std::rethrow_exception(e);
    } catch (const std::exception& ex) {
      message = "Uncaught exception (" + type + "): " + ex.what();
    } catch (...) {
      message = "Uncaught exception (" + type + ").";
    }
  }
  std::fprintf(stderr, "%s\n", message.c_str());
  if (!reported_.exchange(true)) writeReport(message.c_str());
  std::abort();
}

void copyInto(char* dst, const std::string& src) {
  const size_t n = std::min(src.size(), PATH_MAX_LEN - 1);
  std::memcpy(dst, src.data(), n);
  dst[n] = '\0';
}

}  // namespace

void installCrashHandlers(const std::string& file) {
  copyInto(crash_file_, file);
  std::set_terminate(onTerminate);
  for (size_t i = 0; i < sizeof(SIGNALS) / sizeof(SIGNALS[0]); ++i) {
    struct sigaction sa {};
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    ::sigaction(SIGNALS[i], &sa, &previous_[i]);
  }
}

void setCrashContext(const std::string& data_dir) { copyInto(data_dir_, data_dir); }

std::optional<CrashReport> takeCrashReport(const std::string& file) {
  std::ifstream in(file);
  if (!in) return std::nullopt;
  CrashReport report;
  std::string line;
  if (std::getline(in, line)) report.time = std::atol(line.c_str());
  std::getline(in, report.data_dir);
  std::stringstream rest;
  rest << in.rdbuf();
  report.message = rest.str();
  while (!report.message.empty() && report.message.back() == '\n') report.message.pop_back();
  in.close();
  std::remove(file.c_str());
  if (report.message.empty()) report.message = "The navigator crashed; no reason was recorded.";
  return report;
}

}  // namespace navigation
}  // namespace vtr
