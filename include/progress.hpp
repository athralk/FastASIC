#pragma once
// Live progress lines on stderr, "[   12.3 s] detailed routing: round 4/80, ...", so a long run shows
// where it is while it runs. Off unless a program turns it on (fastpnr does, except with -q).
#include <chrono>
#include <cstdarg>
#include <cstdio>

namespace progress {

inline bool& enabled() {
    static bool on = false;
    return on;
}

// Time zero of the timestamps: the first call, which fastpnr makes at its start
inline std::chrono::steady_clock::time_point start() {
    static const auto t = std::chrono::steady_clock::now();
    return t;
}

#if defined(__GNUC__)
__attribute__((format(printf, 1, 2)))
#endif
inline void log(const char* fmt, ...) {
    if (!enabled()) return;
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start()).count();
    std::fprintf(stderr, "[%7.1f s] ", s);
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stderr, fmt, ap);
    va_end(ap);
    std::fputc('\n', stderr);
    std::fflush(stderr);
}

} // namespace progress
