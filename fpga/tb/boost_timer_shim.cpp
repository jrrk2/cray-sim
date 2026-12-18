// Wall-clock-only stand-in for libboost_timer, which is not installed on every system (only its
// headers are). The simulator library uses cpu_timer for status reporting and for the IOP real-time
// clock.
#include <boost/timer/timer.hpp>
#include <chrono>

// A test bench may set this to run the simulator on a virtual clock (deterministic, and at the
// rate the simulated machine would see however slowly the test bench runs).
boost::timer::nanosecond_type (*g_timer_shim_now)() = nullptr;

namespace {
boost::timer::nanosecond_type now_ns() {
    if (g_timer_shim_now != nullptr) return g_timer_shim_now();
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

namespace boost { namespace timer {
void cpu_timer::start() BOOST_NOEXCEPT {
    m_is_stopped = false;
    m_times.clear();
    m_times.wall = now_ns();
}
void cpu_timer::stop() BOOST_NOEXCEPT {
    if (is_stopped()) return;
    m_is_stopped = true;
    m_times.wall = now_ns() - m_times.wall;
}
cpu_times cpu_timer::elapsed() const BOOST_NOEXCEPT {
    if (is_stopped()) return m_times;
    cpu_times t;
    t.clear();
    t.wall = now_ns() - m_times.wall;
    return t;
}
}}
