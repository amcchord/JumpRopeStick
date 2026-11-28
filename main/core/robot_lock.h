// =============================================================================
// Lock abstraction for the portable robot core (jrs::robot)
// =============================================================================
// main/core must stay free of Arduino/ESP-IDF headers, so shared containers
// (telemetry ring, event ring) take a Lockable* supplied by the platform:
//   - robot firmware: PortMuxLock (portENTER_CRITICAL), see main/robot_platform.h
//   - native tests:   a std::mutex wrapper
// Critical sections must stay short: containers lock per element, never
// around bulk copies.
// =============================================================================
#pragma once

namespace jrs {
namespace robot {

class Lockable {
public:
    virtual ~Lockable() = default;
    virtual void lock() = 0;
    virtual void unlock() = 0;
};

// Single-threaded default (used until the platform installs a real lock).
class NullLock : public Lockable {
public:
    void lock() override {}
    void unlock() override {}
};

class ScopedLock {
public:
    explicit ScopedLock(Lockable* l) : _l(l) { _l->lock(); }
    ~ScopedLock() { _l->unlock(); }
    ScopedLock(const ScopedLock&) = delete;
    ScopedLock& operator=(const ScopedLock&) = delete;

private:
    Lockable* _l;
};

inline Lockable* nullLock() {
    static NullLock s;
    return &s;
}

}  // namespace robot
}  // namespace jrs
