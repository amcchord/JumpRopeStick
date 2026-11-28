// =============================================================================
// SpscMessageRing - lock-free single-producer / single-consumer message queue
// =============================================================================
// Carries whole BLE notifications from the NimBLE host task (producer, inside
// the notify callback) to the bridge's link task (consumer). Fixed slots, no
// allocation, never blocks: a push into a full ring fails and is counted.
//
//   producer:  ring.push(data, len)
//   consumer:  size_t n; const uint8_t* m = ring.front(n); ...use m...; ring.pop();
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <atomic>

namespace jrs {
namespace bridge {

template <size_t Slots, size_t SlotBytes>
class SpscMessageRing {
    static_assert(Slots >= 2 && (Slots & (Slots - 1)) == 0, "Slots must be a power of two");
    static_assert(SlotBytes > 0 && SlotBytes <= 0xFFFF, "slot size");

public:
    static constexpr size_t capacity() { return Slots; }
    static constexpr size_t slotBytes() { return SlotBytes; }

    // Producer side. False if the ring is full or len is 0 / > SlotBytes.
    bool push(const uint8_t* data, size_t len) {
        if (len == 0 || len > SlotBytes) {
            _rejected.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        const uint32_t head = _head.load(std::memory_order_relaxed);
        const uint32_t tail = _tail.load(std::memory_order_acquire);
        const uint32_t used = head - tail;
        if (used >= Slots) {
            _overflows.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        Slot& s = _slots[head & (Slots - 1)];
        memcpy(s.data, data, len);
        s.len = (uint16_t)len;
        _head.store(head + 1, std::memory_order_release);
        if (used + 1 > _highWater.load(std::memory_order_relaxed)) {
            _highWater.store(used + 1, std::memory_order_relaxed);
        }
        return true;
    }

    // Consumer side: oldest message, or nullptr if empty. Valid until pop().
    const uint8_t* front(size_t& len) const {
        const uint32_t tail = _tail.load(std::memory_order_relaxed);
        const uint32_t head = _head.load(std::memory_order_acquire);
        if (head == tail) {
            len = 0;
            return nullptr;
        }
        const Slot& s = _slots[tail & (Slots - 1)];
        len = s.len;
        return s.data;
    }

    void pop() {
        const uint32_t tail = _tail.load(std::memory_order_relaxed);
        if (tail != _head.load(std::memory_order_acquire)) {
            _tail.store(tail + 1, std::memory_order_release);
        }
    }

    // Copying pop. Returns length (0 if empty or cap too small, which drops it).
    size_t pop(uint8_t* out, size_t cap) {
        size_t len;
        const uint8_t* p = front(len);
        if (!p) {
            return 0;
        }
        size_t n = 0;
        if (len <= cap) {
            memcpy(out, p, len);
            n = len;
        }
        pop();
        return n;
    }

    size_t size() const { return _head.load(std::memory_order_acquire) - _tail.load(std::memory_order_acquire); }
    bool empty() const { return size() == 0; }
    uint32_t overflows() const { return _overflows.load(std::memory_order_relaxed); }
    uint32_t rejected() const { return _rejected.load(std::memory_order_relaxed); }
    uint32_t highWater() const { return _highWater.load(std::memory_order_relaxed); }

private:
    struct Slot {
        uint16_t len;
        uint8_t data[SlotBytes];
    };

    Slot _slots[Slots];
    std::atomic<uint32_t> _head{0};  // written by the producer only
    std::atomic<uint32_t> _tail{0};  // written by the consumer only
    std::atomic<uint32_t> _overflows{0};
    std::atomic<uint32_t> _rejected{0};
    std::atomic<uint32_t> _highWater{0};
};

}  // namespace bridge
}  // namespace jrs
