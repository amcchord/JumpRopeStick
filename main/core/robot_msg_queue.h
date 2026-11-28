// =============================================================================
// MsgQueue - single-producer / single-consumer queue of variable-length messages
// =============================================================================
// Used to hand link messages between threads without locks:
//   BLE RX: BTstack thread (producer)  -> CPU1 control loop (consumer)
//   BLE TX: CPU1 control loop (producer) -> BTstack thread (consumer)
// Storage is caller-provided (PSRAM on the robot) as `slots` fixed slots of
// `slotSize` bytes each. push() never blocks: it fails when full or when the
// message is larger than a slot. Exactly one producer thread and one consumer
// thread may use a queue concurrently; clear()/popFront() are consumer-only.
// =============================================================================
#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

namespace jrs {
namespace robot {

class MsgQueue {
public:
    // Bytes of storage needed for `slots` slots of `slotSize` bytes.
    static size_t storageBytes(uint16_t slots, uint16_t slotSize) {
        return (size_t)slots * ((size_t)slotSize + 2u);
    }

    // Attach storage. Returns false if arguments are invalid.
    bool init(uint8_t* storage, uint16_t slots, uint16_t slotSize);
    bool ready() const { return _buf != nullptr; }

    // Producer side ----------------------------------------------------------
    bool push(const uint8_t* data, size_t len);
    uint16_t freeSlots() const;

    // Consumer side ----------------------------------------------------------
    // Zero-copy access to the oldest message (nullptr if empty). The pointer
    // stays valid until popFront().
    const uint8_t* front(size_t* len) const;
    void popFront();
    // Copying pop. Returns message length, 0 if empty. Messages longer than
    // `cap` are discarded (and counted as dropped).
    size_t pop(uint8_t* out, size_t cap);
    void clear();

    // Either side ------------------------------------------------------------
    uint16_t used() const;
    uint16_t capacity() const { return _slots; }
    uint16_t slotSize() const { return _slotSize; }
    uint32_t dropped() const { return _dropped.load(std::memory_order_relaxed); }
    uint32_t pushed() const { return _pushed.load(std::memory_order_relaxed); }
    void countDrop() { _dropped.fetch_add(1, std::memory_order_relaxed); }

private:
    uint8_t* slotPtr(uint32_t index) const { return _buf + (size_t)(index % _slots) * ((size_t)_slotSize + 2u); }

    uint8_t* _buf = nullptr;
    uint16_t _slots = 0;
    uint16_t _slotSize = 0;
    std::atomic<uint32_t> _head{0};  // next slot to write (producer-owned)
    std::atomic<uint32_t> _tail{0};  // next slot to read (consumer-owned)
    std::atomic<uint32_t> _dropped{0};
    std::atomic<uint32_t> _pushed{0};
};

}  // namespace robot
}  // namespace jrs
