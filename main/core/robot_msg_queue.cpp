// MsgQueue implementation (see robot_msg_queue.h).
#include "robot_msg_queue.h"

#include <string.h>

namespace jrs {
namespace robot {

bool MsgQueue::init(uint8_t* storage, uint16_t slots, uint16_t slotSize) {
    if (storage == nullptr || slots == 0 || slotSize == 0) {
        return false;
    }
    _buf = storage;
    _slots = slots;
    _slotSize = slotSize;
    _head.store(0, std::memory_order_relaxed);
    _tail.store(0, std::memory_order_relaxed);
    _dropped.store(0, std::memory_order_relaxed);
    _pushed.store(0, std::memory_order_relaxed);
    return true;
}

bool MsgQueue::push(const uint8_t* data, size_t len) {
    if (_buf == nullptr || len == 0 || len > _slotSize) {
        countDrop();
        return false;
    }
    uint32_t head = _head.load(std::memory_order_relaxed);
    uint32_t tail = _tail.load(std::memory_order_acquire);
    if (head - tail >= _slots) {
        countDrop();
        return false;
    }
    uint8_t* slot = slotPtr(head);
    slot[0] = (uint8_t)(len & 0xFF);
    slot[1] = (uint8_t)(len >> 8);
    memcpy(slot + 2, data, len);
    _head.store(head + 1, std::memory_order_release);
    _pushed.fetch_add(1, std::memory_order_relaxed);
    return true;
}

uint16_t MsgQueue::freeSlots() const {
    if (_buf == nullptr) {
        return 0;
    }
    return (uint16_t)(_slots - used());
}

uint16_t MsgQueue::used() const {
    uint32_t head = _head.load(std::memory_order_acquire);
    uint32_t tail = _tail.load(std::memory_order_acquire);
    return (uint16_t)(head - tail);
}

const uint8_t* MsgQueue::front(size_t* len) const {
    if (_buf == nullptr) {
        *len = 0;
        return nullptr;
    }
    uint32_t tail = _tail.load(std::memory_order_relaxed);
    uint32_t head = _head.load(std::memory_order_acquire);
    if (head == tail) {
        *len = 0;
        return nullptr;
    }
    const uint8_t* slot = slotPtr(tail);
    *len = (size_t)slot[0] | ((size_t)slot[1] << 8);
    return slot + 2;
}

void MsgQueue::popFront() {
    if (_buf == nullptr) {
        return;
    }
    uint32_t tail = _tail.load(std::memory_order_relaxed);
    uint32_t head = _head.load(std::memory_order_acquire);
    if (head != tail) {
        _tail.store(tail + 1, std::memory_order_release);
    }
}

size_t MsgQueue::pop(uint8_t* out, size_t cap) {
    size_t len = 0;
    const uint8_t* p = front(&len);
    if (p == nullptr) {
        return 0;
    }
    if (len > cap) {
        popFront();
        countDrop();
        return 0;
    }
    memcpy(out, p, len);
    popFront();
    return len;
}

void MsgQueue::clear() {
    uint32_t head = _head.load(std::memory_order_acquire);
    _tail.store(head, std::memory_order_release);
}

}  // namespace robot
}  // namespace jrs
