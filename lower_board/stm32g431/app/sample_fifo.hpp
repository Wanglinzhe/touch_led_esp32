#ifndef GRATING_LOWER_SAMPLE_FIFO_HPP
#define GRATING_LOWER_SAMPLE_FIFO_HPP

#include <cstddef>
#include <cstdint>

namespace grating::lower {

/**
 * Zero-allocation fixed-capacity ring buffer for deterministic ISR use.
 * Capacity must be a power of two so wrap-around uses bitmasking.
 */
template <typename T, size_t Capacity>
class SampleFifo {
    static_assert((Capacity != 0U) && ((Capacity & (Capacity - 1U)) == 0U),
                  "SampleFifo capacity must be a power of two");

public:
    static constexpr size_t kCapacity = Capacity;
    static constexpr size_t kMask     = Capacity - 1U;

    void clear() {
        head_ = 0U;
        tail_ = 0U;
        overflow_ = false;
    }

    bool push(const T &item) {
        if (count() >= kCapacity) {
            overflow_ = true;
            /* Slide tail forward so headless (no-ESP32) boards never stall PC peekFrom() */
            tail_++;
        }
        buf_[head_ & kMask] = item;
        head_++;
        return true;
    }

    bool pop(T &out) {
        if (isEmpty()) {
            return false;
        }
        out = buf_[tail_ & kMask];
        tail_++;
        return true;
    }

    uint32_t count() const { return head_ - tail_; }
    uint32_t headIndex() const { return head_; }
    bool isEmpty() const { return count() == 0U; }
    bool isFull() const { return count() >= kCapacity; }
    bool overflow() const { return overflow_; }

    size_t peekFrom(uint32_t &cursor, T *dst, size_t max_count) const {
        if ((head_ - cursor) > kCapacity) {
            cursor = head_ - kCapacity;
        }
        size_t n = 0U;
        while ((cursor != head_) && (n < max_count)) {
            dst[n++] = buf_[cursor & kMask];
            cursor++;
        }
        return n;
    }

private:
    T buf_[kCapacity]{};
    uint32_t head_ = 0U;
    uint32_t tail_ = 0U;
    bool overflow_ = false;
};

}  // namespace grating::lower

#endif
