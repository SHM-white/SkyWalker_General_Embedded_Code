#pragma once

#include <zephyr/spinlock.h>

namespace skywalker::core {

class ScopedSpinLock {
public:
    explicit ScopedSpinLock(k_spinlock &lock) noexcept : lock_(lock), key_(k_spin_lock(&lock)) {
    }
    ~ScopedSpinLock() {
        k_spin_unlock(&lock_, key_);
    }

    ScopedSpinLock(const ScopedSpinLock &) = delete;
    ScopedSpinLock &operator=(const ScopedSpinLock &) = delete;
    ScopedSpinLock(ScopedSpinLock &&) = delete;
    ScopedSpinLock &operator=(ScopedSpinLock &&) = delete;

private:
    k_spinlock &lock_;
    k_spinlock_key_t key_;
};

} // namespace skywalker::core
