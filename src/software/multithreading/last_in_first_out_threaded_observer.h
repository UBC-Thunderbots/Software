#pragma once

#include "software/multithreading/threaded_observer.hpp"

/**
 * The general usage of this class should be to extend it, then override
 * `onValueReceived` with whatever custom functionality should occur when a new value
 * is received. This class will call `onValueReceived` with objects in the internal
 * buffer in a last in, first out order.
 *
 * @tparam T The type of object this class is observing
 */
template <typename T>
class LastInFirstOutThreadedObserver : public ThreadedObserver<T>
{
   public:
    LastInFirstOutThreadedObserver() : ThreadedObserver<T>() {};

    /**
     * Creates a new LastInFirstOutThreadedObserver
     *
     * @param buffer_size size of the buffer
     * @param log_buffer_full whether or not to log when the buffer is full
     */
    explicit LastInFirstOutThreadedObserver<T>(size_t buffer_size)
        : ThreadedObserver<T>(buffer_size){};
    std::optional<T> getNextValue(std::stop_token st) final;
};

template <typename T>
std::optional<T> LastInFirstOutThreadedObserver<T>::getNextValue(std::stop_token st)
{
    return this->popMostRecentlyReceivedValue(st);
}
