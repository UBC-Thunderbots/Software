#pragma once

#include <boost/circular_buffer.hpp>
#include <condition_variable>
#include <cstddef>
#include <g3log/g3log.hpp>
#include <g3log/loglevels.hpp>
#include <mutex>
#include <optional>
#include <stop_token>

#include "software/util/typename/typename.h"

/**
 * This class represents a buffer of objects
 *
 * It's public API is fully thread-safe (meaning that it can be accessed by
 * multiple threads at the same time without issue)
 *
 * @tparam T The type of whatever is being buffered
 */
template <typename T>
class ThreadSafeBuffer
{
   public:
    /**
     * Creates a new ThreadSafeBuffer
     *
     * @param buffer_size size of the buffer
     * @param log_buffer_full whether or not to log when the buffer is full
     */
    explicit ThreadSafeBuffer(std::size_t buffer_size, bool log_buffer_full = true);

    // Copying this class is not permitted
    ThreadSafeBuffer(const ThreadSafeBuffer&) = delete;
    void operator=(const ThreadSafeBuffer&)   = delete;

    ~ThreadSafeBuffer();

    /**
     * Removes the value least recently added to the buffer and returns it
     *
     * ex. if A,B,C were added to the buffer (in that order), this would return A
     *
     * If the buffer is empty, this function will *block* until:
     * - a value becomes available
     * - the given amount of time is exceeded
     * - the destructor of this class is called
     *
     * @param st A stop token used to signal return immediately
     *
     * @return The most recently added value to the buffer, or std::nullopt if none is
     *         available
     */
    std::optional<T> popLeastRecentlyAddedValue(std::stop_token st);

    /**
     * Removes the value most recently added to the buffer and returns it
     *
     * ex. if A,B,C were added to the buffer (in that order), this would return C
     *
     * If the buffer is empty, this function will *block* until:
     * - a value becomes available
     * - the given amount of time is exceeded
     * - the destructor of this class is called
     *
     * @param st A stop token used to signal return immediately
     *
     * @return The most recently added value to the buffer, or std::nullopt if none is
     *         available
     */
    std::optional<T> popMostRecentlyAddedValue(std::stop_token st);

    /**
     * Push the given value onto the buffer
     *
     * If the buffer is already full, this will overwrite the least recently added value
     *
     * @param value The value to push onto the buffer
     */
    void push(const T& value);

    /**
     * Returns whether or not the buffer is empty
     * @return True if the buffer is empty, false otherwise
     */
    [[nodiscard]] bool empty() const;

   private:
    /**
     * Waits for the buffer to have at least one value
     *
     * @param st A stop token used to signal return immediately
     *
     * @return A unique_lock on the contents of the buffer
     */
    std::unique_lock<std::mutex> waitForBufferToHaveAValue(std::stop_token st);

    std::mutex buffer_mutex;
    boost::circular_buffer<T> buffer;

    std::condition_variable_any received_new_value;

    std::mutex destructor_called_mutex;
    bool log_buffer_full;
    bool destructor_called;
};

template <typename T>
ThreadSafeBuffer<T>::ThreadSafeBuffer(std::size_t buffer_size, bool log_buffer_full)
    : buffer(buffer_size), log_buffer_full(log_buffer_full), destructor_called(false)
{
}

template <typename T>
ThreadSafeBuffer<T>::~ThreadSafeBuffer()
{
    destructor_called_mutex.lock();
    destructor_called = true;
    destructor_called_mutex.unlock();

    received_new_value.notify_all();
}

template <typename T>
std::optional<T> ThreadSafeBuffer<T>::popLeastRecentlyAddedValue(std::stop_token st)
{
    // We hold the returned lock in a variable here so that we hold the lock on the
    // buffer mutex until the lock is destructed at the end of this function
    auto buffer_lock = waitForBufferToHaveAValue(st);

    std::optional<T> result = std::nullopt;
    if (!buffer.empty())
    {
        result = buffer.front();
        buffer.pop_front();
    }
    return result;
}

template <typename T>
std::optional<T> ThreadSafeBuffer<T>::popMostRecentlyAddedValue(std::stop_token st)
{
    // We hold the returned lock in a variable here so that we hold the lock on the
    // buffer mutex until the lock is destructed at the end of this function
    auto buffer_lock = waitForBufferToHaveAValue(st);

    std::optional<T> result = std::nullopt;
    if (!buffer.empty())
    {
        result = buffer.back();
        buffer.pop_back();
    }
    return result;
}

template <typename T>
void ThreadSafeBuffer<T>::push(const T& value)
{
    std::scoped_lock buffer_lock(buffer_mutex);
    if (log_buffer_full && buffer.full())
    {
        LOG(DEBUG) << "Pushing to a full ThreadSafeBuffer of type: " << TYPENAME(T);
    }
    buffer.push_back(value);
    received_new_value.notify_all();
}

template <typename T>
bool ThreadSafeBuffer<T>::empty() const
{
    // TODO: consider if this needs lock, because other threads may be writing to buffer?
    return buffer.empty();
}

template <typename T>
std::unique_lock<std::mutex> ThreadSafeBuffer<T>::waitForBufferToHaveAValue(
    std::stop_token st)
{
    std::unique_lock buffer_lock(buffer_mutex);
    received_new_value.wait(
        buffer_lock, st,
        [this]
        {
            std::scoped_lock destructor_called_lock(destructor_called_mutex);
            return !buffer.empty() || destructor_called;
        });

    // NOTE: We need to return this in order to prevent it being destructed so
    //       the lock is maintained until the value is read
    return buffer_lock;
}
