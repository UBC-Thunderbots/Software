#include "software/multithreading/thread_safe_buffer.hpp"

#include <gtest/gtest.h>

#include <stop_token>
#include <thread>

TEST(ThreadSafeBufferTest,
     pullLeastRecentlyAddedValue_single_value_when_value_already_on_buffer_length_one)
{
    ThreadSafeBuffer<int> buffer(1);

    buffer.push(7);

    EXPECT_EQ(std::optional<int>(7),
              buffer.popLeastRecentlyAddedValue(std::stop_token{}));
}

TEST(
    ThreadSafeBufferTest,
    pullLeastRecentlyAddedValue_single_value_when_value_already_on_buffer_length_greater_then_one)
{
    ThreadSafeBuffer<int> buffer(3);

    buffer.push(7);

    EXPECT_EQ(7, buffer.popLeastRecentlyAddedValue(std::stop_token{}));
}

TEST(
    ThreadSafeBufferTest,
    pullLeastRecentlyAddedValue_multiple_value_when_value_already_on_buffer_length_greater_then_one)
{
    ThreadSafeBuffer<int> buffer(3);

    buffer.push(7);
    buffer.push(8);
    buffer.push(9);

    EXPECT_EQ(7, buffer.popLeastRecentlyAddedValue(std::stop_token{}));
    EXPECT_EQ(8, buffer.popLeastRecentlyAddedValue(std::stop_token{}));
    EXPECT_EQ(9, buffer.popLeastRecentlyAddedValue(std::stop_token{}));
}

TEST(ThreadSafeBufferTest, pullLeastRecentlyAddedValue_single_value_when_buffer_is_empty)
{
    ThreadSafeBuffer<int> buffer(3);

    std::optional<int> result = std::nullopt;

    // This "popLeastRecentlyAddedValue" call should block until something is "pushed"
    std::jthread puller_thread(
        [&](std::stop_token st)
        {
            while (!result && !st.stop_requested())
            {
                result = buffer.popLeastRecentlyAddedValue(st);
            }
        });

    buffer.push(84);

    // Wait for the popLeastRecentlyAddedValue to complete
    puller_thread.join();

    ASSERT_TRUE(result);
    EXPECT_EQ(84, *result);
}

TEST(ThreadSafeBufferTest, pullLeastRecentlyAddedValue_single_value_when_buffer_is_full)
{
    ThreadSafeBuffer<int> buffer(2);
    buffer.push(114);
    buffer.push(115);
    buffer.push(116);

    std::optional<int> result = std::nullopt;

    // This "popLeastRecentlyAddedValue" call should block until something is "pushed"
    std::jthread puller_thread(
        [&](std::stop_token st)
        {
            while (!result)
            {
                // should find values already in the buffer
                result = buffer.popLeastRecentlyAddedValue(st);
            }
        });

    // this push should not go through after stop requested and join
    puller_thread.request_stop();
    puller_thread.join();

    buffer.push(117);

    ASSERT_TRUE(result);
    EXPECT_EQ(115, *result);
}

TEST(ThreadSafeBufferTest,
     pullMostRecentlyAddedValue_single_value_when_value_already_on_buffer_length_one)
{
    ThreadSafeBuffer<int> buffer(1);

    buffer.push(7);

    EXPECT_EQ(7, buffer.popMostRecentlyAddedValue(std::stop_token{}));
}

TEST(
    ThreadSafeBufferTest,
    pullMostRecentlyAddedValue_single_value_when_value_already_on_buffer_length_greater_then_one)
{
    ThreadSafeBuffer<int> buffer(3);

    buffer.push(7);

    EXPECT_EQ(7, buffer.popMostRecentlyAddedValue(std::stop_token{}));
}

TEST(
    ThreadSafeBufferTest,
    pullMostRecentlyAddedValue_multiple_value_when_value_already_on_buffer_length_greater_then_one)
{
    ThreadSafeBuffer<int> buffer(3);

    buffer.push(7);
    buffer.push(8);
    buffer.push(9);

    EXPECT_EQ(9, buffer.popMostRecentlyAddedValue(std::stop_token{}));
    EXPECT_EQ(8, buffer.popMostRecentlyAddedValue(std::stop_token{}));
    EXPECT_EQ(7, buffer.popMostRecentlyAddedValue(std::stop_token{}));
}

TEST(ThreadSafeBufferTest, pullMostRecentlyAddedValue_single_value_when_buffer_is_empty)
{
    ThreadSafeBuffer<int> buffer(3);

    std::optional<int> result = std::nullopt;

    // This "popLeastRecentlyAddedValue" call should block until something is "pushed"
    std::jthread puller_thread(
        [&](std::stop_token st)
        {
            while (!result)
            {
                result = buffer.popMostRecentlyAddedValue(st);
            }
        });

    buffer.push(84);

    // Wait for the popMostRecentlyAddedValue to complete
    puller_thread.join();

    ASSERT_TRUE(result);
    EXPECT_EQ(84, *result);
}

TEST(ThreadSafeBufferTest, push_more_values_then_buffer_can_hold)
{
    ThreadSafeBuffer<int> buffer(3);

    buffer.push(37);
    buffer.push(38);
    buffer.push(39);
    buffer.push(40);

    // We should have overwritten the least recently added value
    EXPECT_EQ(38, buffer.popLeastRecentlyAddedValue(std::stop_token{}));
    EXPECT_EQ(39, buffer.popLeastRecentlyAddedValue(std::stop_token{}));
    EXPECT_EQ(40, buffer.popLeastRecentlyAddedValue(std::stop_token{}));
}
