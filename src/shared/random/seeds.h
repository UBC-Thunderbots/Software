// Seeds used for reproducibility in C++ code.
#pragma once
#include <iostream>

namespace seeds
{
inline constexpr int PASS_RECEIVE_SEED       = 1010;
inline constexpr int BANGBANG_TEST_SEED      = 1010;
inline constexpr int DEFAULT_TEST_SEED       = 1;
inline constexpr int SIM_IMU_TEST_SEED       = 0;
inline constexpr int SIM_IMU_TEST_SEED_NEW   = 7;
inline constexpr int SIM_MOTOR_TEST_SEED     = 0;
inline constexpr int SIM_MOTOR_TEST_SEED_NEW = 7;
inline constexpr u_int32_t ER_FORCE_SIM_SEED = 0;
}  // namespace seeds
