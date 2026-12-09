#pragma once
#include <cstdint>
namespace balancing {
/** @brief HALに依存しない非同期I2Cの固定設定。
 * @spec{BOARD-F446-001}
 */
struct I2cPortConfig { std::uint64_t timeoutUs{0}; bool verified{false}; };
}
