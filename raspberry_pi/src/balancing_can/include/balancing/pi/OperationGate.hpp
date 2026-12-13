#pragma once
#include "balancing/pi/PeerState.hpp"

namespace balancing::pi {

/** @brief ROS Operate.srvと対応する操作種別。CAN Register IDではない。
 * @spec{BOARD-PI-001}
 */
enum class Operation : std::uint8_t {
    PowerOn=1, PowerOff=2, Arm=3, Disarm=4, ClearFault=5, SelectSource=6, EmergencyStop=7
};

/** @brief 起動固定の操作対象。単体電源試験はF446を物理的に切り離す。 @spec{BOARD-PI-001} */
enum class OperationScope { Robot, PowerBench };

/** @brief 明示操作のPi側事前検査。不明な状態・操作を許可しない。
 * @param operation ROS操作番号。
 * @param source SELECT_SOURCEの場合のみ0=USB/1=CAN、それ以外は0。
 * @param state 同一単調時刻で取得したPeerStateの状態。
 * @return 拒否理由（許可候補ならnullptr）。
 * @warning 試験用の保守的な許可候補。STM32の安全判定・中立確認を代替しない。
 * @spec{BOARD-PI-001}
 * @spec{BEHAV-001}
 */
const char* operationRejection(Operation operation, std::uint8_t source,
                               const PeerSnapshot& state,
                               OperationScope scope=OperationScope::Robot) noexcept;

/** @brief 状態不明でも事前検査で拒否しない停止操作の分類。
 * @spec{BOARD-PI-001}
 */
bool isStopOperation(Operation operation) noexcept;

/** @brief 明示操作候補を既存Codecで符号化する。送信はしない。
 * @param requestId 呼出側が割り当てた番号（ESTOPでは不使用）。
 * @return 不正操作・source組合せなら空。
 * @spec{PROTO-REMOTE-001}
 * @spec{PROTO-PWR-001}
 */
std::optional<CanFrame> operationFrame(Operation operation, std::uint8_t source,
                                       std::uint16_t requestId) noexcept;

} // namespace balancing::pi
