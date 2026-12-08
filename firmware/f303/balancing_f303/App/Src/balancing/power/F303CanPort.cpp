#include "balancing/power/F303CanPort.hpp"
#include <array>

namespace balancing::power {
namespace {
using namespace protocol;
// PROTO-PWR-001で許可された他機器からの操作だけを通す。
// bxCAN 32bit listのIDE=bit2、RTR=bit1を含めて完全一致にする。
constexpr std::array<std::uint32_t, 6> ids{
    0x00047c01u, 0x0004fc01u, // F446/Pi ESTOP
    0x04404802u, 0x0440c802u, // F446/Pi OFF
    0x08404801u, 0x0840c801u  // F446/Pi ON
};
constexpr std::uint32_t word(std::uint32_t id) noexcept { return (id << 3u) | 4u; }
}

bool F303CanPort::configure(CAN_HandleTypeDef& can) noexcept {
    // 動作中のフィルタ変更はフレーム欠落を生む。失敗時も接続を無効化。
    can_ = nullptr;
    pending_ = {};
    cancelOutstanding_ = false;
    if (can.State != HAL_CAN_STATE_READY || can.Init.AutoRetransmission != DISABLE)
        return false;
    for (std::uint32_t bank = 0; bank < 14; ++bank) {
        CAN_FilterTypeDef filter{};
        filter.FilterBank = bank;
        filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
        filter.FilterMode = CAN_FILTERMODE_IDLIST;
        filter.FilterScale = CAN_FILTERSCALE_32BIT;
        // F303は単一CAN、14バンク。残りを明示的に無効化して
        // 以前の広いフィルタが受信を許可しないようにする。
        filter.FilterActivation = bank < ids.size()/2 ? CAN_FILTER_ENABLE : CAN_FILTER_DISABLE;
        if (bank < ids.size()/2) {
            const auto a = word(ids[bank*2]), b = word(ids[bank*2+1]);
            filter.FilterIdHigh = a >> 16;
            filter.FilterIdLow = a & 0xffffu;
            filter.FilterMaskIdHigh = b >> 16;
            filter.FilterMaskIdLow = b & 0xffffu;
        }
        if (HAL_CAN_ConfigFilter(&can, &filter) != HAL_OK) return false;
    }
    can_ = &can;
    return true;
}

bool F303CanPort::start() noexcept {
    if (!can_ || can_->State != HAL_CAN_STATE_READY) return false;
    constexpr auto notifications = CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN |
                                   CAN_IT_BUSOFF | CAN_IT_ERROR;
    // 通知の設定失敗時はCANを開始しない。開始失敗時も以後の送信を禁止。
    if (HAL_CAN_ActivateNotification(can_, notifications) != HAL_OK) {
        can_ = nullptr;
        return false;
    }
    if (HAL_CAN_Start(can_) != HAL_OK) {
        // CubeF3 HALは開始タイムアウトでState=ERRORになるため、
        // Stop/Deactivateだけでは失敗する。DeInitでMSP/NVIC/ピンを解放し、
        // 再初期化なしの再開を許可しない。
        (void)HAL_CAN_DeactivateNotification(can_, notifications);
        (void)HAL_CAN_DeInit(can_);
        can_ = nullptr;
        return false;
    }
    return true;
}

void F303CanPort::capture() noexcept {
    if (!can_ || can_->State != HAL_CAN_STATE_LISTENING) return;
    // HALのエラーコードは復旧処理が明示的に消すまで保持される。
    // 受信欠落を無視して新規ONを許可しない。
    if (HAL_CAN_GetError(can_) & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_BOF)) markRxLost();
    // bxCAN FIFO深さは3。受信が続いてもIRQを無制限に占有しない。
    for (unsigned i = 0; i < 3 && HAL_CAN_GetRxFifoFillLevel(can_, CAN_RX_FIFO0); ++i) {
        CAN_RxHeaderTypeDef header{};
        CanFrame frame{};
        if (HAL_CAN_GetRxMessage(can_, CAN_RX_FIFO0, &header, frame.data.data()) != HAL_OK) {
            markRxLost();
            break;
        }
        if (header.IDE != CAN_ID_EXT || header.RTR != CAN_RTR_DATA || header.DLC > 8 ||
            header.ExtId > 0x1fffffffu) continue;
        frame.extended = true;
        frame.id = header.ExtId;
        frame.dlc = static_cast<std::uint8_t>(header.DLC);
        const auto stop = decodeEmergencyStop(frame);
        const auto req = decodePowerRequest(frame);
        if (stop && *stop != NodeId::F303) pending_.shutdown = PowerCommand::EmergencyStop;
        else if (req && req->kind == PowerRequestKind::Off &&
                 pending_.shutdown != PowerCommand::EmergencyStop)
            pending_.shutdown = PowerCommand::Off;
        else if (!req) continue;
        // 満杯でも既知停止は上のラッチに残す。失ったONを再実行しない。
        auto& rx = pending_.rx;
        if (rx.count < rx.frames.size()) rx.frames[rx.count++] = frame;
        else markRxLost();
    }
}

F303CanSnapshot F303CanPort::take() noexcept {
    auto snapshot = pending_;
    // 周期境界で取り残したFIFOを次周期の新規ONとして扱わない。
    // 欠落と同じ保守的な扱いで両周期のONを抑止し、既知停止は保持する。
    const bool unread = can_ && can_->State == HAL_CAN_STATE_LISTENING &&
                        HAL_CAN_GetRxFifoFillLevel(can_, CAN_RX_FIFO0) != 0;
    snapshot.rx.lost = snapshot.rx.lost || unread;
    pending_ = {};
    pending_.rx.lost = unread;
    return snapshot;
}

bool F303CanPort::blocksCommit() const noexcept {
    // IRQが保留中でも、読み切れないFIFOに停止がある可能性を無視しない。
    return pending_.shutdown != PowerCommand::None ||
           (can_ && can_->State == HAL_CAN_STATE_LISTENING &&
            HAL_CAN_GetRxFifoFillLevel(can_, CAN_RX_FIFO0) != 0);
}

void F303CanPort::cancelPending() noexcept {
    if (!can_ || can_->State != HAL_CAN_STATE_LISTENING) return;
    constexpr auto all = CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2;
    cancelOutstanding_ = HAL_CAN_IsTxMessagePending(can_, all) != 0;
    if (cancelOutstanding_) (void)HAL_CAN_AbortTxRequest(can_, all);
}

CanTxSubmitResult F303CanPort::submit(const CanFrame& frame) noexcept {
    if (!can_ || can_->State != HAL_CAN_STATE_LISTENING ||
        (HAL_CAN_GetError(can_) & HAL_CAN_ERROR_BOF)) return CanTxSubmitResult::NotReady;
    // 上位から誤ってF446/Piの指令や標準IDを渡しても発信しない。
    if (!frame.validForTransmit() || !frame.extended ||
        !(decodePowerStatus(frame) || decodePowerResult(frame) ||
          decodeEmergencyStop(frame) == NodeId::F303)) return CanTxSubmitResult::Invalid;
    // 取消は非同期。旧メールボックスが残る間は新規送信を混在させない。
    if (cancelOutstanding_) {
        constexpr auto all = CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2;
        if (HAL_CAN_IsTxMessagePending(can_, all)) return CanTxSubmitResult::Busy;
        cancelOutstanding_ = false;
    }
    if (!HAL_CAN_GetTxMailboxesFreeLevel(can_)) return CanTxSubmitResult::Busy;
    CAN_TxHeaderTypeDef header{};
    header.ExtId = frame.id;
    header.IDE = CAN_ID_EXT;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frame.dlc;
    header.TransmitGlobalTime = DISABLE;
    std::uint32_t mailbox{};
    // 古い送信候補をクラス内には保存しない。HALの成功は送信完了ではない。
    return HAL_CAN_AddTxMessage(can_, &header, frame.data.data(), &mailbox) == HAL_OK
        ? CanTxSubmitResult::Accepted : CanTxSubmitResult::NotReady;
}
} // namespace balancing::power
