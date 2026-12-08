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
    tx_ = {};
    events_ = {};
    deadlineMs_ = 0;
    txUnusable_ = false;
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

bool F303CanPort::start(std::uint32_t txDeadlineMs) noexcept {
    if (!can_ || can_->State != HAL_CAN_STATE_READY ||
        txDeadlineMs == 0 || txDeadlineMs >= 0x80000000u) return false;
    // TX終端はこのポートだけが回収する。HAL IRQがRQCPを先に消さないよう
    // TME通知を明示的に無効化。受信/エラーIRQは従来どおり使用する。
    if (HAL_CAN_DeactivateNotification(can_, CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
        return false;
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
    deadlineMs_ = txDeadlineMs;
    return true;
}

void F303CanPort::capture() noexcept {
    if (!can_ || can_->State != HAL_CAN_STATE_LISTENING) return;
    // HALのErrorCodeはsticky。FIFO0欠落を周期バッチへ記録してから
    // このビットだけ消費する。呼出側のIRQ排他下なのでHAL IRQと競合しない。
    // 過去の1回の欠落だけで以降の新規ONを永久拒否しない。
    const auto errors = HAL_CAN_GetError(can_);
    if (errors & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_BOF)) markRxLost();
    if (errors & HAL_CAN_ERROR_RX_FOV0)
        can_->ErrorCode &= ~HAL_CAN_ERROR_RX_FOV0;
    // BOFなど他の障害は消さない。Bus-Off復旧は送信取消・実状態確認と別途扱う。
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

namespace {
constexpr std::array<std::uint32_t,3> rqcp{CAN_FLAG_RQCP0, CAN_FLAG_RQCP1, CAN_FLAG_RQCP2};
constexpr std::array<std::uint32_t,3> txok{CAN_FLAG_TXOK0, CAN_FLAG_TXOK1, CAN_FLAG_TXOK2};
constexpr std::array<std::uint32_t,3> alst{CAN_FLAG_ALST0, CAN_FLAG_ALST1, CAN_FLAG_ALST2};
constexpr std::array<std::uint32_t,3> terr{CAN_FLAG_TERR0, CAN_FLAG_TERR1, CAN_FLAG_TERR2};
constexpr std::uint32_t allMailboxes = CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2;
}

void F303CanPort::requestCancel(std::uint32_t mask) noexcept {
    if (!mask) return;
    // ABRQは要求であって終端ではない。失敗時も再送せず、再初期化まで送信禁止。
    for (unsigned i=0; i<tx_.size(); ++i)
        if (mask & (1u << i)) {
            tx_[i].cancelling = true;
            tx_[i].cancelAtMs = HAL_GetTick();
        }
    if (HAL_CAN_AbortTxRequest(can_, mask) != HAL_OK) txUnusable_ = true;
}

void F303CanPort::inspectTx() noexcept {
    if (!can_ || !deadlineMs_) return;
    if (can_->State != HAL_CAN_STATE_LISTENING) {
        // HAL状態が失われた場合は古い受付を成功扱いしない。
        txUnusable_ = true;
        return;
    }
    const std::uint32_t now = HAL_GetTick();
    std::uint32_t abortMask{};
    for (unsigned i=0; i<tx_.size(); ++i) {
        const auto bit = 1u << i;
        auto& slot = tx_[i];
        // RQCPはハードウェアの終端。TME(空き)だけでは成功と判断しない。
        if (__HAL_CAN_GET_FLAG(can_, rqcp[i])) {
            const bool ok = __HAL_CAN_GET_FLAG(can_, txok[i]);
            const bool error = __HAL_CAN_GET_FLAG(can_, alst[i]) ||
                               __HAL_CAN_GET_FLAG(can_, terr[i]);
            // RQCPのW1Cで同じメールボックスのTXOK/ALST/TERRも消える。
            __HAL_CAN_CLEAR_FLAG(can_, rqcp[i]);
            if (!slot.active) {
                // 所有外の終端は次の要求に帰属させられない。
                txUnusable_ = true;
                continue;
            }
            // 終端の実時刻は不明。観測が期限以後なら期限内成功とは扱わない。
            const bool late = static_cast<std::uint32_t>(now - slot.acceptedMs) >= deadlineMs_;
            if (late && !slot.cancelling) events_.expired |= bit;
            if (ok && !late && !slot.cancelling && !txUnusable_) events_.completed |= bit;
            else if (!ok && !error && slot.cancelling) events_.cancelled |= bit;
            else events_.failed |= bit;
            slot = {};
        } else if (slot.cancelling &&
                   static_cast<std::uint32_t>(now - slot.cancelAtMs) >= deadlineMs_) {
            // 取消も終端が来ない場合は通信経路を使用不可にする。
            txUnusable_ = true;
        } else if (slot.active && !slot.cancelling &&
                   static_cast<std::uint32_t>(now - slot.acceptedMs) >= deadlineMs_) {
            events_.expired |= bit;
            abortMask |= bit;
        }
    }
    if (HAL_CAN_GetError(can_) & HAL_CAN_ERROR_BOF) txUnusable_ = true;
    if (txUnusable_) {
        for (unsigned i=0; i<tx_.size(); ++i)
            if (tx_[i].active && !tx_[i].cancelling) abortMask |= 1u << i;
    }
    requestCancel(abortMask);
}

F303TxEvents F303CanPort::serviceTx() noexcept {
    inspectTx();
    auto out = events_;
    out.unusable = txUnusable_;
    events_ = {};
    return out;
}

void F303CanPort::cancelPending() noexcept {
    if (!can_ || !deadlineMs_ || can_->State != HAL_CAN_STATE_LISTENING) return;
    inspectTx();
    std::uint32_t mask{};
    for (unsigned i=0; i<tx_.size(); ++i)
        if (tx_[i].active && !tx_[i].cancelling) mask |= 1u << i;
    requestCancel(mask);
}

CanTxSubmitResult F303CanPort::submit(const CanFrame& frame) noexcept {
    if (!can_ || !deadlineMs_ || can_->State != HAL_CAN_STATE_LISTENING)
        return CanTxSubmitResult::NotReady;
    inspectTx();
    if (txUnusable_) return CanTxSubmitResult::NotReady;
    // 上位から誤ってF446/Piの指令や標準IDを渡しても発信しない。
    if (!frame.validForTransmit() || !frame.extended ||
        !(decodePowerStatus(frame) || decodePowerResult(frame) ||
          decodeEmergencyStop(frame) == NodeId::F303)) return CanTxSubmitResult::Invalid;
    // 取消は非同期。終端を観測するまでは他の空きにも新規送信しない。
    for (const auto& slot : tx_)
        if (slot.cancelling) return CanTxSubmitResult::Busy;
    if (!HAL_CAN_GetTxMailboxesFreeLevel(can_)) return CanTxSubmitResult::Busy;
    CAN_TxHeaderTypeDef header{};
    header.ExtId = frame.id;
    header.IDE = CAN_ID_EXT;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frame.dlc;
    header.TransmitGlobalTime = DISABLE;
    std::uint32_t mailbox{};
    // 古い送信候補をクラス内には保存しない。HALの成功は送信完了ではない。
    const auto acceptedMs = HAL_GetTick();
    if (HAL_CAN_AddTxMessage(can_, &header, frame.data.data(), &mailbox) != HAL_OK)
        return CanTxSubmitResult::NotReady;
    // IRQ排他中でもハードウェアは送信を終える。HALが選んだ空きが
    // 未回収の旧終端と衝突した場合、成功の誤帰属を避けて全TXを停止する。
    unsigned index = 0;
    while (index < tx_.size() && mailbox != (1u << index)) ++index;
    if (index == tx_.size() || tx_[index].active) {
        txUnusable_ = true;
        requestCancel(allMailboxes);
        return CanTxSubmitResult::NotReady;
    }
    tx_[index] = {true, false, acceptedMs, 0};
    return CanTxSubmitResult::Accepted;
}
} // namespace balancing::power
