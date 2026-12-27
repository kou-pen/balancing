#include "balancing/power/F303CanCycle.hpp"
#include "balancing/power/F303IrqGuard.hpp"

namespace balancing::power {
namespace {
void mergeShutdown(CycleInput& in, PowerCommand incoming) noexcept {
    if (incoming == PowerCommand::None) return;
    in.shutdownPending = true;
    if (incoming == PowerCommand::EmergencyStop ||
        in.shutdownCommand != PowerCommand::EmergencyStop)
        in.shutdownCommand = incoming;
}
}

void runF303CanCycle(Application& application, F303CanPort& port,
                     CycleInput& input, F303CanCycleResult& result,
                     ApplyBoardOutput apply, CanCommitAllowed commit,
                     CanForceOff forceOff, void* context, QueryRequestedStop requested) noexcept {
    result = {};
    {
        BasepriGuard guard;
        result.terminals = port.serviceTx();
        if (port.shutdownPending() && forceOff) forceOff(context);
        application.retryNotifications(result.terminals.emergencyLost, result.terminals.statusLost);
    }
    if (input.pendingTicks == 0) {
        // 周期なしでは受信バッチを消費せず、次の周期に渡す。
        result.cycle = application.runCycle(input, apply, context, requested);
        return;
    }
    {
        BasepriGuard guard;
        // IRQ保留中のFIFOも採取。既知停止をバッチ超過時にも残す。
        port.capture();
        // FIFOをメイン側で空にするとRX IRQが発火しないことがある。
        // 既知停止はIRQ経路と同じくここで直ちに出力を落とす。
        if (port.shutdownPending() && forceOff) forceOff(context);
        const auto snapshot = port.take();
        input.rx = snapshot.rx;
        mergeShutdown(input, snapshot.shutdown);
        if (input.pendingTicks != 1) port.cancelPending();
        else if (input.shutdownPending) port.cancelForShutdown();
    }

    result.cycle = application.runCycle(input, apply, context, requested);
    const auto& tx = result.cycle.tx;
    {
        BasepriGuard guard;
        // 適用中の新規停止、FIFO残留、外部の停止ラッチ/周期超過を再確認。
        // 未接続の基板ではcommitを渡さず、物理CAN送信候補を受付けない。
        port.capture();
        // 出力適用中に到着した停止も次周期まで物理出力に残さない。
        if (port.shutdownPending() && forceOff) forceOff(context);
        if (!result.cycle.completed || !commit || port.blocksCommit() || !commit(context)) {
            port.cancelForShutdown();
            result.suppressed = true;
            application.retryNotifications(tx.emergency.has_value(), tx.status.has_value());
            return;
        }
        // 緊急通知、最新状態、操作応答の順。各候補は一度だけ試み、
        // 満杯や失敗でも古い応答を蓄積しない。
        const auto submit = [&](const PowerTxCandidate& frame) {
            // IRQ遮断中でもCANハードウェアには次のフレームが到着し得る。
            // 未処理受信を検出したら残りの受付を止め、非安全候補の取消を要求。
            // 既に受付済みのEMERGENCY_STOPや安全状態報告は維持する。
            if (port.blocksCommit() || !commit(context)) {
                port.cancelForShutdown();
                result.suppressed = true;
                return false;
            }
            if (port.submit(frame) != CanTxSubmitResult::Accepted) {
                if (port.shutdownPending() && forceOff) forceOff(context);
                return false;
            }
            ++result.submitted;
            return true;
        };
        if (tx.emergency && !submit(*tx.emergency)) {
            application.retryNotifications(true, tx.status.has_value());
            return;
        }
        if (tx.status && !submit(*tx.status)) {
            application.retryNotifications(false, true);
            return;
        }
        for (std::size_t i = 0; i < tx.replyCount; ++i)
            if (!submit(tx.replies[i])) break;
    }
}
} // namespace balancing::power
