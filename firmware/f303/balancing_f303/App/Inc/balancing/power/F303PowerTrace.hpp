#pragma once
#include <cstdint>

namespace balancing::power {

/** @brief 電源投入の診断記録。1制御周期1件をRAMに残し、SWDで読み出す。制御判定には使わない。
 * @spec{BOARD-F303-001}
 */
struct F303TraceEntry {
    std::uint16_t batteryCount{};
    std::uint16_t driveBusCount{};
    std::uint16_t currentCount{};
    std::uint8_t flags{};  ///< F303TraceFlagの論理和
    std::uint8_t unsafe{}; ///< 異常を観測した安全入力。F303TraceUnsafeの論理和
};
static_assert(sizeof(F303TraceEntry) == 8, "SWD decode layout");

enum F303TraceFlag : std::uint8_t {
    TracePrecharge = 1, TraceMain = 2, TraceFault = 4, TraceCompleted = 8,
    TraceEstopOk = 16, TraceHardwareFault = 32, TraceShutdownPending = 64, TraceLateTick = 128
};
enum F303TraceUnsafe : std::uint8_t { TraceTpsT = 1, TraceTpsI = 2, TraceEstop = 4 };

/** @brief 投入試行ごとのリング記録。FAULT、またはメイン要求から一定周期後に固定する。
 * @note 投入(プリチャージ開始)で再開する。単一のメイン文脈からのみ書き込む。
 * @spec{BOARD-F303-001}
 */
struct F303PowerTrace {
    static constexpr std::uint16_t kSize = 128;
    static constexpr std::uint16_t kAfterMain = 64; ///< メイン要求後に残す周期数

    F303TraceEntry entries[kSize]{};
    std::uint16_t next{};      ///< 次に書く位置
    std::uint16_t count{};     ///< 有効件数
    std::uint16_t remaining{}; ///< 固定までの残り周期。0は固定予約なし
    bool frozen{};
    bool armed{};              ///< 投入試行中
    bool mainSeen{};

    // FAULTへ変わるたびの直前の周期。上の固定とは独立に、最後の1回を残す。
    static constexpr std::uint8_t kWindow = 8;
    bool wasFault{};
    std::uint8_t recentNext{};
    std::uint8_t faultCount{};               ///< FAULTへの遷移回数(飽和)
    F303TraceEntry recent[kWindow]{};
    F303TraceEntry faultWindow[kWindow]{};   ///< 古い順。末尾が遷移した周期

    void push(const F303TraceEntry& entry) noexcept {
        recent[recentNext] = entry;
        recentNext = static_cast<std::uint8_t>((recentNext + 1u) % kWindow);
        const bool fault = (entry.flags & TraceFault) != 0;
        if (fault && !wasFault) {
            for (std::uint8_t i = 0; i < kWindow; ++i)
                faultWindow[i] = recent[(recentNext + i) % kWindow];
            if (faultCount != 0xff) ++faultCount;
        }
        wasFault = fault;
        const bool precharge = (entry.flags & TracePrecharge) != 0;
        const bool main = (entry.flags & TraceMain) != 0;
        if (!armed && precharge && !main) {
            next = count = remaining = 0;
            frozen = mainSeen = false;
            armed = true;
        }
        if (frozen) {
            // 固定後も、次の投入を検出できるよう試行中フラグだけ更新する。
            if (!precharge && !main) armed = false;
            return;
        }
        entries[next] = entry;
        next = static_cast<std::uint16_t>((next + 1u) % kSize);
        if (count < kSize) ++count;
        if (main && !mainSeen) {
            mainSeen = true;
            remaining = kAfterMain + 1u;
        }
        // FAULT直後の1周期も残す。周期の途中で捕捉した停止入力は次の周期に現れる。
        if (armed && (entry.flags & TraceFault) && (!remaining || remaining > 2u)) remaining = 2u;
        if (remaining && --remaining == 0) frozen = true;
        if (!precharge && !main && !remaining) armed = false;
    }
};

} // namespace balancing::power
