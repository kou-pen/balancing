#include "balancing/pi/PeerState.hpp"
#include <initializer_list>

namespace balancing::pi {

bool PeerState::recent(std::uint64_t atUs, std::uint64_t nowUs,
                       std::uint64_t maxAgeUs) const noexcept {
    // 加算による時刻オーバーフローを避け、未来・等号期限・欠落以前の観測を除外する。
    return maxAgeUs != 0 && (!lastNow_ || nowUs >= *lastNow_) &&
           atUs <= nowUs && nowUs - atUs < maxAgeUs &&
           (!invalidatedAt_ || atUs > *invalidatedAt_);
}

void PeerState::invalidate(std::uint64_t nowUs) noexcept {
    // 診断に旧値を残すが有効性は取り消す。番号の高水位は保持し、再利用しない。
    if (!lastNow_ || nowUs > *lastNow_) lastNow_ = nowUs;
    invalidatedAt_ = lastNow_;
    powerRequest_.pending.reset();
    robotRequest_.pending.reset();
}

void PeerState::invalidateAt(std::uint64_t receivedAtUs,std::uint64_t nowUs) noexcept {
    if (!advance(nowUs) || receivedAtUs>nowUs) {
        invalidate(nowUs);
        return;
    }
    // 既存のより新しい失効境界を後退させない。
    if (!invalidatedAt_ || receivedAtUs>*invalidatedAt_) invalidatedAt_=receivedAtUs;
    powerRequest_.pending.reset();
    robotRequest_.pending.reset();
}

bool PeerState::advance(std::uint64_t nowUs) noexcept {
    if (lastNow_ && nowUs < *lastNow_) {
        // 時刻逆行を契機に旧状態と応答待ちを失効させる。高水位を逆行させない。
        invalidate(nowUs);
        return false;
    }
    lastNow_ = nowUs;
    for (auto* endpoint : {&powerRequest_, &robotRequest_}) {
        if (!pendingFresh(*endpoint, nowUs)) endpoint->pending.reset();
    }
    return true;
}

bool PeerState::pendingFresh(const Endpoint& endpoint, std::uint64_t nowUs) const noexcept {
    // ローカルで登録した要求は受信観測とは異なり、失効と同一usでも
    // 後から登録できる。invalidate()自身が既存の待ちを全て消去する。
    return endpoint.pending && timing_.responseMaxAgeUs != 0 &&
           (!lastNow_ || nowUs >= *lastNow_) &&
           endpoint.pending->submittedAtUs <= nowUs &&
           nowUs - endpoint.pending->submittedAtUs < timing_.responseMaxAgeUs;
}

bool PeerState::acceptStatus(const Incoming& incoming, std::uint64_t receivedAtUs,
                             std::uint64_t nowUs) noexcept {
    if (!advance(nowUs) || !recent(receivedAtUs, nowUs, timing_.statusMaxAgeUs))
        return false;
    // 電源・運転状態は別ストリーム。異なる状態報告の到着順に依存させない。
    if (const auto* value = std::get_if<protocol::PowerStatusPayload>(&incoming)) {
        if (power_ && receivedAtUs <= power_->receivedAtUs) return false;
        power_ = StatusSample<protocol::PowerStatusPayload>{*value, receivedAtUs};
        return true;
    }
    if (const auto* value = std::get_if<protocol::RobotStatusPayload>(&incoming)) {
        if (robot_ && receivedAtUs <= robot_->receivedAtUs) return false;
        robot_ = StatusSample<protocol::RobotStatusPayload>{*value, receivedAtUs};
        return true;
    }
    // Accepted応答でONやBALANCINGを捏造しない。
    return false;
}

bool PeerState::registerRequest(Endpoint& endpoint, std::uint16_t kind,
                                std::uint16_t id, bool stop, std::uint64_t nowUs) noexcept {
    // 停止要求の後で旧ARM/ONの遅延応答を成功扱いしない。
    if (stop) endpoint.pending.reset();
    if (endpoint.lastId) {
        // 16bitモジュラ前進窓: 65535->0の周回を許容しつつ同一/直近過去番号の再利用を拒否し、
        // 過去の遅延応答が新要求へ誤照合されるのを防ぐ。
        const std::uint16_t delta = static_cast<std::uint16_t>(id - *endpoint.lastId);
        if (delta == 0u || delta >= 0x8000u) {
            if (endpoint.pending && endpoint.pending->id == id) endpoint.pending.reset();
            return false;
        }
    }
    // 失効と同じusの新規引渡しは呼出順で識別できる。
    // 受信応答には従来どおり失効時刻・引渡し時刻より後を要求する。
    if (endpoint.pending || timing_.responseMaxAgeUs == 0 ||
        (lastNow_ && nowUs < *lastNow_)) return false;
    endpoint.lastId = id;
    endpoint.pending = Pending{kind, id, nowUs};
    return true;
}

bool PeerState::trackSubmitted(const CanFrame& frame, std::uint64_t nowUs) noexcept {
    using namespace protocol;
    const bool clockOk = advance(nowUs);
    if (const auto sender = decodeEmergencyStop(frame); sender && *sender == NodeId::Pi) {
        // 応答なしの非常停止。状態を変更せず、両宛先の旧要求を破棄する。
        powerRequest_.pending.reset();
        robotRequest_.pending.reset();
        return clockOk;
    }
    // 時刻逆行時も引渡し済み番号を消費する。recentが照合登録を拒否する。
    if (const auto request = decodePowerRequest(frame); request && request->source == NodeId::Pi) {
        return registerRequest(powerRequest_, static_cast<std::uint16_t>(request->kind),
            request->requestId, request->kind == PowerRequestKind::Off, nowUs);
    }
    if (const auto request = decodeRemoteRequest(frame)) {
        return registerRequest(robotRequest_, static_cast<std::uint16_t>(request->kind),
            request->requestId, request->kind == RemoteRequestKind::Disarm, nowUs);
    }
    return false;
}

bool PeerState::match(Endpoint& endpoint, std::uint16_t kind, std::uint16_t id,
                      std::uint64_t receivedAtUs, std::uint64_t nowUs) noexcept {
    if (!pendingFresh(endpoint, nowUs) ||
        !recent(receivedAtUs, nowUs, timing_.responseMaxAgeUs)) return false;
    const auto& pending = *endpoint.pending;
    // 引渡し以前・同時刻の観測は旧応答との区別がつかないので拒否する。
    if (receivedAtUs <= pending.submittedAtUs || kind != pending.kind || id != pending.id)
        return false;
    endpoint.pending.reset();
    return true;
}

std::optional<MatchedResponse> PeerState::acceptResponse(const Incoming& incoming,
                    std::uint64_t receivedAtUs, std::uint64_t nowUs) noexcept {
    if (!advance(nowUs)) return std::nullopt;
    if (const auto* response = std::get_if<protocol::PowerResult>(&incoming)) {
        if (response->destination == protocol::NodeId::Pi &&
            match(powerRequest_, static_cast<std::uint16_t>(response->kind),
                  response->requestId, receivedAtUs, nowUs)) return MatchedResponse{*response};
    }
    if (const auto* response = std::get_if<protocol::RemoteResult>(&incoming)) {
        if (match(robotRequest_, static_cast<std::uint16_t>(response->kind),
                  response->requestId, receivedAtUs, nowUs)) return MatchedResponse{*response};
    }
    return std::nullopt;
}

PeerSnapshot PeerState::snapshot(std::uint64_t nowUs) const noexcept {
    // キャッシュの有効性を読むたびに評価し、古いON表示を正常と誤認させない。
    return {power_, robot_,
        power_ && recent(power_->receivedAtUs, nowUs, timing_.statusMaxAgeUs),
        robot_ && recent(robot_->receivedAtUs, nowUs, timing_.statusMaxAgeUs),
        pendingFresh(powerRequest_, nowUs), pendingFresh(robotRequest_, nowUs)};
}

} // namespace balancing::pi
