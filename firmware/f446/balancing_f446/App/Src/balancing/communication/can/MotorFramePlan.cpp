#include "balancing/communication/can/MotorFramePlan.hpp"

#include <algorithm>

namespace balancing {
namespace {
// メーカー指定の電流表現上限。MotorCommandは別途、実機用のより小さい限界で
// 制限済みであることが前提。ここで物理上限として流用しない。
constexpr float kC620WireMaxA = 20.0f;

bool validMotorIds(const std::array<std::uint8_t, 4>& ids) noexcept
{
    // 順序は左A/B、右A/B。失敗時にIDを推測して埋めない。
    for (std::size_t i = 0; i < ids.size(); ++i) {
        if (ids[i] == 0 ||
            std::find(ids.begin(), ids.begin() + i, ids[i]) != ids.begin() + i) {
            return false;
        }
    }
    return true;
}

} // namespace

MotorFramePlan::MotorFramePlan(std::array<std::uint8_t, 4> rs06MotorIds,ControlDomain domain) noexcept
    : rs06MotorIds_{rs06MotorIds}, domain_{domain}, motorIdsValid_{validMotorIds(rs06MotorIds)}
{
}

MotorFramePreview MotorFramePlan::compose(
    const RobotSequenceResult& sequence, const MotorCommandPreview& command) const noexcept
{
    MotorFramePreview result{};
    if (sequence.desiredMotorState != DesiredMotorState::DriveAllowed) {
        // StopAll/EnableRs06中のC620はゼロ電流のみ。実際のType4停止と
        // RS06 EnableのTx終端管理はMotorCanLinkに一元化してあるため重複しない。
        const auto zero=C620Codec::encodeCurrent({},kC620WireMaxA);
        if (!zero) {
            return {MotorFramePreview::Status::EncodingFailed};
        }
        result.can2Current=*zero;
        result.status = MotorFramePreview::Status::ZeroCurrentOnly;
        return result;
    }

    // 状態機械のDriveAllowedフラグだけで非ゼロを許可しない。
    // 起動用途と上流結果の由来が異なる場合は符号化しない。
    if (!motorIdsValid_) {
        return {MotorFramePreview::Status::InvalidConfiguration};
    }
    if (sequence.state != RobotState::Balancing || sequence.armSession == 0 ||
        command.fixtureOnly!=(domain_==ControlDomain::Fixture) ||
        (command.status != CommandStatus::Ready &&
         command.status != CommandStatus::Saturated)) {
        return {MotorFramePreview::Status::NotDriveAllowed};
    }

    // 全フレームをローカルの候補に作ってから確定する。最後の1軸だけ
    // 符号化できなかった場合に、先頭3軸分を部分出力として出さない。
    for (std::size_t axis = 0; axis < result.can1Type1.size(); ++axis) {
        const auto frame=Rs06Codec::encodeTorque(rs06MotorIds_[axis],command.rs06[axis].limitedMotorTorqueNm);
        if (!frame) return {MotorFramePreview::Status::EncodingFailed};
        result.can1Type1[axis]=*frame;
    }

    const std::array<float,4> current{
        command.c620[0].limitedCurrentA,
        command.c620[1].limitedCurrentA,
        0.0f, 0.0f, // 未搭載のC620 ID3,4には必ずゼロ
    };
    const auto wheel=C620Codec::encodeCurrent(current,kC620WireMaxA);
    if (!wheel) {
        return {MotorFramePreview::Status::EncodingFailed};
    }
    result.can2Current=*wheel;
    result.can1Count = result.can1Type1.size();
    result.status = MotorFramePreview::Status::Ready;
    result.fixtureOnly=domain_==ControlDomain::Fixture;
    return result;
}

} // namespace balancing
