# 制御理論・数式と実装コードの対応

本書は、F446 メイン制御基板で毎周期（500 Hz / 2 ms）実行される**状態推定からバランシング制御・モータ指令換算までの数式と、対応するC++ソースファイル・関数・変数名**を順番に解説します。

ここに登場するすべてのクラスは STM32 HAL や CAN ドライバに依存しない純粋な C++17（単精度 `float`）で実装されており、PC 上の単体試験・閉ループ SIL と実機ファームウェアで完全に同一のコードが動作します。

- 要求仕様の正本 → [倒立・VMC仕様 (`CTRL-LQR-001`)](specs/control/balance_vmc.md) ／ [状態推定仕様 (`CTRL-EST-001`)](specs/control/state_estimation.md)
- 呼び出し順序の全体像 → [処理順序・シーケンス図](diagrams.md)

---

## 全体データフローと実装ファイルの対応

<pre class="mermaid">
flowchart LR
    subgraph INPUT["センサ生観測"]
        IMU_RAW["BNO055 加速度・ジャイロ"]
        RS_RAW["RS06×4 角度・角速度"]
        C620_RAW["C620×2 カウント・RPM"]
    end

    subgraph EST["状態推定 (control/filter & estimator)"]
        ATT["ImuAttitudeSource.cpp : 取付変換・静止バイアス・相補フィルタ"]
        LEG["LegKinematics.cpp : 順運動学・解析ヤコビアン J"]
        WHL["WheelOdometry.cpp : 左右車輪位置・並進速度"]
        SE["StateEstimator.cpp : 鉛直脚角変換・6状態 ControlSnapshot"]
    end

    subgraph CTRL["制御演算・換算 (control/controller)"]
        BC["BalanceControl.cpp : 位置基準 → 6状態LQR → 脚長/Roll PD → 車輪配分/Yaw PI → VMC → ばね補償"]
        MC["MotorCommand.cpp : RS06モータ軸トルク[Nm] & C620電流[A]換算・軸別飽和"]
    end

    IMU_RAW --> ATT --> SE
    RS_RAW --> LEG --> SE
    C620_RAW --> WHL --> SE
    SE -->|"ControlSnapshot + ヤコビアン"| BC
    BC -->|"MechanismTorques (関節4軸 + 車輪2軸)"| MC
</pre>

| ステージ | 実装ファイル | 主なエントリ関数 | 入力 → 出力 |
|---|---|---|---|
| **1. 姿勢推定** | `control/filter/ImuAttitudeSource.cpp` | `attitude_math::addStaticSample`, `attitude_math::update` | センサ3軸加速度・角速度 → `Pitch`, `Roll`, 各角速度 [rad, rad/s] |
| **2. 脚運動学・VMC** | `control/estimator/LegKinematics.cpp` | `motorToJoint`, `forward`, `virtualToJointTorque` | RS06角度・角速度 → 脚長 `L`, 車体相対脚角 `θ_body`, ヤコビアン `J`, `τ = J^T F` |
| **3. 車輪・6状態統合** | `device/C620Motor.cpp`, `control/estimator/WheelOdometry.cpp`, `StateEstimator.cpp` | `WheelOdometry::evaluate`, `StateEstimator::update` | 左右累積カウント・RPM・IMU・両脚 → `ControlSnapshot`（LQR 6状態を含む） |
| **4. バランシング制御** | `control/controller/BalanceControl.cpp` | `initialize`, `advancePositionReference`, `compute` | `ControlSnapshot` + `BalanceReference` → 機構側6軸トルク `MechanismTorques` |
| **5. モータ指令換算** | `control/controller/MotorCommand.cpp` | `MotorCommand::evaluate` | `MechanismTorques` → RS06 トルク指令×4 [Nm]・C620 電流指令×2 [A] |

---

## 1. 座標系と符号の定義

実装全体で以下の機体右手座標系と符号規約を統一しています。

| 物理量 | 記号 | コード上の主な変数名 | 正の向き・基準 |
|---|---|---|---|
| 機体座標軸 | `(X, Y, Z)` | `accel_mps2[0..2]`, `gyro_rad_s[0..2]` | `+X` 前方、`+Y` 左方、`+Z` 上方 |
| 機体 Pitch 角 | `φ` | `imu.pitchRad`, `LqrPitch` | 水平基準、**機体前傾が正** [rad] |
| 機体 Roll 角 | `φ_roll` | `imu.rollRad` | 水平基準、右下がり（`+X` 軸回り右ねじ）が正 [rad] |
| 機体 Yaw 角速度 | `ψ_dot` | `imu.yawRateRadS` | `+Z` 軸回り（上方から見て左旋回）が正 [rad/s] |
| 脚長 | `L_L, L_R` | `legs[i].lengthM` | 股関節基準点から仮想足先 `P` までの距離（`> 0`）[m] |
| 車体相対脚角 | `θ_body` | `legs[i].thetaBodyRad` | 車体下向き（`-Z`）を `0` とし、足先が前方（`+X`）へ出る向きが正 [rad] |
| **世界鉛直基準脚角** | `θ` | `legs[i].thetaVerticalRad`, `LqrTheta` | **`θ = θ_body - φ`**（世界鉛直下向きに対する仮想脚の傾斜角）[rad] |
| 車体前後位置・速度 | `x_b, v_b` | `chassis.positionM`, `chassis.velocityMps` | 左右車輪の並進移動距離・速度の平均（前進が正）[m, m/s] |

---

## 2. IMU姿勢推定 (`control/filter/ImuAttitudeSource.cpp`)

### 2.1 取付軸の直交変換 (`validMount`, `mappedSample`)

BNO055 基板の実装向きを機体座標系 `(X, Y, Z)` へ写像します。`ImuMount` の軸インデックス置換 `sensor_index[0..2]` と符号 `direction[0..2]`（`±1`）に対し、鏡像（左手系）混入を防ぐため置換の転倒数から回転行列の行列式 `det = +1` を強制検査します。

```text
a_body[i] = direction[i] * a_sensor[sensor_index[i]]
ω_body[i] = direction[i] * ω_sensor[sensor_index[i]]   (i = 0:X, 1:Y, 2:Z)
```

### 2.2 静止ジャイロバイアス学習 (`attitude_math::addStaticSample`)

起動後（または明示校正セッション中）の非駆動状態において、サンプル間隔が上限以内であり、かつ加速度ノルムと角速度ノルムが静止窓内にあるサンプルを `N = bias_samples_required` 個連続収集して平均バイアス `b = gyro_bias_rad_s` を確定します（途中で1サンプルでも静止条件を外れた場合は積算をゼロからやり直します）。

```text
静止条件:  g_min^2 <= a_x^2 + a_y^2 + a_z^2 <= g_max^2
          かつ ω_x^2 + ω_y^2 + ω_z^2 <= ω_stationary_max^2

確定バイアス:  b[i] = (1 / N) * Σ ω_body[i]
```

### 2.3 重力角シードと一次相補フィルタ (`attitude_math::update`)

バイアス除去後の角速度 `(ω - b)` を実測サンプル間隔 `Δt` で積分して予測角を作り、加速度ノルムが重力範囲内（`accel_ok == true`）のときのみ重力方向角へ時定数 `τ_g = gyro_tau_s` で補正します（`wrap` は `(-π, π]` への最短角度正規化）。

```text
ロール・ピッチ・ヨー角速度:
  roll_rate  = ω_x - b_x
  pitch_rate = ω_y - b_y
  yaw_rate   = ω_z - b_z

重力加速度からの観測角 (accel_ok 時):
  acc_pitch = atan2(-a_x, sqrt(a_y^2 + a_z^2))
  acc_roll  = atan2( a_y, a_z)

相補フィルタ更新 (c = Δt / (τ_g + Δt)):
  pitch_pred = wrap(pitch_prev + pitch_rate * Δt)
  pitch      = wrap(pitch_pred + c * wrap(acc_pitch - pitch_pred))   [accel_ok == false なら pitch_pred]
  (roll も同式)
```

出力された姿勢は `ImuAttitudeSource::attitude(nowUs)` で **50 ms 以内** のサンプルのみ `fresh = true` として扱われます。

---

## 3. 六節リンク順運動学・解析ヤコビアン・VMC (`control/estimator/LegKinematics.cpp`)

### 3.1 モータ軸から機構入力角への変換 (`LegKinematics::motorToJoint`)

片脚2台の RS06（軸0=A、軸1=B）のモータ角 `q_motor`・角速度 `dq_motor` から、外部チェーン歯数比 `r = drivingTeeth / drivenTeeth`（設計仕様 16:24 = `2/3`）、回転方向 `s_i ∈ {-1, +1}`、モータ零点 `q_motorZero`、機構オフセット角 `q_jointOffset` を用いて機構入力角 `q_0, q_1` を求めます。

```text
q_i  = r * s_i * (q_motor[i] - q_motorZero[i]) + q_jointOffset[i]
dq_i = r * s_i * dq_motor[i]                                         (i = 0, 1)
```

### 3.2 閉リンク順運動学と解析ヤコビアン `J` (`LegKinematics::forward`)

コードには用途に応じて2種類の幾何モデルが実装されており、`ControlDomain::Physical`（実機駆動経路）では **`CadSixbarCandidate`（かつ `geometryVerified == true`）のみ**が許可されます。

**(A) 実機候補モデル：`LegGeometryModel::CadSixbarCandidate` (`forwardCadCandidate`)**
CADの同軸・二重平行四辺形六節リンク（有効リンク長各 0.22 m、最大伸長 0.44 m）に基づく閉形式解です。多回転折返しを隠さないよう `|q_0|, |q_1| <= π` を要求し、半差角 `δ = (q_0 - q_1) / 2` が可動評価域 `[arccos(400/440), arccos(200/440)]`（脚長 `0.20〜0.40 m` 相当）にあるとき閉形式で計算します。

```text
δ      = 0.5 * (q_0 - q_1)
L      = 0.44 * cos(δ)                 [脚長 lengthM]
θ_body = 0.5 * (q_0 + q_1)             [車体相対脚角 thetaBodyRad]

解析ヤコビアン J = ∂[L, θ_body]^T / ∂[q_0, q_1]:
  J = [ J_L[0]   J_L[1] ] = [ -0.22 * sin(δ)   +0.22 * sin(δ) ]
      [ J_θ[0]   J_θ[1] ]   [      0.5              0.5       ]

脚伸縮速度・車体相対角速度:
  dL      = J_L[0] * dq_0 + J_L[1] * dq_1
  dθ_body = 0.5 * dq_0 + 0.5 * dq_1

足先直交座標 (股関節原点基準):
  footXM =  L * sin(θ_body)
  footYM = -L * cos(θ_body)
```

**(B) ホスト検証モデル：`LegGeometryModel::Fixture` (`forwardCore`)**
SIL・単体数学検証用の平面5節閉リンク（固定軸 `A=(0,0)`・`B=(baseSpanM, 0)` からの2円交点モデル）です。左右ロッド外積による特異姿勢判定（`Singular`）と陰関数微分による厳密な解析ヤコビアンを持ち、VMCエネルギー保存や状態機械テストの基準器として使われます（実機駆動には昇格禁止）。

### 3.3 VMC（Virtual Model Control）変換 (`LegKinematics::virtualToJointTorque`)

仮想脚の軸方向支持力 `F_axial` [N] と回転方向股関節トルク `τ_pitch` [Nm] を、同じ周期のヤコビアン転置 `J^T` によって機構入力軸トルク `τ_joint[0..1]` [Nm] へ変換します。

```text
[ τ_joint[0] ]   [ J_L[0]   J_θ[0] ] [ F_axial ]
[ τ_joint[1] ] = [ J_L[1]   J_θ[1] ] [ τ_pitch ]
```

---

## 4. 車輪オドメトリと6状態スナップショット (`WheelOdometry.cpp`, `StateEstimator.cpp`)

### 4.1 車輪エンコーダ連続積算と並進換算 (`C620Motor.cpp`, `WheelOdometry.cpp`)

C620 が返す 1回転 `8192` カウントの生角度に対し、受信間隔が `maxCaptureGapUs`（最大 20 ms）未満かつ半周ちょうど（`|Δraw| == 4096`）でないことを確認して 64bit 累積カウント `counts` を更新します。車輪半径 `r_w = wheelRadiusM`、減速比 `G_w = motorRevsPerWheelRev`、回転方向 `dir ∈ {-1, +1}` から左右並進位置・速度を算出します。

```text
metersPerTurn = (2 * π * r_w / G_w) * dir

x_wheel[k] = (metersPerTurn / 8192) * counts[k]
v_wheel[k] = (metersPerTurn / 60)   * rpm[k]       (k = 0:左, 1:右)
```

### 4.2 世界鉛直基準への変換と LQR 6状態ベクトル (`StateEstimator::update`)

IMU（鮮度 50 ms）、RS06 4軸（鮮度 30 ms）、C620 2軸（鮮度 20 ms）がすべて揃っていることを検査し、機体 Pitch 角 `φ` を差し引いて**世界鉛直基準の仮想脚角 `θ`** を求め、`ControlSnapshot` を生成します。

```text
左右各脚の鉛直基準脚角・角速度:
  θ[k]     = θ_body[k]  - φ
  dθ[k]    = dθ_body[k] - dφ          (k = 0:左, 1:右)

車体並進位置・速度:
  x_b = 0.5 * (x_wheel[0] + x_wheel[1])
  v_b = 0.5 * (v_wheel[0] + v_wheel[1])

LQR 6状態ベクトル x (BalanceControl.cpp : lqrState):
  x[0] (LqrTheta)     = 0.5 * (θ[0] + θ[1])      [左右平均 鉛直脚角 rad]
  x[1] (LqrThetaRate) = 0.5 * (dθ[0] + dθ[1])    [左右平均 鉛直脚角速度 rad/s]
  x[2] (LqrPosition)  = x_b                      [車体前後位置 m]
  x[3] (LqrVelocity)  = v_b                      [車体前後速度 m/s]
  x[4] (LqrPitch)     = φ                        [機体Pitch角 rad]
  x[5] (LqrPitchRate) = dφ                       [機体Pitch角速度 rad/s]
```

同時に `StateEstimator::checkJointRanges()` と `checkMechanismSafety()` が4関節の可動範囲と角速度込みの制動停止余裕（`q + dq * t_stop` 等）を独立評価し、逸脱時は状態機械へ `MechanismSafety::Unsafe` を通知します。

---

## 5. バランシング制御則の8ステップ (`BalanceControl.cpp` & `MotorCommand.cpp`)

`BALANCING` 状態では、毎周期以下の **Step 1〜Step 8** がこの順番で実行されます（**Step 0** は ARM 開始時に1回だけ実行）。

### Step 0: ARM時の現在脚長目標ラッチ (`BalanceControl::initialize`)
ARM時の急激な脚伸縮ジャンプを防ぐため（MOTOR-159）、ARM要求周期の左右実脚長 `(L_L, L_R)` から共通目標と初期左右差を捕捉し、Yaw PI 積分器をクリアします。

```text
L_common   = 0.5 * (L_L + L_R)
ΔL_half    = 0.5 * (L_L - L_R)
L_ref_left = L_common + ΔL_half,   L_ref_right = L_common - ΔL_half
```

### Step 1: 移動位置基準の更新と誤差クランプ (`BalanceControl::advancePositionReference`)
操作者の目標前後速度 `v_target` に応じて位置目標 `x_ref` を進めます。停止中（`v_target == 0`）は外乱や坂道で流されないよう目標位置を保持し、走行中・飽和中に位置目標が機体から無限に離れて暴走しないよう `±e_max`（`max_position_error_m`）でクランプします。

```text
v_target == 0 のとき:  x_ref = clamp(x_ref_prev, x_b - e_max, x_b + e_max)
v_target != 0 のとき:  x_ref = x_b + clamp((x_ref_prev - x_b) + v_target * Δt, -e_max, +e_max)
```

### Step 2: 6状態・2入力 離散LQR (`computeLqrCore`)
オフラインPC（`tools/physical_candidate.py` / `linear_sim.py`）で 2 ms 離散系から設計した `2×6` ゲイン行列 `K` と平衡点 `(θ_eq, φ_eq, u_eq)` を用い、**左右車輪の合計トルク `T_wheel_total`** と **左右股関節の仮想合計トルク `T_hip_total`** を算出します。

```text
目標状態:  x_des = [ θ_eq,  0,  x_ref,  v_target,  φ_eq,  0 ]^T
状態誤差:  e = x - x_des   (ただし e[2] = clamp(e[2], -e_max, +e_max))

LQR出力:
  [ T_wheel_total ]   [ u_eq[0] ]       [ e[0..5] ]
  [ T_hip_total   ] = [ u_eq[1] ] - K * [         ]
```

### Step 3: 固定脚長 PD ＋ Roll PD ＋ 重力補償 (`computeLegSupportCore`)
目標微分キックを避けるため、D項は実測の脚伸縮速度 `dL` と Roll 角速度 `roll_rate` のみを使用します（Roll角目標は水平 `0 rad`）。これに非負の重力支持フィードフォワード `F_gravity` を加え、左右脚の軸方向仮想支持力 `F_L, F_R` [N] を得ます。

```text
F_roll = -Kp_roll * roll - Kd_roll * roll_rate

F_L = Kp_leg * (L_ref_left  - L_L) - Kd_leg * dL_L + F_gravity + F_roll
F_R = Kp_leg * (L_ref_right - L_R) - Kd_leg * dL_R + F_gravity - F_roll
```

### Step 4: 倒立優先の車輪共通トルク配分 (`allocateWheelsCore`)
旋回よりも**倒立維持（前後バランス）を最優先**するため、まず左右車輪の許容上限 `T_max_L, T_max_R` の小さい方で共通倒立トルク `T_base` を確保し、残った余裕 `ΔT_avail` だけを次段の Yaw 旋回に割り当てます。

```text
T_base_lim = min(T_max_L, T_max_R)
T_base     = clamp(0.5 * T_wheel_total, -T_base_lim, +T_base_lim)
ΔT_avail   = min(T_max_L - |T_base|, T_max_R - |T_base|)
```

### Step 5: 条件付き積分 Yaw PI と左右車輪トルク確定 (`stepYawCore`)
BNO055 ジャイロの Yaw 角速度 `ψ_dot` を目標 `ψ_dot_target` へ追従させます。車輪余力 `ΔT_avail` を超えて飽和が悪化する方向への積分のみを凍結（アンチワインドアップ）し、左車輪は減算・右車輪は加算（`+Z` 左旋回が正）で配分します。

```text
e_ψ    = ψ_dot_target - ψ_dot
P_ψ    = Kp_yaw * e_ψ
I_cand = clamp(I_old + Ki_yaw * e_ψ * Δt, -I_max, +I_max)

条件付き積分凍結:
  (P_ψ + I_cand > +ΔT_avail かつ I_cand > I_old) または
  (P_ψ + I_cand < -ΔT_avail かつ I_cand < I_old) のとき I_next = I_old、それ以外は I_next = I_cand

ΔT_yaw    = clamp(P_ψ + I_next, -ΔT_avail, +ΔT_avail)
T_wheel_L = T_base - ΔT_yaw
T_wheel_R = T_base + ΔT_yaw
```

### Step 6: 左右脚 VMC 変換 (`LegKinematics::virtualToJointTorque`)
LQR が出力した仮想股関節合計トルクを左右均等 `0.5 * T_hip_total` に分け、各脚の解析ヤコビアン転置 `J_k^T` で4つの機構関節トルク（左A, 左B, 右A, 右B）へ変換します。

```text
[ τ_joint_left_A  ] = J_left^T  * [ F_L               ]
[ τ_joint_left_B  ]               [ 0.5 * T_hip_total ]

[ τ_joint_right_A ] = J_right^T * [ F_R               ]
[ τ_joint_right_B ]               [ 0.5 * T_hip_total ]
```

### Step 7: ガスシリンダ（ガスばね）補助トルク補償 (`GasCylinderCompensation`)
設定で `gasCylinder.installed == true` の場合のみ、リンク姿勢に応じたばね補助トルク `τ_assist[0..3]` を計算し、モータが重複して力を出さないよう機構関節トルクから差し引きます（未装着設定時は `0`）。

```text
τ_joint[i] = τ_joint[i] - τ_assist[i]   (i = 0..3)
```

### Step 8: モータ軸トルク・電流換算と軸別飽和 (`MotorCommand::evaluate` → 各 Codec)
最後に、機構側の要求トルクを各アクチュエータの指令単位へ換算して軸別にクリップします（減速比の二重適用を防ぐため、起動時に運動学側との整合を `1e-5` 精度で検査しています）。

```text
RS06 脚4軸 (motorRevsPerJointRev = drivenTeeth / drivingTeeth = 1 / r):
  τ_motor[i] = clamp(τ_joint[i] * motorDirection[i] / motorRevsPerJointRev[i], -τ_max[i], +τ_max[i])
  → Rs06Codec::encodeTorque (Type 1: ±36 Nm → uint16 [0..65535], Kp=0, Kd=0)

C620 車輪2軸 (wheelTorqueNmPerAmp [Nm/A] はモータ定数×減速比×効率の一体換算値):
  I_wheel[k] = clamp(T_wheel[k] * currentDirection[k] / wheelTorqueNmPerAmp[k], -I_max[k], +I_max[k])
  → C620Codec::encodeCurrent (0x200: ±20 A → int16 [-16384..+16384], ID3/ID4=0)
```
