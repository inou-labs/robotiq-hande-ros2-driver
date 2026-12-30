# robotiq-hande-ros2-driver

Robotiq **Hand-E** の ROS 2（Jazzy）ドライバ。グリッパを**腕のフランジのコネクタ**につなぎ、腕の制御盤が流す
RS485（TCP の上の Modbus RTU）で指令する。PC とグリッパの間に USB-RS485 は要らない。

A ROS 2 (Jazzy) driver for the Robotiq Hand-E wired to the robot's **flange connector**; it speaks Modbus RTU through the
arm controller's RS485-over-TCP forwarding. Not affiliated with Robotiq.

> **実機では、Nova 2s で状態の読みと初期化を1回ずつ試しただけ（2026-12-30）。掴む・離す・停止は試していない。** 自動の
> テストは偽の Hand-E（マニュアルの文から作ったもの）だけが相手。
> 最初に動かすときは、低い力と速さで、停止を手元に置いた人が立ち会うこと。非常停止・安全回路の代わりにはならない。

| パッケージ | 中身 |
|---|---|
| `hande_msgs` | メッセージ・サービス・アクション |
| `hande_driver` | ノード（rclpy）、起動ファイル、設定のひな形、偽の Hand-E |

## つなぎ方

グリッパの工場設定は 115200 bps・8N1・ユニット 9。電源（24 V）もフランジから取る。

| 腕 | `host` / `port` | 制御盤の側ですること（人がする） | 確かめたか |
|---|---|---|---|
| UR e-Series（UR5e） | 腕の IP / `54321` | **ToolComm Forwarder URCap** を入れる。Installation の Tool I/O で制御を User、Tool Output Voltage 24 V、通信を 115200・パリティなし・ストップ 1・RX idle 1.5・TX idle 3.5 | 実機未確認 |
| Dobot Nova 2s | 腕の IP / `60000`（末端の透過転送） | 末端の電源を入れ、末端の RS485 を 115200・N・1 にする | 外の PC から 60000 に届き、状態を読めた（2026-12-30）。**Dobot+ の Robotiq のプラグインは外す**（約 1 秒ごとに同じ線で問い合わせ、答えが混ざる） |

- UR では **Robotiq の URCap と同時に使えない**（同じ RS485 を取り合う）。Robotiq の URCap を外す。
- ドライバは電源も通信の設定も変えない。答えが無ければ、つながらないと言って終わる。
- 54321・60000 には認証が無い。同じネットワークの誰でもグリッパに指令できるので、腕のネットワークを分けておく。
- **腕の制御盤の電源が切れると、グリッパの電源も切れる。** 初期化が要る状態に戻り、ドライバは unknown にする。

## 動かす

```bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build && source install/setup.bash

# 偽の Hand-E（127.0.0.1 の空いたポート。host:port を1行出す）
ros2 run hande_driver fake_hande

# 本物：config/hande_template.yaml を写して FILL_IN を埋める
ros2 launch hande_driver hande_driver.launch.py params_file:=/absolute/path/to/hande.yaml
```

ノードは **SROS2（Enforce、enclave `/hande_driver`）が効いていなければ起動しない**。偽物を相手にするときだけ
`unsecured_for_fake_only: true` を書ける（`host` がループバックでなければ断る）。

## インタフェース（`/hande_driver` の下）

| 名前 | 型 | すること |
|---|---|---|
| `~/initialise` | `InitialiseGripper` | グリッパ自身の初期化。**指が端から端まで動き、持っている物は落ちる** |
| `~/grip` | `GripFingers` | 閉じる |
| `~/release` | `ReleaseFingers` | 開の幅へ |
| `~/move_to` | `MoveFingers` | 指定の幅へ |
| `~/stop` | `StopFingers` | 止めて、静止を見て確かめる |
| `~/get_state` | `GetFingerState` | 今読んで状態を返す |
| `~/reconcile` | `ReconcileFingers` | 人が見た幅を言う。指令はしない |
| `~/state`（トピック） | `FingerState` | 周期的な状態 |

- 力は 20〜185 N、速さは 20〜150 mm/s（設定の上限がこれより低ければその上限まで）。範囲の外は丸めずに断る。
- **受理は到着ではない。** 結果の `outcome` は、指令の後の読みで決める。
- **自動で初期化しない。** 電源を入れた後は `uninitialised` で、`~/initialise` を呼ぶまで指令を断る。
- 結果が分からなくなれば `unknown`。`~/stop` で止まったのを確かめ、人が指を見て `~/reconcile` するまで動かさない。
  **開ききっていない指で起動しただけなら断らない。** 何か持っていれば、`~/release` や `~/initialise` で落ちる：動かす前に
  指を見るのは、操作する人。グリッパが「物に当たって止まった」と言っているときの初期化だけは、離すまで断る。
- 名前（`/hande_driver/...`）は変えられない。SROS2 の権限がこの名前を守っている。
- `holding` の `force_n` は指令した力で、測った力ではない。

## 両端を測る

`open_position_count`・`closed_position_count` は、開ききった・閉じきったときの位置の読み（0〜255）。0 と 255 とは
限らない（マニュアルの実例は、開き終えて 13）。初めは仮に 0 と 255 を書く。

1. グリッパの電源を入れ直す（未初期化に戻る）。指の間に何も無いことを確かめて、ドライバを起動する。
2. `~/initialise` を呼ぶ。終わったら `~/state` の `detail` の `position reading N/255` を読む：開いた端の値。
3. `~/grip` を 20 N・20 mm/s で呼ぶ。終わった後の `position reading`：閉じた端の値。仮の値のままなので、結末が
   `stopped_part_way` になってもよい。
4. `~/release` で開き、2 の値に戻ることを見る。2 つの値を設定に書いて起動し直す。

## 開発

`colcon test` はハードウェアも認証情報も要らない。設計は [docs/driver-design.md](docs/driver-design.md)、
開発の規則は [AGENTS.md](AGENTS.md)。ライセンスは Apache-2.0。

出典：Robotiq「Hand-E Instruction Manual」（2024-04-02 版）、
[Universal_Robots_ToolComm_Forwarder_URCap](https://github.com/UniversalRobots/Universal_Robots_ToolComm_Forwarder_URCap)、
[Dobot TCP-IP-Protocol-6AXis-V4](https://github.com/Dobot-Arm/TCP-IP-Protocol-6AXis-V4)。
