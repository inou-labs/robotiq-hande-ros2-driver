# robotiq-hande-ros2-driver 開発ルール

Robotiq Hand-E の ROS 2（Jazzy）ドライバ。`inou-robot-studio-ros2` の監督ノードだけが呼ぶ前提で作る。
名前・フィールド・状態の語は、同じ監督ノードが中継する RGI のドライバとそろえてある：変えるときは両方と相談する。

## 安全

- **実機につながるコマンド（ノードの起動を含む）は、人の明示の指示なしに実行しない。** 確かめは
  `hande_driver/hande_driver/fake_hande.py` で行う。偽物で通ることは実機の確認ではない。
- `host`・物理量のパラメータに既定値を足さない。推測で相手を選ばない。
- **書き込みは1回だけ送る。** 答えが無ければ unknown にして停止を負債にする。訊き直してよいのは読みだけ。
- **受理は到着ではない。** 終わりは、`settle_ms` の後の、位置の要求の写しが合う読みで決める。停止は、間を空けた2回の
  読みで静止を見て言う。
- **rACT を 0 から 1 にする書き込みは `~/initialise` からだけ。** リセットの中のグリッパには停止の書き込み
  （rACT = 1）も初期化の合図になるので、停止の前に状態を読み、リセットの中なら何も書かない。
- 自動の開放（rATR）は使わない。
- SROS2 の確かめと、`unsecured_for_fake_only` のループバックの確かめを弱めない。

## 書き方

- `ament_cmake`＋rclpy、Python 3.12。レジスタとビットは `registers.py`・`modbus.py`・`tcp_link.py` に閉じ込め、外へは
  mm・N・mm/s で出す。物理量は名前に単位を持たせる。
- 指の規則（`fingers.py`）は ROS を知らず、時計を差し替えて試せる形に保つ。
- このリポジトリは**公開**。個人名・連絡先・IP アドレス・現場の情報を書かない。

## Git・検証

- git flow：トピックブランチは `develop` から、PR は `develop` へ。`main`・`develop` に直接コミットしない。
- CI は ros:jazzy のコンテナで `colcon build`・`colcon test`。何を確かめていないかも PR に書く。
