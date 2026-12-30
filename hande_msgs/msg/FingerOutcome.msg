# 指の状態。語は Web アプリ（Inou Robot Studio の arm-server/port.ts）の GripState と同じ。
#
# 幅は Hand-E の位置（gPO、0〜255）から hande_driver が mm に直したもの。
# force_n は「このドライバが指令した力」で、測った力ではない。holding のときだけ 0 でない。
# 0 は「力は分からない・指令していない」。reconcile の後は 0（人が申告した力は写さない）。
#
# idle：何も指令していない。幅は最後に分かった値
# closing / opening：指令の途中（受理は到着ではない）
# initialising：グリッパ自身の初期化（activation）の途中。幅は分からない
# holding：閉じる途中で物に当たって止まったとグリッパが言った（gOBJ が 2）
# open：開の幅に着いた
# arrived：指定の幅に、何にも当たらず着いた（MoveFingers）
# closed_on_nothing：閉じきって何にも当たらなかった（薄い物は掴めていてもこうなりうる。マニュアル 4.4.1）
# stopped_part_way：途中で止まった（止めた・届かなかった）。why に理由
# uninitialised：未初期化で、止まっているのを見た。指の指令は断る
# unknown：分からない。停止の負債がある。why に理由
string KIND_IDLE=idle
string KIND_CLOSING=closing
string KIND_OPENING=opening
string KIND_INITIALISING=initialising
string KIND_HOLDING=holding
string KIND_OPEN=open
string KIND_ARRIVED=arrived
string KIND_CLOSED_ON_NOTHING=closed_on_nothing
string KIND_STOPPED_PART_WAY=stopped_part_way
string KIND_UNINITIALISED=uninitialised
string KIND_UNKNOWN=unknown

string kind
bool width_known
float64 width_mm
float64 force_n
string why
