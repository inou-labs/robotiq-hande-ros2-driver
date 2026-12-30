# hande_driver の今の状態（~/state に周期的に出し、~/get_state でも返す）。
std_msgs/Header header

bool connected
# robotiq-hande/modbus-unit-<n>。答えたユニットの番号だけで、シリアル番号も版も Modbus からは読めない。
string identity
FingerOutcome state
# 送った指令の終わりを見ていない・unknown。止めて（~/stop）、止まったのを見るまで指令も reconcile も断る。
bool stop_owed
bool command_in_flight
# 人が reconcile するまで断っている理由。空なら無い。
string awaits_reconciliation
# グリッパが最後に言ったこと：not_initialised / initialised / initialising / unreported
string initialisation
# 接続していて幅が分かっているか
bool healthy
string detail
# 呼び出しの集計（人が読むための行）
string[] timings
