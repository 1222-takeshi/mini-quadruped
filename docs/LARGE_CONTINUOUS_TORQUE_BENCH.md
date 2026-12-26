# Large Quadruped: Continuous Torque Bench Log (draft procedure)

**Status: draft, not executed.** No servo has been measured. Continuous
torque remains UNKNOWN and the thermal feasibility in
[LARGE_CONTINUOUS_TORQUE.md](LARGE_CONTINUOUS_TORQUE.md) section 6 stays
open. This page selects, buys or prints nothing and defines no pass/fail
criterion, no steady-state definition and no temperature limit.

It describes how to record item 2 of section 6 so the log can be summarised
with `tools/torque_thermal_log.py` (issue #86).

## Before a run (decided by the owner, not here)

- Stop conditions for the bench (temperature, current, time, smell or
  noise): **TBD**. A run does not start until they are written down.
- Acceptance criterion for continuous torque: **TBD**, decided before any
  result is seen (CONTRIBUTING.md).

## Setup to record

Write these as metadata lines at the top of the CSV:

    # source: bench            (or synthetic for test data)
    # mode: hold               (or cycle)
    # servo_class: ...
    # bus_voltage_v: ...
    # ambient_c: ...
    # torque_arm_cm: ...
    # mass_kg: ...
    # temp_sensor: ...         (servo feedback or external, and where)

## Log format

One header row, then one row per sample:

    time_s,temp_c,current_a,torque_kgcm,load_raw

- `torque_kgcm`: torque applied by the arm and weight. `load_raw`: the
  servo's own load feedback, as read. At least one of the two is required.
- Keep the units in the column names; the tool converts nothing.
- Leave a cell empty when a reading is missing; do not fill it in.

## Runs

1. **Hold**: hold the knee torques named in section 6 (26 and 20 kg-cm)
   with the arm horizontal, logging until a stop condition is met.
2. **Cycle**: repeat a load profile with the stance RMS named in section 6
   (52 and 41 kg-cm), logging the same columns.

Summarise each log with:

    python3 tools/torque_thermal_log.py LOG.csv

The summary reports gaps, missing cells, time faults, temperature rise and
torque/current statistics. It always ends with "Continuous torque: UNKNOWN";
interpreting a log against a criterion is a separate, later step.

---

## 追補：ログ解析の表示仕様変更（2026-12-26）

`tools/torque_thermal_log.py` の表示仕様は 2026-12-26 に次の 2 点で変更された。本追補は表示の意味と切り分け観点のみを追加し、数値・基準・新しい合否条件は設定しない。

### 1. `temp_c: no valid samples`

有効な `time_s` による絞り込み後に 1 行以上が残り、残った行に有効な温度値が 1 件もない場合、温度サマリ行を黙って省略せず、`temp_c: no valid samples` を明示する。これは「有効な温度サンプルが取得できなかった」という表示であり、熱的成立性の判定結果ではない。熱的成立性は未解決のままである。`temp_c` 列の欠落や列名不一致はヘッダエラーになる。

記録者は次に、残った行に有効な温度値がない原因候補を確認する：

- 温度センサの断線・接続不良・取得失敗
- 残った行の温度値が空・不正値・欠測値のみ
- 対象ファイル選択誤り、ログの途中で温度値が欠測

確認結果と対象ログを記録し、表示をそのまま残す。熱的成立性の判断や合否基準は未決定であり、この表示から新基準を作らない。

### 2. 有効な `time_s` 行が 0 件による集計不能エラー

ヘッダとモードの検証を通過した後、有効な `time_s` 行が 0 件の場合は、`error: cannot aggregate log: no valid timestamps (no row with a valid time_s)` を表示する。これは「集計対象となる有効な時刻行をツールが認識できなかった」という表示であり、集計結果がゼロや正常であることを意味しない。空ファイルの場合と、`time_s` 列の欠落や列名不一致の場合は、それぞれ別のエラーになる。

記録者は次に、次の原因候補を切り分ける：

- `time_s` 値が不正・欠測・解析不能のみ
- 誤ったファイルパス・対象ログ選択誤り・ファイル途中欠測
- ツール実行時の入力ファイル指定誤り

エラー文言、対象ログ、確認した切り分け結果を記録する。集計不能表示が出た場合、連続トルク自体は依然 UNKNOWN、熱的成立性は未解決、ベンチの停止条件と合否基準は未決定のままである。

### 記録欄テンプレートへの追加行案（欠測表示が出た場合）

```markdown
- 欠測表示（2026-12-26仕様）: [なし / temp_c: no valid samples / 有効な time_s 行が0件による集計不能エラー]
- 対象ログ・実行入力: [ファイル名または指定内容]
- 切り分け確認観点: [センサ断線 / 列名不一致 / 記録開始失敗 / time_s不正 / ファイル選択誤り / その他]
- 確認結果: [確認した内容と未確認の残り]
- 未決定事項: 連続トルク UNKNOWN；熱的成立性 未解決；ベンチ停止条件 未決定；合否基準 未決定
```

表示が出なかった場合は「なし」と記録し、対象ログ・実行入力を併記する。