# 休日印刷パッケージガイド（CAD v0 リハーサル用）

> [!WARNING]
> **重要（CAD v0 の位置付け）**
> 本パッケージで印刷する部品は、[`cad/make_parts.py`](../cad/make_parts.py)（CAD v0）による **仮の MG90S 寸法（ASSUMED）** に基づく **組立リハーサル・嵌合確認用** です（詳細は [FRAME_DESIGN.md](FRAME_DESIGN.md) および [cad/README.md](../cad/README.md) を参照）。
> 最終的な嵌合・クリアランスは実物到着・当日実測（Issue #17）の結果に依存するため、**最終組立てグレードではありません**。実測値を反映した **CAD v1** への更新後に再印刷が必要になる可能性があります。

> [!CAUTION]
> **CadQuery 出力と Fusion 360 移植版の穴形状の差について**
> 現状の CadQuery（[`cad/make_parts.py`](../cad/make_parts.py)）出力の STL / STEP では、リンクの軸穴が無く、デッキの穴は底が 0.5 mm 残り、サーボブラケットの軸穴は前面壁が 2 mm 残ります。CadQuery 出力から印刷した部品は、これらの穴をドリル等で貫通させる加工が必要です。一方、Fusion 360 移植版（[`cad/fusion360/MiniQuadruped/MiniQuadruped.py`](../cad/fusion360/MiniQuadruped/MiniQuadruped.py)）および [`cad/fusion360/exports/`](../cad/fusion360/exports/) のエクスポートでは、これら3種とも貫通穴になっています。

組立手順・安全ルール（3歳児との共同作業分担を含む）は [ASSEMBLY_STEPS.md](ASSEMBLY_STEPS.md) を参照してください。

## 全体イメージ

![ミニ四脚ロボット全体イメージ（MuJoCo モデル・ニュートラル姿勢）](images/mini_quadruped_overview.png)

- 生成元：[`simulation/mini_quadruped.xml`](../simulation/mini_quadruped.xml)（[`tools/make_mjcf.py`](../tools/make_mjcf.py) 生成）を MuJoCo でオフスクリーンレンダリング。
- 姿勢：ニュートラル立脚姿勢（[BRINGUP.md](BRINGUP.md#stage-b---per-servo-calibration-issue-4) の参照値：股関節 -33.5°、膝 +60.8°、股関節高 95 mm）。
- 色分け：青＝上下デッキ、橙＝アッパーリンク（L1 = 50.0 mm）、緑青＝ロワーリンク（L2 = 60.0 mm）。※簡易運動学・動力学モデルのため、サーボブラケット・スペーサー・基板・配線は描画に含まれていません。

## 使用プリンタと FlashPrint 共通推奨設定

| 項目 | 設定値・条件 |
|---|---|
| 3D プリンタ | FLASHFORGE Adventurer 3（造形エリア 150 × 150 × 150 mm） |
| スライサ | FlashPrint |
| フィラメント | PLA |
| ノズル温度 | 200–210 ℃ |
| レイヤー高さ | 標準 0.2 mm（`servo_bracket` のみ 0.12–0.15 mm） |
| シェル（壁） | 3 |
| インフィル | `deck` 20% / `upper_link`・`lower_link`・`servo_bracket` 40% / `spacer` 30% / `servo_dummy` 15% |
| サポート | 形状上必要な部品のみ（下表に部品別で明記） |
| ブリム / ラフト | `deck` は反り防止のためブリムまたはラフトを使用 |

- CAD 部品の最大寸法は `deck` の 116.0 mm であり、Adventurer 3 の造形エリア（150 mm）および設計上限（140 mm、[FRAME_DESIGN.md](FRAME_DESIGN.md)）に余裕をもって収まります。
- STL / STEP の生成手順は [cad/README.md](../cad/README.md) を参照してください。[`cad/make_parts.py`](../cad/make_parts.py) を実行すると `cad/out/` に全6種の `.step` と、`servo_dummy` を除く5種の `.stl` が出力されます（`servo_dummy` は `.step` のみ出力されるため、必要に応じて STL 変換してスライサへ読み込みます）。
- 印刷前に `python3 tools/cad_preprint_summary.py` を実行すると、現在の CAD 定数と未計測項目の状況を確認できます（[cad/README.md](../cad/README.md#pre-print-summary)）。

## 部品別印刷一覧（計 19 個）

`cad/make_parts.py` の実測バウンディングボックスおよび [`cad/assembly_check.py`](../cad/assembly_check.py) の配置仕様に基づきます。

| 部品 | 数量 | サイズ (mm) | 造形向き | レイヤー高さ | シェル | インフィル | サポート | ブリム / ラフト | 想定役割 |
|---|---:|---|---|---|---|---:|---|---|---|
| `servo_dummy` | 1 | 25.0 × 34.0 × 18.0 | 本体底面（-Y 端）をベッド接地し縦置き（ホーン上端） | 0.2 mm | 3 | 15% | あり（上端ホーンの張り出し下面のみ） | ブリム推奨（接地面が小さいため） | 嵌合確認ゲージ（**最初に印刷**。ブラケットポケットのはめ合い事前確認用） |
| `servo_bracket` | 4（**通常 2 + スライサ反転 2**） | 29.6 × 35.4 × 19.2 | ポケット開口を上向き（シャフト穴のある前面壁をベッド接地） | 0.12–0.15 mm | 3 | 40% | 基本不要（ポケット上向きで内部オーバーハングなし。底面付近の横向き M3 穴 φ3.2 mm は必要に応じて確認） | なし（定着が不安ならブリム） | サーボ保持ブラケット（左脚 FL/RL 通常×2、右脚 FR/RR ミラー反転×2） |
| `upper_link` | 4 | 16.0 × 5.0 × 66.0 | 横置き（16.0 × 66.0 mm の幅広面をベッド接地し、積層線が曲げ方向を横切らない向き） | 0.2 mm | 3 | 40% | 不要 | なし | 上脚リンク（股関節軸〜膝軸間 L1 = 50.0 mm 固定） |
| `lower_link` | 4 | 14.0 × 14.0 × 82.0 | 横置き（幅広面下向きで積層線を長手方向へ揃える。※1） | 0.2 mm | 3 | 40% | あり（幅広面下向き時はプレート下面の 4.5 mm 段差部。※1） | なし（※1 の側面面一置き時はブリム推奨） | 下脚リンク（膝軸〜足先 L2 = 60.0 mm 固定、先端にフラットなフットパッド） |
| `deck` | 2 | 116.0 × 78.0 × 3.0 | 平置き（116.0 × 78.0 mm 面をベッド接地） | 0.2 mm | 3 | 20% | 不要 | **ブリムまたはラフト**（反り防止） | 上下メインデッキ（上下同一形状。上：基板搭載、下：脚ブラケット取付、中間：バッテリー収容） |
| `spacer` | 4 | 10.0 × 10.0 × 28.0 | 縦置き（M3 貫通穴を垂直） | 0.2 mm | 3 | 30% | 不要 | ブリム推奨（φ10 mm × 高さ 28 mm で細長いため転倒防止） | デッキ間スペーサー（暫定高さ 28.0 mm。手持ちの M3 スタンドオフで代替可） |
| **合計** | **19** | — | — | — | — | — | — | — | **リハーサル・嵌合確認用 1 セット** |

- **左右ミラー反転について**：[`cad/assembly_check.py`](../cad/assembly_check.py) では左脚（FL/RL、`ys > 0`）を通常配置、右脚（FR/RR、`ys < 0`）を XZ 平面でミラー反転（`mirror("XZ")`）して配置しています。そのため `servo_bracket` 4 個は **FlashPrint で通常 2 個 + ミラー反転 2 個** として造形してください。
- **ブラケット数量の補足**：本リハーサルパッケージの 4 個は [FRAME_DESIGN.md](FRAME_DESIGN.md#part-split) の股関節ブラケット L/R（2 + 2）に対応します。なお [ASSEMBLY.md](ASSEMBLY.md) のフル 8 サーボ構成では膝側にも同形状のブラケット（計 8 個＝通常 4 + 反転 4）を使用する前提のため、実測後の CAD v1 本印刷時は必要数を確認してください。
- **※1 `lower_link` の造形向き補足**：`lower_link` は厚さ 5.0 mm のプレート先端に幅 14.0 mm のフットパッドが片側 4.5 mm ずつ張り出しています。幅広面を下にして横置きする場合はプレート下面の 4.5 mm 段差にサポートを入れてください。プレートとフットパッドが面一になる 5.0 × 82.0 mm 側面をベッド接地すれば段差サポートは不要になりますが、接地面が細いためブリムを付け、横向き φ5.2 mm 穴の仕上がりを確認してください。

## 推奨印刷順

失敗時の手戻りとフィラメント消費を抑えるため、次の順で段階的に印刷します。

1. **ゲージ印刷（1 個）**
   - `servo_dummy` ×1
   - 最初に造形し、基準ゲージとして用意します（ホーン下面のサポート除去は大人が行います）。
2. **1 脚リハーサル印刷（3 個）**
   - `servo_bracket`（通常）×1 + `upper_link` ×1 + `lower_link` ×1
   - 造形後、`servo_dummy`（および当日に実物サーボが確認できた場合は実サーボ）を `servo_bracket` ポケットに手で差し込み、無理なく収まるか・リンク穴径や干渉に問題がないかを確認します。
   - きつい・ゆるい等の差異があれば黙って削らず、実測値を記録して CAD v1 更新に回します（[ASSEMBLY.md](ASSEMBLY.md#assembly-order)）。
3. **残りの印刷（15 個）**
   - `servo_bracket`（通常 ×1 + スライサ反転 ×2）
   - `upper_link` ×3、`lower_link` ×3
   - `deck` ×2（ブリムまたはラフト付き）
   - `spacer` ×4（ブリム推奨）

## 部品在庫の確認状況（2026-12-26 部品台帳ベース）

| 区分 | 品目・数量 | 状況・扱い |
|---|---|---|
| 在庫確認済み | PCA9685 ×2 | 部品台帳にて確認済み |
| 在庫確認済み | Arduino Nano 互換機 ×10 | 部品台帳にて確認済み |
| 在庫確認済み | UBEC（5V / 6V）×5 | 部品台帳にて確認済み |
| 在庫確認済み | 2S Li-Ion バッテリー（3000mAh ×2、5000mAh ×1） | 部品台帳にて確認済み（外形寸法は未計測、実測必須） |
| 在庫確認済み | M2 / M3 ネジセット、真鍮インサート、JST コネクタ | 部品台帳にて確認済み |
| **当日確認** | **サーボ（MG90S / 9g マイクロサーボ）** | **MG90S は部品台帳に未計上（購入保留中）。9g マイクロサーボ ×10 の記載はあるが未確認のため「当日確認」扱い** |

- サーボの数量・動作・寸法およびバッテリー・基板の寸法実測は、すべて [`session_plans/session1_arrival_inspection.json`](../session_plans/session1_arrival_inspection.json) および [SESSION1.md](SESSION1.md#section-0---arrival-inspection) の手順経由で実施してください。

## 関連ドキュメント

- [ASSEMBLY_STEPS.md](ASSEMBLY_STEPS.md) — 手作業向けの組立手順（子ども参加可 / 大人専用の分担・安全ルール・組立後チェック）
- [FRAME_DESIGN.md](FRAME_DESIGN.md) — フレーム設計仕様・ASSUMED 寸法・到着時実測リスト（Issue #17 / CAD v1）
- [ASSEMBLY.md](ASSEMBLY.md) — 印刷・組立ガイドおよびドライフィット受入基準（Issue #2）
- [SESSION1.md](SESSION1.md) — Session 1 実機ランブック（到着確認・フラッシュ・キャリブレーション・初回静止立ち）
- [BRINGUP.md](BRINGUP.md) — 電源安全ルール・ファームウェア立ち上げ・ベンチ試験手順
