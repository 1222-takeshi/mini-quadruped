# 組立手順書（休日リハーサル・手作業ガイド）

> [!WARNING]
> **重要（CAD v0 の位置付け）**
> 本手順書で扱う CAD v0 の 3D プリント部品（[PRINT_PACKAGE.md](PRINT_PACKAGE.md)）は、仮の MG90S 寸法（ASSUMED）で作られた **組立リハーサル・嵌合確認用** です（[FRAME_DESIGN.md](FRAME_DESIGN.md)・[cad/README.md](../cad/README.md) 参照）。
> 最終的な嵌合は実物実測（Issue #17）の結果に依存するため、**最終組立てグレードではありません**。実測後に CAD v1 で再印刷が必要になる可能性があります。

本手順は [ASSEMBLY.md](ASSEMBLY.md) と [BRINGUP.md](BRINGUP.md) をもとに、手で組み立てる流れを整理したものです。各ステップで **子ども（3歳児）と一緒にできる作業** と **大人のみで行う作業** を明確に分けています。

## 電源・安全ルール（全工程共通）

[BRINGUP.md の電源・安全ルール](BRINGUP.md#power-and-safety-rules-all-stages) を必ず守ってください。

- **サーボ電源の分離**：サーボ電源は必ず **2S Li-Ion バッテリー（7.4 V）→ UBEC（5–6 V 出力）→ PCA9685 の `V+` 端子** から供給します。**Arduino Nano の 5V ピンや USB からは絶対にサーボへ給電しないでください。**
- **共通グラウンド（Common GND）**：2S Li-Ion 負極、UBEC 出力 GND、PCA9685 GND、Arduino Nano GND（MPU-6050 を接続する場合はその GND も）を必ず共通接続します。共通 GND の未接続はサーボ誤動作の最も多い原因です。
- **配線中はバッテリー切断**：配線・差し替え・ネジ作業中は 2S Li-Ion バッテリーを必ず外しておきます。Li-Ion バッテリーの充電・保管はメーカー指示に従い、充電中は放置しないでください。膨張・発熱・異臭があれば直ちに電源を外し中止します。
- **初回通電は無負荷・1 個ずつ**：新しい配線の初回通電は、脚未装着またはスタンド等で脚を浮かせた無負荷状態で、サーボを 1 個ずつ接続して確認します。
- **ブラウンアウト時の即時停止**：サーボ動作時に Nano がリセットする場合は、ソフトウェアの不具合ではなくサーボ電源の電圧降下（ブラウンアウト）です。直ちに停止し、UBEC の電流定格と配線を見直します。
- **3 歳児との共同作業での安全境界**：
  - **大人のみ**：はんだ付け（必要時）、バッテリー / UBEC 配線、電源投入、サーボへの通電、カッター・ニッパー等の刃物作業、3D プリンタの高温部（ノズル・ベッド）操作とサポート除去、ファームウェア書き込み。
  - **子ども（必ず大人の目の届く範囲で）**：パーツの手渡し、安全な距離からの 3D プリンタ造形開始の見学、大人と一緒に部品やネジの種類分け（小さいネジ・真鍮インサートは誤飲防止のため必ず大人がそばで見守ること）。

## 事前準備・手持ち部品（2026-12-26 部品台帳ベース）

- **3D プリント部品（計 19 個）**：`deck` ×2、`servo_bracket` ×4（通常 2 + 反転 2）、`upper_link` ×4、`lower_link` ×4、`spacer` ×4、`servo_dummy` ×1（詳細・印刷順は [PRINT_PACKAGE.md](PRINT_PACKAGE.md)）。
- **台帳確認済みの電子・機構部品**：PCA9685 ×2、Arduino Nano 互換機 ×10、UBEC（5V / 6V）×5、2S Li-Ion バッテリー（3000mAh ×2、5000mAh ×1）、M2 / M3 ネジセット、真鍮インサート、JST コネクタ。
- **当日確認する部品（サーボ）**：MG90S サーボは部品台帳に未計上（購入保留中）です。台帳に 9g マイクロサーボ ×10 の記載はありますが未確認のため、サーボは **当日確認** とします。当日にサーボが用意できている場合も、数量確認・サーボテスターでの全数動作確認・寸法実測はすべて [`session_plans/session1_arrival_inspection.json`](../session_plans/session1_arrival_inspection.json) および [SESSION1.md](SESSION1.md#section-0---arrival-inspection) 経由で実施してください。
- **工具・機材**（[SESSION1.md](SESSION1.md) / [ASSEMBLY.md](ASSEMBLY.md) より）：デジタルノギスまたは定規、精密プラスドライバー、スタンドまたはブロック（脚が机に付かない高さ）、PC・USB（mini-B）ケーブル、サーボテスター（任意）。

---

## ステップ別組立手順

### Step 0: 印刷開始と当日部品・寸法の確認

- **必要なもの**：FLASHFORGE Adventurer 3、PLA フィラメント、デジタルノギスまたは定規、手持ち部品一式、サーボテスター（任意）
- **子どもと一緒にできる作業**：
  - 3D プリンタから安全な距離を保って造形開始を見学する。
  - 造形が終わり十分に冷めた部品をトレイに並べる。
- **大人のみで行う作業**：
  - プリンタの高温ノズル・ベッドの操作、冷めた造形物の取り外し、ニッパーやカッターによるサポート・ブリム除去。
  - [PRINT_PACKAGE.md](PRINT_PACKAGE.md#推奨印刷順) に沿って `servo_dummy` → 1 脚分 → 残りの順で印刷する。
  - サーボの有無を当日確認し、[`session_plans/session1_arrival_inspection.json`](../session_plans/session1_arrival_inspection.json) および [SESSION1.md](SESSION1.md#section-0---arrival-inspection) の手順でサーボ・バッテリー・PCA9685・Nano の実測を行う。
- **チェックポイント**：
  - [ ] 造形物に大きな反り・層割れがなく、サポート跡のバリが取り除かれている。
  - [ ] サーボ有無の当日確認結果と実測値が記録手順（[SESSION1.md](SESSION1.md#section-0---arrival-inspection)）へ引き継がれている。

### Step 1: 部品の仕分けとブラケットの仮嵌合（ドライフィット）

- **必要なもの**：印刷部品（`servo_dummy`、`servo_bracket` 通常×2・反転×2、`upper_link` ×4、`lower_link` ×4、`deck` ×2、`spacer` ×4）、当日確認済みのサーボ（ある場合）、M2 / M3 ネジセット
- **子どもと一緒にできる作業**：
  - 印刷部品を同じ形ごとに並べる（リンク、スペーサー、デッキなど）。
  - 大人に見守られながら、使うネジやパーツを 1 つずつ大人へ手渡す（口に入れないよう必ず大人が横で管理）。
- **大人のみで行う作業**：
  - 残ったサポート跡やバリの刃物仕上げ。
  - `servo_bracket` の通常 2 個（左脚 FL/RL 用）と反転 2 個（右脚 FR/RR 用）を左右で仕分ける。
  - `servo_dummy`（および当日確認できた実サーボ）を各 `servo_bracket` ポケットへ手で差し込む。**力を入れて押し込まないこと**。
  - きつい場合は黙って削らず、部品名とポケット実測値を Issue #2 / Issue #17 に記録して CAD v1 修正へ回す（[ASSEMBLY.md](ASSEMBLY.md#assembly-order)）。
- **チェックポイント**：
  - [ ] `servo_bracket` が通常 2 個・反転 2 個に分かれている。
  - [ ] `servo_dummy`（または実サーボ）が無理な力なしにポケットへ収まる。差異があれば実測値を記録した。

### Step 2: 基板・電源系の単体配線確認とファームウェア確認（無負荷）

> [!NOTE]
> 当日にサーボが揃っていない場合は、Nano と PCA9685 のロジック側・I2C 確認（`0x40`、`?`、`i`）までを無負荷リハーサルとして実施し、サーボ単体スイープはサーボ確定後に実施します。

- **必要なもの**：Arduino Nano 互換機（1 個）、PCA9685（1 個）、UBEC（1 個）、2S Li-Ion バッテリー（1 個）、JST コネクタ・ジャンパー線、USB ケーブル、PC、当日確認済みのサーボ（ある場合）
- **子どもと一緒にできる作業**：
  - 通電前の基板やケーブルを大人へ手渡す。
  - 通電・書き込み中は机から少し離れた安全な場所で、PC の表示や LED 点灯を見守る。
- **大人のみで行う作業**：
  - バッテリーを外した状態で、Nano を単独で PC へ USB 接続し、ファームウェア（`software/firmware/quadruped_nano`）をビルド・書き込む（コマンドは後述の「組立後チェックリスト」および [BRINGUP.md Stage A](BRINGUP.md#stage-a---nano-firmware-bring-up-issue-3)）。
  - USB を外し、配線を行う（必要に応じたはんだ付け・JST コネクタ加工も大人のみ）：
    - I2C：`Nano A4 (SDA)` → `PCA9685 SDA`、`Nano A5 (SCL)` → `PCA9685 SCL`（アドレスパッド `A0–A5` は開放＝`0x40`）
    - ロジック電源：`Nano 5V` → `PCA9685 VCC`（`V+` とは絶対に繋がない）
    - 共通 GND：`2S Li-Ion -` / `UBEC IN-・OUT-` / `PCA9685 GND` / `Nano GND` を共通接続
    - サーボ電源：`UBEC OUT+ (5–6V)` → `PCA9685 V+` ネジ端子
  - USB のみ再接続（バッテリー未接続）し、PCA9685 が I2C `0x40` で応答することを確認する。
  - サーボがある場合：ch 0 に無負荷サーボを **1 個だけ** 接続し極性を確認してから 2S Li-Ion を UBEC へ接続。シリアル（9600 bps、改行終端）で `?`、`i`、`c`、`s 0 0`、`s 0 90`、`s 0 180`、`n` を確認（`g` は送らない）。バッテリーを外しながら ch 1–7 も 1 チャンネルずつ確認する。
  - 確認後は必ずバッテリーと USB を外す。
- **チェックポイント**：
  - [ ] Nano の書き込みに成功し、使用したブートローダ種別を記録した。
  - [ ] サーボ電源（UBEC → PCA9685 `V+`）とロジック電源（Nano 5V → `VCC`）が分離され、共通 GND が接続されている。
  - [ ] I2C で PCA9685（`0x40`）を検出し、無負荷通電時に発熱・異臭・Nano リセットがない。

### Step 3: 股関節サーボへのホーン・アッパーリンク取付

- **必要なもの**：`servo_bracket` に収めた股関節サーボ、`upper_link` ×4、付属ホーン・ネジ、精密ドライバー、電源確認済みの Nano + PCA9685 + UBEC（またはサーボテスター）
- **子どもと一緒にできる作業**：
  - `upper_link` を 1 本ずつ大人へ手渡す。
  - 取り付け終わった脚パーツの数を一緒に数える。
- **大人のみで行う作業**：
  - ホーンを外した無負荷状態でサーボに通電し、中央位置 90°（シリアル `c` または `s <ch> 90`、もしくはサーボテスター 1500 us）へ位置決めする（[BRINGUP.md Stage B ステップ 1–2](BRINGUP.md#stage-b---per-servo-calibration-issue-4)）。
  - バッテリーを外してから、参照ニュートラル姿勢（[BRINGUP.md](BRINGUP.md#stage-b---per-servo-calibration-issue-4)）に最も近くなるスプライン位置でホーンを差し込み、`upper_link` を締結する。
  - ※サーボ未確定のリハーサル時は、`servo_dummy` と `upper_link` で仮当てのみ行い、穴径・ネジ長の確認に留める。
- **チェックポイント**：
  - [ ] ホーンは必ず 90° 位置決め後に装着した。
  - [ ] `upper_link` の締結後にガタや干渉がない。

### Step 4: 膝関節サーボとロワーリンクの仮組み

- **必要なもの**：膝側サーボ・ホーン・ネジ、`lower_link` ×4、精密ドライバー（フル 8 サーボ構成時は膝用ブラケットも必要）
- **子どもと一緒にできる作業**：
  - `lower_link` を大人へ手渡す。
  - 4 本の脚が左右対称に並んでいるか一緒に見る。
- **大人のみで行う作業**：
  - Step 3 と同様に、膝サーボを無負荷で 90° に位置決めしてから電源を外し、ホーンと `lower_link` を取り付ける（膝は全脚とも後ろ向き配置、elbow_sign = +1、[FRAME_DESIGN.md](FRAME_DESIGN.md)）。
  - ※本印刷パッケージの `servo_bracket` は股関節用 4 個（通常 2 + 反転 2）のため、膝側も含めた全 4 脚同時組みは CAD v1（計 8 個、[ASSEMBLY.md](ASSEMBLY.md)）または追加造形後に実施します。リハーサル段階では 1 脚単位で仮組み・可動確認を行ってください。
  - 無通電で手でゆっくり動かし、リンクとブラケットの当たりがないか確認する。
- **チェックポイント**：
  - [ ] 膝が後ろ向きに曲がる配置になっている。
  - [ ] リンク同士やブラケットに引っ掛かり・干渉がない。

### Step 5: 下部デッキへの股関節ブラケット取付

- **必要なもの**：下部 `deck` ×1、股関節ブラケット（左 FL/RL 通常×2、右 FR/RR 反転×2）、M3 ネジ・ナット（[ASSEMBLY.md](ASSEMBLY.md) 目安：ブラケット用 10 mm）、精密ドライバー
- **子どもと一緒にできる作業**：
  - 下部 `deck` とブラケットを大人へ手渡す。
  - ネジを落とさないようトレイで押さえる（誤飲防止のため大人同席）。
- **大人のみで行う作業**：
  - 下部デッキ四隅に股関節ブラケット（設計目標：股関節軸 x = ±45 mm、y = ±36 mm）を仮留めする。
  - 各脚が歩容可動域でデッキや他脚と干渉しないことを確認してから本締めする（[ASSEMBLY.md Step 4](ASSEMBLY.md#assembly-order)）。
- **チェックポイント**：
  - [ ] 左（FL/RL）に通常、右（FR/RR）に反転ブラケットが正しく付いている。
  - [ ] 4 脚すべてが可動域内でデッキや隣脚と接触しない。

### Step 6: スペーサー・上部デッキの組立てと配線引き回し

- **必要なもの**：`spacer` ×4（または手持ちの M3 スタンドオフ）、上部 `deck` ×1、M3 ネジ・ナット（[ASSEMBLY.md](ASSEMBLY.md) 目安：デッキ間 35 mm またはスタンドオフ）
- **子どもと一緒にできる作業**：
  - `spacer` 4 個と上部 `deck` を大人へ手渡す。
  - 四隅にスペーサーが 4 つ揃っているか一緒に数える。
- **大人のみで行う作業**：
  - バッテリー未接続のまま、サーボのリード線を脚の可動域を横切らないように中央ベイへ引き回す。
  - 四隅に `spacer`（暫定高さ 28.0 mm）を挟んで上部 `deck` を載せ、M3 ネジで仮組み・固定する。
  - 配線がデッキやスペーサーに挟み込まれていないか全周を目視確認する。
- **チェックポイント**：
  - [ ] サーボリード線がどの脚の可動範囲にも掛からず、挟み込みがない。
  - [ ] 上下デッキが水平に組み上がっている。

### Step 7: 基板・バッテリー搭載と最終ドライフィット確認

- **必要なもの**：PCA9685、Arduino Nano 互換機、UBEC、2S Li-Ion バッテリー（未接続のまま外形収容のみ確認）、M2 / M3 ネジ、カメラ（記録写真用）
- **子どもと一緒にできる作業**：
  - 組み上がったロボットを上から・横から・前から見て、一緒に記録写真を撮る。
- **大人のみで行う作業**：
  - 上部デッキに PCA9685 と Nano を仮搭載し、取付穴位置とサーボプラグ差し込み高さを確認する（CAD v0 は仮穴位置のため、ズレがあれば実測を記録）。
  - 上下デッキ間のバッテリーベイに 2S Li-Ion バッテリー（未接続）を収容し、上下デッキがパックを圧迫せずに閉じることを確認する。
  - バッテリーを安全に保管し、上面・側面・正面の記録写真を撮影する（[ASSEMBLY.md Step 7](ASSEMBLY.md#assembly-order)）。
  - [ASSEMBLY.md のドライフィット受入項目](ASSEMBLY.md#dry-fit-acceptance-issue-2) に沿って結果を Issue #2 に記録する。
- **チェックポイント**：
  - [ ] バッテリーに圧迫がなく、上下デッキが無理なく閉じる。
  - [ ] 配線噛み込みがなく、記録写真（上・横・正面）を撮影した。
  - [ ] 発見したクリアランス・干渉の課題は「きつい」だけで終わらせず、実測値付きで記録した。

---

## 組立後チェックリスト（既存手順・基準へのリンク）

新たな合否基準は追加せず、リポジトリ内の既存チェック手順をそのまま順に実行します。

### 1. 到着・当日実測セッション計画（Session 1 Section 0）

- 計画ファイル：[`session_plans/session1_arrival_inspection.json`](../session_plans/session1_arrival_inspection.json)
- ランブック：[SESSION1.md — Section 0 - Arrival inspection](SESSION1.md#section-0---arrival-inspection)
- ランナー説明書：[SESSION_RUNNER.md — Arrival-Day Flow](SESSION_RUNNER.md#arrival-day-flow-session1_arrival_inspectionjson)
- チェック項目：
  - [ ] 事前リハーサル（ドライラン、実機不要）を実行して計画と事前検査を確認する：
    ```sh
    python3 tools/session_runner.py session_plans/session1_arrival_inspection.json --dry-run --output-dir session1_arrival_rehearsal
    ```
  - [ ] 当日実測（サーボ 3 個のワーストケース寸法、フランジ・ホーン・プラグ高さ、2S バッテリー寸法、PCA9685 / Nano 寸法、サーボ全数チェック）を実機モードまたはレコーダ（`python3 tools/session1_recorder.py` / `python3 tools/session1_review_summary.py`）で記録する。
  - [ ] 計測結果を [`profile/mini_quadruped_profile.json`](../profile/mini_quadruped_profile.json) と [FRAME_DESIGN.md](FRAME_DESIGN.md#measurements-on-arrival-before-cad-v1) に反映し、`python3 tools/cad_preprint_summary.py` で CAD v1 の残作業を確認する。

### 2. ファームウェア立ち上げ・キャリブレーション・ベンチ確認（BRINGUP.md）

- 詳細手順・記録表：[BRINGUP.md](BRINGUP.md)（[Stage A](BRINGUP.md#stage-a---nano-firmware-bring-up-issue-3) / [Stage B](BRINGUP.md#stage-b---per-servo-calibration-issue-4) / [Stage C](BRINGUP.md#stage-c---bench-gait-test-and-first-steps-issue-5) / [トラブルシューティング](BRINGUP.md#troubleshooting-quick-reference)）および [SESSION1.md](SESSION1.md)（[Section 1](SESSION1.md#section-1---flash-and-bus-checks) / [Section 2](SESSION1.md#section-2---calibration) / [Section 3](SESSION1.md#section-3---first-stand)）
- ドライフィット受入基準：[ASSEMBLY.md — Dry-fit acceptance (Issue #2)](ASSEMBLY.md#dry-fit-acceptance-issue-2)
- ビルド・書き込みコマンド（[BRINGUP.md Stage A](BRINGUP.md#stage-a---nano-firmware-bring-up-issue-3) より、Arduino CLI 1.6.0）：
  ```sh
  arduino-cli core update-index
  arduino-cli core install arduino:avr@1.8.8
  arduino-cli lib install "Adafruit BusIO@1.17.4"
  arduino-cli lib install "Adafruit PWM Servo Driver Library@3.0.3"
  arduino-cli compile --fqbn arduino:avr:nano software/firmware/quadruped_nano
  arduino-cli upload -p <port> --fqbn arduino:avr:nano software/firmware/quadruped_nano
  ```
  ※互換 Nano で同期エラーが出る場合は `--fqbn arduino:avr:nano:cpu=atmega328old` で再試行し、成功したブートローダを記録します。
- チェック項目（すべて大人のみで通電操作）：
  - [ ] Stage A：PCA9685 が `0x40` で応答し、無負荷で ch 0–7 に 50 Hz PWM（0 / 90 / 180° で約 500 / 1500 / 2500 us）が出力される。シリアル（9600 bps、改行終端）で `?`、`i`、`c`、`n`、`s <ch> <deg>` が応答し、起動時はニュートラル姿勢を保持して `g` を送るまで歩かない。
  - [ ] Stage B：スタンド上で全 4 脚（FL/FR/RL/RR）の方向・オフセット・安全可動域を記録し、[`software/gait.hpp`](../software/gait.hpp) と [`software/firmware/quadruped_nano/quadruped_nano.ino`](../software/firmware/quadruped_nano/quadruped_nano.ino) の両方へ反映後、`make -C software test check-params` をパスして再書き込みする。
  - [ ] Section 3（初回静止立ち）：[SESSION1.md Section 3](SESSION1.md#section-3---first-stand) の手順で 30–60 秒のニュートラル静止立ちを確認する（`g` は送らない）。
  - [ ] Stage C（歩行試験）：[BRINGUP.md Stage C](BRINGUP.md#stage-c---bench-gait-test-and-first-steps-issue-5) の手順で空中トロット → 床上静止 → 床上 10 秒連続トロットを確認する。

### 3. 姿勢評価チェック（MPU-6050・任意、Issue #7）

- 詳細手順・事前確定の採否基準：[POSTURE.md](POSTURE.md)（[Phases](POSTURE.md#phases) / [Go / no-go criteria (fixed in advance)](POSTURE.md#go--no-go-criteria-fixed-in-advance)）
- ※MPU-6050 による姿勢安定化は任意です。まず安定化なしで Issues #5・#6 の歩行が成立してから進めます。
- チェック項目：
  - [ ] 電気・実装確認：ブレークアウトの 3.3 V レギュレータ有無を確認し、I2C（`0x68`、`AD0` を共通 GND）をサーボ配線から離して短く配線、上部デッキ中央付近へ剛体固定（フォームテープ不可）。
  - [ ] Phase 1（計測・ログのみ）：静的チルト 0 / ±15 / ±30° の読み取り誤差が ±3° 以内であること。
  - [ ] Phase 2（ベースライン）：調整済み歩容で約 1 m × 10 回の pitch / roll RMS・ピーク値と転倒・逸れを記録する。
  - [ ] Phase 3（補償試行・必要時のみ）：Phase 2 に対し pitch + roll RMS が 30% 以上改善し、かつ転倒・逸れが悪化しないこと（I2C 通信がサーボ更新へ悪影響を与える場合は [POSTURE.md](POSTURE.md#go--no-go-criteria-fixed-in-advance) の停止条件に従う）。
