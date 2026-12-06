# lr4-crossover

ステレオ 2-way のアナログ・アクティブクロスオーバーに、4ch の D 級パワーアンプを載せた基板です。RCA のステレオ入力を L/R それぞれウーファー用とツイーター用に分け、内蔵アンプで増幅して、計 4ch のスピーカー出力を出します。JLCPCB に基板製造と部品実装（PCBA）を頼む前提で設計しています。

- フィルタ: Linkwitz-Riley 4次（LR4、24 dB/oct）
- クロス周波数: 約 2.89 kHz（3.9 kΩ と 10 nF）
- オペアンプ: NE5532 ×6
- パワーアンプ: TPA3118D2 ×2（D 級、BTL、4ch、ゲイン 20 dB）
- 入力アッテネーター: 0 / −6 / −12 dB の 3 段切り替え（スライドスイッチ）
- 電源: DC 24 V 単電源（AC アダプタ、3 A 以上を推奨）

## 現在の状態

| 工程 | 状態 |
|---|---|
| 回路図 | rev 3（パワーアンプつき。机上レビューの指摘を反映。ERC 違反 0 件、ネットリスト確認済み） |
| 部品選定 | 完了（`doc/parts.md`） |
| フットプリント割り当て | 完了（ジャック 2 種とスライドスイッチは自作。データシートと照合済み、現物とは未照合、`doc/footprints.md`） |
| 基板レイアウト | 配置・配線済み（127 × 90 mm、2 層。DRC エラー 0 件、未配線 0 件、`doc/layout.md`）。実機では未確認 |
| 発注用データ（Gerber、BOM、部品配置） | `tools/make_fab.py` で `fab/` に生成できる。部品の向きは JLCPCB の画面で未確認 |

## ファイル

| ファイル | 内容 |
|---|---|
| `lr4-crossover.kicad_pro` | KiCad 10 のプロジェクト |
| `lr4-crossover.kicad_sch` | 回路図 |
| `doc/design.md` | 回路設計と、その定数・構成にした理由 |
| `doc/parts.md` | 部品表、JLCPCB での部品の選び方 |
| `lr4.pretty/`、`fp-lib-table` | 自作フットプリント（RCA ジャック、DC ジャック、スライドスイッチ）と、その登録 |
| `lr4.kicad_sym`、`sym-lib-table` | 自作シンボル（TPA3118D2、MAX16052、スライドスイッチ）と、その登録 |
| `doc/footprints.md` | フットプリントの割り当てと、自作フットプリントの根拠 |
| `lr4-crossover.kicad_pcb` | 基板（127 × 90 mm、2 層、配線済み） |
| `doc/layout.md` | 基板レイアウトの考え方 |
| `tools/route_board.py` | ネットリストから基板（配置・配線・ベタ・シルク）を生成するスクリプト |
| `tools/make_fab.py` | 発注用データ（Gerber とドリルの zip、BOM、部品配置の CSV）を `fab/` に書き出すスクリプト |
| `LICENSE` | CERN-OHL-P-2.0 の本文 |

## 発注用データの作り方

```
python tools/make_fab.py
```

`fab/` に次の 3 つができる（`fab/` はリポジトリには入れていない）。

| ファイル | 内容 |
|---|---|
| `lr4-crossover-gerber.zip` | Gerber 8 層分とドリル 2 ファイル |
| `lr4-crossover-bom.csv` | 部品表（34 種類、155 個。全部品に LCSC 番号入り） |
| `lr4-crossover-cpl.csv` | 部品配置（155 個、すべて表面） |

- 部品の回転角は KiCad の値のまま。JLCPCB の部品の向きとずれる部品（IC、電解コンデンサ、ダイオードなど）は、発注画面のプレビューで直す。
- 基板の条件: 2 層、127 × 90 mm、厚さ 1.6 mm、銅箔 1 oz。

## 想定するシステム

```
ソース（ライン出力、ステレオ）
  → この基板（クロスオーバー → 内蔵パワーアンプ 4ch: ウーファーL / ツイーターL / ウーファーR / ツイーターR）
  → スピーカー（ネットワークなしの 2-way。ツイーター側に DC カットのコンデンサだけ入っている）
```

## ライセンス

このリポジトリは [CERN-OHL-P-2.0](LICENSE)（CERN Open Hardware Licence Version 2 - Permissive）で公開します。

回路図と基板に埋め込まれている KiCad 標準ライブラリのシンボルとフットプリントは、KiCad ライブラリのライセンス（CC-BY-SA 4.0、設計への利用を認める例外つき）に従います。
