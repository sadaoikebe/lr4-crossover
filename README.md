# lr4-crossover

ステレオ 2-way のアナログ・アクティブクロスオーバーに、4ch の D 級パワーアンプを載せた基板です。RCA のステレオ入力を L/R それぞれウーファー用とツイーター用に分け、内蔵アンプで増幅して、計 4ch のスピーカー出力を出します。JLCPCB に基板製造と部品実装（PCBA）を頼む前提で設計しています。

- フィルタ: Linkwitz-Riley 4次（LR4、24 dB/oct）
- クロス周波数: 約 2.89 kHz（3.9 kΩ と 10 nF）
- オペアンプ: NE5532 ×6
- パワーアンプ: TPA3118D2 ×2（D 級、BTL、4ch、ゲイン 20 dB）
- 電源: DC 24 V 単電源（AC アダプタ、3 A 以上を推奨）

## 現在の状態

| 工程 | 状態 |
|---|---|
| 回路図 | パワーアンプを追加済み（rev 2。ERC 違反 0 件、ネットリスト確認済み） |
| 部品選定 | 完了（`doc/parts.md`） |
| フットプリント割り当て | 完了（ジャック 2 種は自作。インダクタと端子台は現物との照合が未了、`doc/footprints.md`） |
| 基板レイアウト | **やり直しが必要**。現在の基板データはパワーアンプ追加前（rev 1）の回路のまま（`doc/layout.md` も rev 1 の内容） |
| JLCPCB 用の BOM / 部品配置データ | 未着手 |

## ファイル

| ファイル | 内容 |
|---|---|
| `lr4-crossover.kicad_pro` | KiCad 10 のプロジェクト |
| `lr4-crossover.kicad_sch` | 回路図 |
| `doc/design.md` | 回路設計と、その定数・構成にした理由 |
| `doc/parts.md` | 部品表、JLCPCB での部品の選び方 |
| `lr4.pretty/`、`fp-lib-table` | 自作フットプリント（RCA ジャック、DC ジャック）と、その登録 |
| `lr4.kicad_sym`、`sym-lib-table` | 自作シンボル（TPA3118D2）と、その登録 |
| `doc/footprints.md` | フットプリントの割り当てと、自作フットプリントの根拠 |
| `lr4-crossover.kicad_pcb` | 基板（100 × 70 mm、配線済み。rev 1 の回路のもの） |
| `doc/layout.md` | 基板レイアウトの考え方 |
| `tools/route_board.py` | 配置と配線を生成したスクリプト |
| `LICENSE` | CERN-OHL-P-2.0 の本文 |

## 想定するシステム

```
ソース（ライン出力、ステレオ）
  → この基板（クロスオーバー → 内蔵パワーアンプ 4ch: ウーファーL / ツイーターL / ウーファーR / ツイーターR）
  → スピーカー（ネットワークなしの 2-way。ツイーター側に DC カットのコンデンサだけ入っている）
```

## ライセンス

このリポジトリは [CERN-OHL-P-2.0](LICENSE)（CERN Open Hardware Licence Version 2 - Permissive）で公開します。

回路図と基板に埋め込まれている KiCad 標準ライブラリのシンボルとフットプリントは、KiCad ライブラリのライセンス（CC-BY-SA 4.0、設計への利用を認める例外つき）に従います。
