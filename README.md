# lr4-crossover

ステレオ 2-way のアナログ・アクティブクロスオーバー基板です。パワーアンプの前段に入れ、L/R それぞれをウーファー用とツイーター用に分けて、計 4ch のライン出力を出します。JLCPCB に基板製造と部品実装（PCBA）を頼む前提で設計しています。

- フィルタ: Linkwitz-Riley 4次（LR4、24 dB/oct）
- クロス周波数: 約 2.89 kHz（3.9 kΩ と 10 nF）
- オペアンプ: NE5532 ×6
- 電源: DC 24 V 単電源（AC アダプタ）

## 現在の状態

| 工程 | 状態 |
|---|---|
| 回路図 | 完了（ERC 違反 0 件、ネットリスト確認済み） |
| 部品選定 | 完了（`doc/parts.md`） |
| フットプリント割り当て | 完了（ジャック 2 種は自作、`doc/footprints.md`） |
| 基板レイアウト | 配置・配線とも完了（`doc/layout.md`。DRC エラー 0 件） |
| JLCPCB 用の BOM / 部品配置データ | 未着手 |

## ファイル

| ファイル | 内容 |
|---|---|
| `lr4-crossover.kicad_pro` | KiCad 10 のプロジェクト |
| `lr4-crossover.kicad_sch` | 回路図 |
| `doc/design.md` | 回路設計と、その定数・構成にした理由 |
| `doc/parts.md` | 部品表、JLCPCB での部品の選び方 |
| `lr4.pretty/`、`fp-lib-table` | 自作フットプリント（RCA ジャック、DC ジャック）と、その登録 |
| `doc/footprints.md` | フットプリントの割り当てと、自作フットプリントの根拠 |
| `lr4-crossover.kicad_pcb` | 基板（100 × 70 mm、配線済み） |
| `doc/layout.md` | 基板レイアウトの考え方 |
| `tools/route_board.py` | 配置と配線を生成したスクリプト |
| `LICENSE` | CERN-OHL-P-2.0 の本文 |

## 想定するシステム

```
ソース（ライン出力、ステレオ）
  → この基板（L → ウーファーL / ツイーターL、R → ウーファーR / ツイーターR）
  → パワーアンプ 4ch（ステレオアンプ 2 台）
  → スピーカー（ネットワークなしの 2-way。ツイーター側に DC カットのコンデンサだけ入っている）
```

## ライセンス

このリポジトリは [CERN-OHL-P-2.0](LICENSE)（CERN Open Hardware Licence Version 2 - Permissive）で公開します。

回路図と基板に埋め込まれている KiCad 標準ライブラリのシンボルとフットプリントは、KiCad ライブラリのライセンス（CC-BY-SA 4.0、設計への利用を認める例外つき）に従います。
