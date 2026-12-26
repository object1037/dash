# 表示の上下反転 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** ボタンのダブルクリックで表示を 180 度回し、向きを保存する。

**Architecture:** 判定は `button.c`、回転と保存は新しい `orientation.c`、組み込みは `main.c`。ハードに依存しない部分は PC でテストする。

**Tech Stack:** ESP-IDF 5.5.5、C、NVS、CMake + CTest

**Spec:** `docs/superpowers/specs/2026-12-26-flip-display-design.md`

## Global Constraints

- ダブルクリックの待ち時間は 400ms、長押しは 5000ms、チャタリング除去は 40ms。
- フレームバッファを増やさない。
- 描画関数（`draw_ui`、`draw_pairing_ui`）は変更しない。

## Review Focus

1. 1 回目のクリックの後に長押しする → 長押しだけを通知する（Task 1）
2. 離した直後のチャタリング → ダブルクリックにしない（Task 1）
3. 間隔の空いた 2 回のクリック → 短押し 2 回（Task 1）
4. 2 回続けて回す → 元の画像に戻る（Task 2）
5. 最初の測定が終わる前のダブルクリック → 空の画面を描かず、次の描画から反映する（Task 2、コードで確認）

### Task 1: ダブルクリックの判定

**Files:** Modify `firmware/main/button.{h,c}`、Test `firmware/test_host/test_button.c`

**Interfaces:** Produces `BUTTON_DOUBLE`（`button_event_t`）。`button_update()` の引数と戻り値の型は変えない。

- [ ] 短押しのテストを「離して 400ms 後に `BUTTON_SHORT`」に改め、Review Focus 1〜3 とダブルクリックのテストを足す
- [ ] テストが失敗することを確認する
- [ ] `button_state_t` に `gap_ms` と `clicked` を足して実装する
- [ ] `ctest` が通ることを確認する

### Task 2: 回転、保存、組み込み

**Files:** Create `firmware/main/orientation.{h,c}`、`firmware/test_host/test_orientation.c`。Modify `firmware/main/main.c`、`firmware/main/CMakeLists.txt`、`firmware/test_host/CMakeLists.txt`、`README.md`

**Interfaces:** Consumes `BUTTON_DOUBLE`。Produces `void rotate_180(uint8_t *buf, size_t size)`、`bool orientation_load(void)`、`void orientation_save(bool flipped)`

- [ ] `rotate_180` のテストを書く: `{0x80, 0x03, 0x16}` → `{0x68, 0xC0, 0x01}`、2 回で元に戻る、要素数が偶数でも正しい
- [ ] テストが失敗することを確認する
- [ ] `orientation.c` を実装し、`ctest` が通ることを確認する
- [ ] `main.c`: `matter_app_start()` の後に向きを読む。3 か所の `refresh_panel` の前で、必要なら回す。`BUTTON_DOUBLE` で向きを変えて保存し、表示済みならバッファを回して描き直す
- [ ] README のボタンの説明を更新する
- [ ] `idf.py build` が通ることを確認する
