# T-Echo field captures

Raw decoder input recorded from a LilyGO T-Echo (nRF52840 + SX1262) with the
firmware's `capture on` console command (branch feature/techo-capture-stream).
Each capture the decoder took from its queue was printed over USB before decoding.

## Format

`captures/*.tsv.gz`: one capture per line, space separated, in the input format
of `host/replay`:

    block first_ms last_ms floor <256 RSSI samples as 512 hex chars>

Replay with `gzip -dc captures/<file>.tsv.gz | host/build/replay`.

## Recordings

| File | Firmware | Start (UTC) | Length | Captures |
|---|---|---|---|---|
| techo-20261202a.tsv.gz | b613a1b + capture stream, trigger fixed 5, 1089.8 MHz dial | 2026-12-02 06:31 | ~55 min | 208,656 |

`techo-20261202a.device.txt` has the device's own info, status and perf
counters at the end of that recording (208,814 captures decoded, 607 frames).

Caveats for techo-20261202a: the recording stopped about 5 minutes early when
the Mac lost the USB device. During it the radio reported error=263 and
retries=10, never seen without the stream, so printing every capture probably
disturbs the radio task. Only 6,440 captures (3%) had a preamble position; the
rest are cheap to decode. Weight results by decode time, not capture count.
