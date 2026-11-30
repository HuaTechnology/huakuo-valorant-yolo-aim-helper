#!/usr/bin/env python3
"""从任意一局的会话文件里，原样还原当时的全部参数。

用法：
    python scripts/restore_config.py --list              # 列出可还原的会话（时间 + 关键值）
    python scripts/restore_config.py 20261121_234746     # 还原该局开始时的配置
"""
import argparse
import datetime
import glob
import gzip
import json
import os
import sys


def read_header(path):
    with gzip.open(path, "rt") as fh:
        h = json.loads(fh.readline())
    return h if h.get("type") == "header" else None

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("stamp", nargs="?")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--out", default="configs/settings.json")
    args = ap.parse_args()

    files = sorted(glob.glob("out/telemetry/*.gz"), key=os.path.getmtime)
    if args.list or not args.stamp:
        print(f"{'时间':16s}{'conf':>7s}{'noise':>7s}{'gain':>6s}{'dz':>5s}{'radius':>7s}{'step':>8s}{'switch':>7s}{'coast':>6s}  文件")
        for f in files:
            h = read_header(f)
            if not h:
                continue
            s = h["settings"]
            print(f"{datetime.datetime.fromtimestamp(h['ts']).strftime('%m-%d %H:%M'):16s}"
                  f"{s['vision']['conf']:7.3f}{s['tracker']['meas_noise']:7.1f}{s['output']['gain']:6.1f}"
                  f"{s['aim']['deadzone']:5.1f}{s['fire']['radius']:7.1f}{s['aim']['max_step']:8.1f}"
                  f"{s['policy']['switch_margin']:7.0f}{s['policy']['coast_s']:6.2f}  {os.path.basename(f)}")
        return 0

    hit = [f for f in files if args.stamp in f]
    if not hit:
        print(f"没有匹配 {args.stamp} 的会话")
        return 2
    h = read_header(hit[0])
    if not h:
        print("该文件没有 header 记录")
        return 2
    body = json.dumps(h["settings"], ensure_ascii=False, indent=2) + "\n"
    if args.dry_run:
        sys.stdout.write(body)
        return 0
    with open(args.out, "w") as fh:
        fh.write(body)
    print(f"已从 {os.path.basename(hit[0])}（{datetime.datetime.fromtimestamp(h['ts']):%Y-%m-%d %H:%M}）还原到 {args.out}")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
