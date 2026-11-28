"""カート用テレメトリーロガーのログ点検スクリプト

使い方:
    py tools\\check_log.py D:\\           (カード全体の全セッション)
    py tools\\check_log.py D:\\K01\\S0007  (1 セッションだけ)

各セッションについて、IMU のサンプル間隔と欠落、GPS の行数 (10Hz か) と測位率、
イベント、meta.txt を表示し、SPEC 7章の机上テストの目安で合否を出す。
"""
import csv
import math
import os
import sys
from collections import Counter

IMU_DT_MIN, IMU_DT_MAX = 8, 12      # 10ms ± 2ms
GAP_MS = 50                          # これ以上空いたら「欠落」とみなす


def read_csv(path):
    if not os.path.exists(path):
        return None, []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        rows = list(csv.reader(f))
    if not rows:
        return None, []
    return rows[0], rows[1:]


def read_meta(path):
    meta = {}
    if os.path.exists(path):
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                if "=" in line:
                    k, v = line.rstrip("\n").split("=", 1)
                    meta[k] = v
    return meta


def mark(ok):
    return "OK " if ok else "NG "


def check_imu(path):
    hdr, rows = read_csv(path)
    if hdr is None:
        print("  imu.csv   : なし")
        return False
    good = [r for r in rows if len(r) == 7]
    bad = len(rows) - len(good)
    t = []
    for r in good:
        try:
            t.append(int(r[0]))
        except ValueError:
            bad += 1
    if len(t) < 2:
        print(f"  imu.csv   : 行数 {len(t)} (少なすぎます)")
        return False
    d = [b - a for a, b in zip(t, t[1:])]
    out = sum(1 for x in d if x < IMU_DT_MIN or x > IMU_DT_MAX)
    gaps = [(a, b - a) for a, b in zip(t, t[1:]) if b - a >= GAP_MS]
    span = (t[-1] - t[0]) / 1000
    rate = (len(t) - 1) / span if span > 0 else 0
    ok = out == 0 and not gaps and bad == 0
    print(f"  imu.csv   : {mark(ok)}{len(t)} 行, {span:.1f} 秒, 平均 {rate:.1f}Hz, "
          f"間隔 {min(d)}〜{max(d)}ms, 8〜12ms 外 {out} 回, 欠落(>{GAP_MS}ms) {len(gaps)} 回, 壊れた行 {bad}")
    for a, g in gaps[:5]:
        print(f"              欠落: t_ms={a} から {g}ms")
    # 加速度の最大値 (レンジ張り付きの確認用)
    try:
        amax = max(max(abs(float(r[1])), abs(float(r[2])), abs(float(r[3]))) for r in good)
        print(f"              加速度の最大絶対値 {amax:.2f}g")
    except ValueError:
        pass
    return ok


def check_gps(path):
    hdr, rows = read_csv(path)
    if hdr is None:
        print("  gps.csv   : なし")
        return False
    good = [r for r in rows if len(r) == 10]
    bad = len(rows) - len(good)
    if len(good) < 2:
        print(f"  gps.csv   : 行数 {len(good)} (GPS のデータが記録されていません)")
        return False
    t = [int(r[0]) for r in good]
    span = (t[-1] - t[0]) / 1000
    rate = (len(t) - 1) / span if span > 0 else 0
    per_sec = Counter(x // 1000 for x in t)
    full = [c for s, c in per_sec.items() if min(per_sec) < s < max(per_sec)]  # 端の秒は除く
    fix = [r for r in good if r[9] not in ("", "0")]
    fix_rate = len(fix) / len(good) * 100
    sats = [int(r[7]) for r in good if r[7]]
    ok10 = bool(full) and min(full) >= 9 and max(full) <= 11
    print(f"  gps.csv   : {mark(ok10)}{len(good)} 行, {span:.1f} 秒, 平均 {rate:.1f}行/秒 "
          f"(1 秒ごとの行数 {min(full) if full else '-'}〜{max(full) if full else '-'}), 壊れた行 {bad}")
    print(f"              測位率 {fix_rate:.0f}% ({len(fix)}/{len(good)} 行), "
          f"衛星数 {min(sats) if sats else '-'}〜{max(sats) if sats else '-'}")
    if fix:
        f0, f1 = fix[0], fix[-1]
        print(f"              最初の測位 {f0[1]}  lat={f0[2]} lon={f0[3]}")
        print(f"              最後の測位 {f1[1]}  lat={f1[2]} lon={f1[3]} 速度={f1[4]}km/h")
        # 静止時の位置のばらつき (目安)
        try:
            lats = [float(r[2]) for r in fix if r[2]]
            lons = [float(r[3]) for r in fix if r[3]]
            dy = (max(lats) - min(lats)) * 111_320
            dx = (max(lons) - min(lons)) * 111_320 * math.cos(math.radians(lats[0]))
            print(f"              位置の広がり 約 {dx:.1f}m x {dy:.1f}m")
        except ValueError:
            pass
    return ok10


def check_session(d):
    print(f"\n=== {d}")
    meta = read_meta(os.path.join(d, "meta.txt"))
    files = ["gps.csv", "imu.csv", "event.csv", "meta.txt"]
    missing = [f for f in files if not os.path.exists(os.path.join(d, f))]
    print(f"  ファイル  : {mark(not missing)}" + ("4 ファイルあり" if not missing else "不足: " + ", ".join(missing)))
    if meta:
        print(f"  meta.txt  : ID={meta.get('device_id')} fw={meta.get('firmware')} "
              f"レンジ ±{meta.get('acc_range_g')}g/±{meta.get('gyr_range_dps')}dps, "
              f"終了={meta.get('end')}, 捨てたIMU={meta.get('dropped_imu_samples')}, "
              f"捨てたGPS={meta.get('dropped_gps_rows', '-')}, SD復帰={meta.get('sd_recoveries', '-')}")
        print(f"              最初の測位 UTC={meta.get('first_fix_utc') or '-'} t_ms={meta.get('first_fix_t_ms') or '-'}")
    check_imu(os.path.join(d, "imu.csv"))
    check_gps(os.path.join(d, "gps.csv"))
    hdr, ev = read_csv(os.path.join(d, "event.csv"))
    if hdr is not None:
        kinds = Counter(r[1] for r in ev if len(r) >= 2)
        print(f"  event.csv : {len(ev)} 件 " + (", ".join(f"{k}={v}" for k, v in kinds.items()) if ev else ""))


def find_sessions(root):
    if os.path.exists(os.path.join(root, "imu.csv")):
        return [root]
    out = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [x for x in dirnames if not x.startswith((".", "System Volume"))]
        name = os.path.basename(dirpath)
        if len(name) == 5 and name[0] == "S" and name[1:].isdigit():
            out.append(dirpath)
    return sorted(out)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    sessions = find_sessions(sys.argv[1])
    if not sessions:
        print("セッションフォルダ (S0001 など) が見つかりません。")
        sys.exit(1)
    if len(sys.argv) > 2 and sys.argv[2] == "--last":
        sessions = sessions[-1:]
    for d in sessions:
        check_session(d)


if __name__ == "__main__":
    main()
