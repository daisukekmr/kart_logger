"""microSD のログをパソコンに取り込み、日時入りのフォルダ名を付けるスクリプト

使い方:
    py tools\\import_log.py D:\\                    (Documents\\kart_logs に取り込む)
    py tools\\import_log.py D:\\ E:\\走行記録          (取り込み先を指定)

カードの中身は変更しない (コピーするだけ)。取り込み先のフォルダ名は次の形:
    2026-11-29_1323_K01_S0003          記録開始の日時 (日本時間)
    2026-11-29_1311_K01_S0001_推定     測位できなかったので、同じ起動中の別セッションから推定
    日時不明_K01_S0005                 推定もできなかった
すでに取り込み済みのセッション (同じ名前・同じ中身) は飛ばす。
"""
import os
import re
import shutil
import sys
from datetime import datetime, timedelta, timezone

JST = timezone(timedelta(hours=9))


def read_meta(path):
    meta = {}
    if os.path.exists(path):
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                if "=" in line:
                    k, v = line.rstrip("\n").split("=", 1)
                    meta[k] = v
    return meta


def to_int(s):
    try:
        return int(s)
    except (TypeError, ValueError):
        return None


def parse_utc(s):
    m = re.match(r"(\d{4})-(\d\d)-(\d\d)T(\d\d):(\d\d):(\d\d)", s or "")
    if not m:
        return None
    return datetime(*map(int, m.groups()), tzinfo=timezone.utc)


def find_sessions(card):
    """カード直下の装置フォルダ (K01 など) の中の Sxxxx を集める"""
    out = []
    for dev in sorted(os.listdir(card)):
        dpath = os.path.join(card, dev)
        if not os.path.isdir(dpath):
            continue
        sess = sorted(s for s in os.listdir(dpath)
                      if re.fullmatch(r"S\d{4}", s) and os.path.isdir(os.path.join(dpath, s)))
        for s in sess:
            out.append((dev, s, os.path.join(dpath, s)))
    return out


def start_times(sessions):
    """各セッションの記録開始時刻 (UTC) と、推定かどうかを求める"""
    info = []
    for dev, s, path in sessions:
        m = read_meta(os.path.join(path, "meta.txt"))
        start = to_int(m.get("start_t_ms"))
        end = to_int(m.get("updated_t_ms"))
        fix_t = to_int(m.get("first_fix_t_ms"))
        fix_utc = parse_utc(m.get("first_fix_utc"))
        # 本体の起動からの経過時間 t_ms と UTC の対応 (測位できたセッションだけ)
        ref = None
        if fix_utc and fix_t is not None:
            ref = fix_utc - timedelta(milliseconds=fix_t)  # t_ms=0 のときの UTC
        info.append({"dev": dev, "s": s, "path": path, "start": start, "end": end,
                     "ref": ref, "when": None, "estimated": False})

    # 同じ装置で番号が続き、t_ms が増え続けている間は「同じ起動中」とみなして基準を共有する
    by_dev = {}
    for x in info:
        by_dev.setdefault(x["dev"], []).append(x)
    for lst in by_dev.values():
        groups, cur = [], []
        for x in lst:
            if x["start"] is None:          # meta.txt が無い: 単独で日時不明
                if cur:
                    groups.append(cur)
                groups.append([x]); cur = []
                continue
            if cur and x["start"] < (cur[-1]["end"] or cur[-1]["start"]):
                groups.append(cur); cur = []   # t_ms が戻った = 再起動
            cur.append(x)
        if cur:
            groups.append(cur)
        for g in groups:
            refs = [x["ref"] for x in g if x["ref"]]
            for x in g:
                if x["start"] is None:
                    continue
                if x["ref"]:
                    x["when"] = x["ref"] + timedelta(milliseconds=x["start"])
                elif refs:
                    x["when"] = refs[0] + timedelta(milliseconds=x["start"])
                    x["estimated"] = True
    return info


def dest_name(x):
    if x["when"] is None:
        return f"日時不明_{x['dev']}_{x['s']}"
    t = x["when"].astimezone(JST).strftime("%Y-%m-%d_%H%M")
    name = f"{t}_{x['dev']}_{x['s']}"
    return name + "_推定" if x["estimated"] else name


def same_content(src, dst):
    for fn in os.listdir(src):
        a, b = os.path.join(src, fn), os.path.join(dst, fn)
        if not os.path.exists(b) or os.path.getsize(a) != os.path.getsize(b):
            return False
    return True


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    card = sys.argv[1]
    dest = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.expanduser("~"), "Documents", "kart_logs")
    if not os.path.isdir(card):
        print(f"見つかりません: {card}")
        sys.exit(1)
    sessions = find_sessions(card)
    if not sessions:
        print(f"{card} にセッションフォルダ (K01\\S0001 など) がありません")
        sys.exit(1)
    os.makedirs(dest, exist_ok=True)

    copied = skipped = 0
    for x in start_times(sessions):
        name = dest_name(x)
        dst = os.path.join(dest, name)
        if os.path.isdir(dst) and same_content(x["path"], dst):
            print(f"  取り込み済み  {name}")
            skipped += 1
            continue
        if os.path.isdir(dst):          # 同じ名前で中身が違う (カードを初期化して番号が重なった等)
            i = 2
            while os.path.isdir(f"{dst}_{i}"):
                i += 1
            dst, name = f"{dst}_{i}", f"{name}_{i}"
        shutil.copytree(x["path"], dst)
        size = sum(os.path.getsize(os.path.join(dst, f)) for f in os.listdir(dst))
        print(f"  コピー        {name}  ({size / 1024:.0f} KB)")
        copied += 1

    print(f"\n{copied} 件コピー、{skipped} 件は取り込み済み → {dest}")


if __name__ == "__main__":
    main()
