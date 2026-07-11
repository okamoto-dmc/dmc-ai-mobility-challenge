#!/usr/bin/env python3
"""B-5: 半自動テストハーネス雛形

自然文の指令をロボットのダッシュボード /command エンドポイント経由でエージェント
ループに注入し（Telegramと同じ経路でツールが実行される）、/telemetry のモーター
状態をポーリングして完走/失敗を無人判定、結果をCSVに集計する。

使い方:
  export MIMI_HARNESS_TOKEN=<mimi_secrets.h の MIMI_SECRET_HARNESS_TOKEN>
  python3 mission_harness.py --ip 192.168.11.2 --mission "前に1秒進んで、止まって" --trials 5
"""
import argparse
import csv
import json
import os
import time
import urllib.request


def get_telemetry(ip, timeout=3):
    with urllib.request.urlopen(f"http://{ip}/telemetry", timeout=timeout) as r:
        return json.loads(r.read())


def send_command(ip, token, text, timeout=5):
    body = json.dumps({"token": token, "text": text}).encode("utf-8")
    req = urllib.request.Request(
        f"http://{ip}/command", data=body,
        headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def run_trial(ip, token, mission, trial_no, poll_interval_s, mission_timeout_s):
    t0 = time.time()
    row = {"trial": trial_no, "sent_at": t0, "mission": mission}

    try:
        send_resp = send_command(ip, token, mission)
    except Exception as e:
        row.update(result="fail", reason=f"command send error: {e}", duration_s=0)
        return row
    if not send_resp.get("ok"):
        row.update(result="fail", reason=f"command rejected: {send_resp}", duration_s=0)
        return row

    saw_motor_active = False
    stopped_after_active = False
    deadline = time.time() + mission_timeout_s
    while time.time() < deadline:
        try:
            d = get_telemetry(ip)
        except Exception:
            time.sleep(poll_interval_s)
            continue
        active = (d.get("motor_l", 0) != 0) or (d.get("motor_r", 0) != 0)
        if active:
            saw_motor_active = True
        elif saw_motor_active:
            stopped_after_active = True
            break
        time.sleep(poll_interval_s)

    duration = round(time.time() - t0, 2)
    if stopped_after_active:
        row.update(result="pass", reason="motor went active then returned to stop", duration_s=duration)
    elif saw_motor_active:
        row.update(result="fail", reason="motor active but never confirmed stopped within timeout", duration_s=duration)
    else:
        row.update(result="fail", reason="motor never observed active (mission may not have executed)", duration_s=duration)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", required=True, help="ロボットのIPアドレス")
    ap.add_argument("--mission", default="前に1秒進んで、止まって", help="送信する自然文の指令")
    ap.add_argument("--trials", type=int, default=5)
    ap.add_argument("--poll-interval", type=float, default=0.3)
    ap.add_argument("--mission-timeout", type=float, default=25.0, help="1試行あたりの最大待機秒数(LLM往復含む)")
    ap.add_argument("--cooldown", type=float, default=2.0, help="試行間の待機秒数")
    ap.add_argument("--out", default="mission_harness_results.csv")
    args = ap.parse_args()

    token = os.environ.get("MIMI_HARNESS_TOKEN")
    if not token:
        raise SystemExit("環境変数 MIMI_HARNESS_TOKEN が未設定です（mimi_secrets.h の MIMI_SECRET_HARNESS_TOKEN と一致させること）")

    rows = []
    for i in range(1, args.trials + 1):
        print(f"=== trial {i}/{args.trials} ===")
        row = run_trial(args.ip, token, args.mission, i, args.poll_interval, args.mission_timeout)
        print(row)
        rows.append(row)
        time.sleep(args.cooldown)

    fields = ["trial", "sent_at", "mission", "result", "reason", "duration_s"]
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow(r)

    passed = sum(1 for r in rows if r["result"] == "pass")
    print(f"\n{passed}/{args.trials} passed. CSV: {args.out}")


if __name__ == "__main__":
    main()
