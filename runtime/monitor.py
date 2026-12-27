import json
import os
import sys
import time
from pathlib import Path

names = {"damaged_vehicle": "受损车辆", "collapsed_ruins": "坍塌废墟",
         "rescue_camp": "救援营地", "landslide": "滑坡塌方", "trapped_people": "被困人员"}
count = int(sys.argv[2]) if len(sys.argv) > 2 else 4
round_id = sys.argv[3] if len(sys.argv) > 3 else None
active = Path(sys.argv[1]).with_name("match.active")
processes = [Path("/proc") / pid for pid in sys.argv[4:]]
completed = set()
simulate = os.environ.get("ICAN_SIMULATE_SHOTS") == "1"
if simulate:
    print("正在模拟每个完成点一次射击，仅在终端计数，实车零发射。", flush=True)
with open(sys.argv[1], encoding="utf-8", errors="replace") as stream:
    while True:
        position = stream.tell()
        line = stream.readline()
        if not line.endswith("\n"):
            if round_id:
                try:
                    current = active.read_text().strip()
                except FileNotFoundError:
                    current = None
                if current != round_id:
                    sys.exit("本轮已停止或切换，请核对现场停车情况。")
                if any(not process.exists() for process in processes):
                    sys.exit("底盘、速度保护或任务节点已退出，请立即确认停车并收车。")
            stream.seek(position)
            time.sleep(.3)
            continue
        start = line.find('{"event"')
        if start < 0:
            continue
        try:
            data = json.loads(line[start:])
        except ValueError:
            continue
        event = data["event"]
        point = data["point"]
        if event == "point_no_shoot_complete":
            if simulate and point not in completed and 1 <= point <= count:
                print(f"[模拟] {point} 号一次，累计 {len(completed) + 1} 次", flush=True)
            completed.add(point)
            print(f'{point} 号完成，{names.get(data["category"], data["category"])}', flush=True)
        elif event == "execution_accepted":
            completed.add(point)
            cat = names.get(data.get("category"), data.get("category", ""))
            suffix = f"，{cat}" if cat else ""
            print(f'{point} 号已开火完成{suffix}', flush=True)
        elif event == "point_skipped":
            print(f'{point} 号跳过，{data.get("reason")}', flush=True)
        elif event == "failed":
            sys.exit(f'{point} 号任务失败，{data.get("reason")}')
        elif event == "route_completed":
            if simulate:
                print(f"[模拟] 返航，合计 {len(completed)}/{count} 次，实车零发射。", flush=True)
            missing = sorted(set(range(1, count + 1)) - completed)
            if missing:
                sys.exit(f"已返航，未完成点位 {missing}")
            print(f"已完成 {count} 个点并返航，请核对播报、发射动作和实际入框。")
            break
