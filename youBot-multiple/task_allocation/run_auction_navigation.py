#!/usr/bin/env python3
"""
拍卖算法任务分配 + Nav2 导航执行

功能：
  1. 使用拍卖算法将多目标任务分配给多台机器人
  2. 每个任务 = 起点 + 终点，小车先到起点再到终点
  3. 多台机器人并行执行各自的导航任务

用法：
  # 默认使用脚本内置的任务点
  python3 task_allocation/run_auction_navigation.py

  # 从 JSON 文件加载自定义任务点
  python3 task_allocation/run_auction_navigation.py --tasks custom_tasks.json

  # 指定 ε 参数和随机种子
  python3 task_allocation/run_auction_navigation.py --epsilon 0.8 --seed 42

  # 只打印分配结果，不执行导航（dry-run）
  python3 task_allocation/run_auction_navigation.py --dry-run
"""

import argparse
import json
import subprocess
import sys
import threading
from pathlib import Path


def get_project_root():
    return Path(__file__).resolve().parent.parent


def load_tasks_from_json(path):
    with open(path, 'r') as f:
        data = json.load(f)
    return data.get('robots', []), data.get('tasks', [])


def run_navigation(robot_id, x, y, yaw, label, project_root, dry_run=False):
    """执行单个导航目标点"""
    script = project_root / 'navigation2' / 'send_goal.py'
    cmd = [
        sys.executable, str(script),
        '--robot', robot_id,
        '--x1', str(x),
        '--y1', str(y),
        '--yaw1', str(yaw),
        '--x2', str(x),
        '--y2', str(y),
        '--yaw2', str(yaw),
    ]

    if dry_run:
        cmd_str = ' '.join(cmd)
        print(f'  [DRY-RUN] {label}: {cmd_str}')
        return True

    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode == 0:
        return True
    else:
        print(f'  [{robot_id}] 导航失败 ({label}): {result.stderr.strip()}')
        return False


def navigate_robot(robot_id, task_list, task_map, project_root, dry_run):
    """单个机器人的任务序列执行（串行）"""
    total = len(task_list)
    for i, t in enumerate(task_list):
        desc = t.get('desc', t['id'])
        print(f'[{robot_id}] ({i+1}/{total}) {desc}')
        print(f'  └─ 步骤1: 导航到起点 ({t["start_x"]:.1f}, {t["start_y"]:.1f})')

        success = run_navigation(
            robot_id, t['start_x'], t['start_y'], t['start_yaw'],
            f'{t["id"]} 起点', project_root, dry_run,
        )
        if not success:
            print(f'[{robot_id}] ⚠ 任务 {i+1} 起点导航失败，跳过后续任务')
            break

        print(f'  └─ 步骤2: 导航到终点 ({t["goal_x"]:.1f}, {t["goal_y"]:.1f})')
        success = run_navigation(
            robot_id, t['goal_x'], t['goal_y'], t['goal_yaw'],
            f'{t["id"]} 终点', project_root, dry_run,
        )
        if not success:
            print(f'[{robot_id}] ⚠ 任务 {i+1} 终点导航失败')
            break


def main():
    parser = argparse.ArgumentParser(
        description='拍卖算法任务分配 + Nav2 导航执行',
    )
    parser.add_argument('--tasks', type=str, default='',
                        help='任务 JSON 文件路径（可选，默认使用内置任务点）')
    parser.add_argument('--epsilon', type=float, default=0.5,
                        help='拍卖算法 ε 参数，默认 0.5')
    parser.add_argument('--seed', type=int, default=None,
                        help='随机种子')
    parser.add_argument('--dry-run', action='store_true',
                        help='仅打印分配结果，不执行导航')
    args = parser.parse_args()

    PROJECT_ROOT = get_project_root()
    sys.path.insert(0, str(PROJECT_ROOT))

    from task_allocation.task_allocation_launch import (
        AuctionAllocator,
        START_POINTS,
        GOAL_POINTS,
        make_tasks_from_pairs,
    )

    # ====== 定义机器人和任务 ======
    if args.tasks:
        robots, tasks = load_tasks_from_json(args.tasks)
    else:
        robots = [
            {'id': 'youBot1', 'x': -13.0, 'y': -7.0},
            {'id': 'youBot2', 'x': 0.0,   'y': 8.0},
        ]
        tasks = make_tasks_from_pairs(START_POINTS, GOAL_POINTS, n=7, seed=args.seed)

    print()
    print('==================================================')
    print('  拍卖算法分配多目标任务')
    print('==================================================')
    print()

    # ====== 运行拍卖算法 ======
    allocator = AuctionAllocator(epsilon=args.epsilon, seed=args.seed)
    assignments, metrics = allocator.allocate(robots, tasks)

    task_map = {t['id']: t for t in tasks}

    # ====== 执行导航 ======
    if args.dry_run:
        print()
        print('--- 导航任务序列 (dry-run) ---')
    else:
        print()
        print('--- 开始执行导航 ---')

    threads = []
    for r in robots:
        r_id = r['id']
        assigned_tasks = [task_map[t_id] for t_id in assignments[r_id]]
        if not assigned_tasks:
            print(f'[{r_id}] 无分配任务，跳过')
            continue

        t = threading.Thread(
            target=navigate_robot,
            args=(r_id, assigned_tasks, task_map, PROJECT_ROOT, args.dry_run),
        )
        threads.append(t)
        t.start()

    for t in threads:
        t.join()

    print()
    if args.dry_run:
        print('分配预览完成')
    else:
        print('所有任务执行完毕')


if __name__ == '__main__':
    main()
