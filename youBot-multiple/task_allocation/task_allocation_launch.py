#!/usr/bin/env python3
"""
多机器人任务分配 — 拍卖算法 (Auction Algorithm)

功能：
  1. 使用并行拍卖算法将 N 个任务 (N > M) 分配给 M 台机器人
  2. 每轮每个机器人竞标一个最优任务，多轮迭代完成分配
  3. 带边际成本递增机制，确保任务均匀分配
  4. 支持论文级别的迭代日志输出

用法：
  # 独立模式：使用预定义候选点
  python3 task_allocation/task_allocation_launch.py

  # 指定机器人列表和任务列表
  python3 task_allocation/task_allocation_launch.py --robots robot1,robot2 --tasks 8

  # 输出为 shell 命令格式
  python3 task_allocation/task_allocation_launch.py --format shell

算法参考:
  Bertsekas, D. P. (1981). "A new algorithm for the assignment problem."
  Mathematical Programming, 21(1), 152-171.
"""

import argparse
import math
import random
import sys
import json
from copy import deepcopy


# ========== 候选起点集合 ==========
# 每个点格式: (x, y, yaw)
START_POINTS = [
    (0.0, -5.0, 0.0), (0.0, -7.0, 0.0), (0.0, -9.0, 0.0), (0.0, -11.0, 0.0),
    (-3.0, -5.0, 0.0), (-3.0, -7.0, 0.0), (-3.0, -9.0, 0.0), (-3.0, -11.0, 0.0),
    (-6.0, -5.0, 0.0), (-6.0, -7.0, 0.0), (-6.0, -9.0, 0.0), (-6.0, -11.0, 0.0),
    (-9.0, -5.0, 0.0), (-9.0, -7.0, 0.0), (-9.0, -9.0, 0.0), (-9.0, -11.0, 0.0),
]

# ========== 候选终点集合 ==========
# 每个点格式: (x, y, yaw)
GOAL_POINTS = [
    (9.0, 12.0, 1.57), (10.0, 12.0, 1.57), (11.0, 12.0, 1.57), (13.0, 12.0, 1.57),
    (10.0, -7.0, -1.57), (11.0, -7.0, -1.57), (12.0, -7.0, -1.57)
]


def _dist(x1, y1, x2, y2):
    """欧氏距离"""
    return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)


def make_tasks_from_pairs(start_pool, goal_pool, n=None, offset=0, seed=None):
    """
    将起点和终点配对生成任务列表

    每个任务 = 一个起点 + 一个终点，小车必须先到起点再到终点才算完成任务。
    分配时成本为: dist(机器人→起点) + dist(起点→终点)。

    Args:
        start_pool: 候选起点列表 [(x, y, yaw), ...]
        goal_pool:  候选终点列表 [(x, y, yaw), ...]
        n:          生成任务数，默认 min(len(start_pool), len(goal_pool))
        offset:     任务编号偏移
        seed:       随机种子
    Returns:
        list[dict]: 每项含 id, start_x, start_y, start_yaw, goal_x, goal_y, goal_yaw, desc
    """
    if n is None:
        n = min(len(start_pool), len(goal_pool))
    n = min(n, len(start_pool), len(goal_pool))

    if seed is not None:
        random.seed(seed)
    selected_starts = random.sample(start_pool, n)
    selected_goals = random.sample(goal_pool, n)

    tasks = []
    for j in range(n):
        sx, sy, syaw = selected_starts[j]
        gx, gy, gyaw = selected_goals[j]
        tasks.append({
            'id': f"task_{j+1+offset:02d}",
            'start_x': sx, 'start_y': sy, 'start_yaw': syaw,
            'goal_x': gx, 'goal_y': gy, 'goal_yaw': gyaw,
            'desc': f"task_{j+1+offset:02d}",
        })
    return tasks


class AuctionAllocator:
    """
    拍卖算法任务分配器

    针对 "任务数 > 机器人数" 的场景，使用并行拍卖 + 边际成本递增：
      每轮所有机器人同时对其最优任务出价，赢得任务的机器人边际成本增加，
      使其在后续轮次中竞争力下降，从而自然实现负载均衡。
    """

    def __init__(self, epsilon=0.5, seed=None):
        """
        Args:
            epsilon: 调价步长。越大则分配越均匀（负载均衡更强），
                     但可能偏离最优距离分配。建议范围 [0.1, 1.0]。
            seed:    随机种子，用于可重复实验
        """
        self.epsilon = epsilon
        if seed is not None:
            random.seed(seed)

        self.round_logs = []

    def allocate(self, robots, tasks):
        """
        执行拍卖算法分配

        Args:
            robots: list[dict], 每项格式:
                    {'id': str, 'x': float, 'y': float}
            tasks:  list[dict], 每项格式:
                    {'id': str,
                     'start_x': float, 'start_y': float, 'start_yaw': float,
                     'goal_x':  float, 'goal_y':  float, 'goal_yaw':  float}

        Returns:
            assignments: dict, {robot_id: [task_id, ...]}
            metrics:     dict, 分配统计信息
        """
        n_robots = len(robots)
        n_tasks = len(tasks)

        if n_robots == 0 or n_tasks == 0:
            return {}, {}

        self.round_logs = []
        robot_map = {r['id']: r for r in robots}
        task_map = {t['id']: t for t in tasks}

        value_matrix = self._compute_value_matrix(robots, tasks)

        task_prices = {t['id']: 0.0 for t in tasks}
        robot_base_cost = {r['id']: 0.0 for r in robots}
        robot_task_count = {r['id']: 0 for r in robots}
        assignments = {r['id']: [] for r in robots}
        assigned_set = set()

        unassigned = [t['id'] for t in tasks]
        round_idx = 0

        print(f"\n{'='*65}")
        print(f"  拍卖算法开始分配")
        print(f"  机器人: {n_robots} 台  |  任务: {n_tasks} 个  |  ε = {self.epsilon}")
        print(f"{'='*65}\n")

        while unassigned:
            round_idx += 1
            bids = {}

            print(f"  ┌─────────────────────────────────────────────────────────┐")
            print(f"  │  第 {round_idx:2d} 轮拍卖  (剩余未分配任务: {len(unassigned):2d} 个)                    │")
            print(f"  └─────────────────────────────────────────────────────────┘")

            for r_id in [rb['id'] for rb in robots]:
                best_task = None
                best_profit = -float('inf')
                second_best_profit = -float('inf')

                for t_id in unassigned:
                    profit = (value_matrix[r_id][t_id]
                              - task_prices[t_id]
                              - robot_base_cost[r_id])
                    if profit > best_profit:
                        second_best_profit = best_profit
                        best_profit = profit
                        best_task = t_id
                    elif profit > second_best_profit:
                        second_best_profit = profit

                if best_task is None:
                    continue

                if second_best_profit == -float('inf'):
                    bid_amount = task_prices[best_task] + self.epsilon
                else:
                    bid_amount = (task_prices[best_task]
                                  + (best_profit - second_best_profit)
                                  + self.epsilon)

                if best_task not in bids or bid_amount > bids[best_task][1]:
                    bids[best_task] = (r_id, bid_amount)

                task_desc = task_map[best_task].get('desc', best_task[:8])
                t = task_map[best_task]
                print(f"    [{r_id:12s}] 竞标 [{task_desc:10s}]  "
                      f"({t['start_x']:5.1f},{t['start_y']:5.1f})→({t['goal_x']:5.1f},{t['goal_y']:5.1f})  "
                      f"利润={best_profit:+7.2f}  "
                      f"出价={bid_amount:7.2f}")

            round_assignments = []
            for t_id, (winner_id, bid) in bids.items():
                if t_id in assigned_set:
                    continue
                task_prices[t_id] = bid
                assignments[winner_id].append(t_id)
                robot_task_count[winner_id] += 1
                robot_base_cost[winner_id] += self.epsilon
                assigned_set.add(t_id)
                round_assignments.append((t_id, winner_id))

                task_desc = task_map[t_id].get('desc', t_id[:8])
                t_win = task_map[t_id]
                print(f"    >>> [{winner_id:12s}] 赢得 [{task_desc:10s}]  "
                      f"({t_win['start_x']:5.1f},{t_win['start_y']:5.1f})→({t_win['goal_x']:5.1f},{t_win['goal_y']:5.1f})  "
                      f"最终出价={bid:7.2f}  "
                      f"累积成本={robot_base_cost[winner_id]:7.2f}")

            unassigned = [t for t in unassigned if t not in assigned_set]

            self.round_logs.append({
                'round': round_idx,
                'bids': {t: {'robot': r, 'bid': b} for t, (r, b) in bids.items()},
                'winners': round_assignments,
                'prices': deepcopy(task_prices),
                'base_costs': deepcopy(robot_base_cost),
                'remaining': len(unassigned),
            })

            print(f"    本轮分配 {len(round_assignments)} 个任务，"
                  f"剩余 {len(unassigned)} 个未分配\n")

            if len(round_assignments) == 0 and unassigned:
                print(f"  ⚠ 本轮无新分配，强制分配剩余任务")
                for t_id in unassigned:
                    best_robot = None
                    best_val = -float('inf')
                    for r_id in [rb['id'] for rb in robots]:
                        val = value_matrix[r_id][t_id] - robot_base_cost[r_id]
                        if val > best_val:
                            best_val = val
                            best_robot = r_id
                    assignments[best_robot].append(t_id)
                    robot_task_count[best_robot] += 1
                    robot_base_cost[best_robot] += self.epsilon
                    assigned_set.add(t_id)
                    task_desc = task_map[t_id].get('desc', t_id[:8])
                    print(f"    >>> [{best_robot:12s}] 强制分配 [{task_desc:10s}]")
                break

        metrics = self._compute_metrics(assignments, robots, tasks, value_matrix)
        self._print_summary(assignments, robots, tasks, metrics)

        return assignments, metrics

    def _compute_value_matrix(self, robots, tasks):
        """
        计算价值矩阵

        每个任务的价值 = -(dist(机器人→起点) + dist(起点→终点))
        即机器人从当前位置到任务起点、再从起点到终点的总路程的负值。
        """
        matrix = {}
        for r in robots:
            matrix[r['id']] = {}
            for t in tasks:
                d_robot_to_start = _dist(r['x'], r['y'], t['start_x'], t['start_y'])
                d_start_to_goal = _dist(t['start_x'], t['start_y'], t['goal_x'], t['goal_y'])
                matrix[r['id']][t['id']] = -(d_robot_to_start + d_start_to_goal)
        return matrix

    def _compute_metrics(self, assignments, robots, tasks, value_matrix):
        """计算分配统计指标"""
        task_map = {t['id']: t for t in tasks}

        total_value = 0.0
        sum_robot_to_start = 0.0
        sum_start_to_goal = 0.0
        robot_stats = {}

        for r in robots:
            r_id = r['id']
            task_list = assignments[r_id]
            n = len(task_list)
            r2s_list = []
            s2g_list = []
            for t_id in task_list:
                d_r2s = _dist(r['x'], r['y'], task_map[t_id]['start_x'], task_map[t_id]['start_y'])
                d_s2g = _dist(task_map[t_id]['start_x'], task_map[t_id]['start_y'],
                              task_map[t_id]['goal_x'], task_map[t_id]['goal_y'])
                r2s_list.append(d_r2s)
                s2g_list.append(d_s2g)
                sum_robot_to_start += d_r2s
                sum_start_to_goal += d_s2g
                total_value += value_matrix[r_id][t_id]

            total_task_dist = sum(r2s_list[j] + s2g_list[j] for j in range(n))

            robot_stats[r_id] = {
                'task_count': n,
                'r2s_distances': r2s_list,
                's2g_distances': s2g_list,
                'total_distance': total_task_dist,
                'avg_distance': total_task_dist / n if n > 0 else 0.0,
            }

        task_counts = [len(assignments[r['id']]) for r in robots]
        mean_tasks = sum(task_counts) / len(task_counts) if task_counts else 0
        variance = sum((c - mean_tasks) ** 2 for c in task_counts) / len(task_counts) if task_counts else 0

        metrics = {
            'total_distance': sum_robot_to_start + sum_start_to_goal,
            'sum_robot_to_start': sum_robot_to_start,
            'sum_start_to_goal': sum_start_to_goal,
            'total_value': total_value,
            'mean_task_per_robot': mean_tasks,
            'load_variance': variance,
            'load_balance_std': math.sqrt(variance),
            'robot_stats': robot_stats,
            'n_rounds': len(self.round_logs),
        }

        return metrics

    def _print_summary(self, assignments, robots, tasks, metrics):
        """打印分配结果摘要"""
        task_map = {t['id']: t for t in tasks}

        print(f"\n{'='*65}")
        print(f"  ✅ 拍卖完成 | 共 {metrics['n_rounds']} 轮 | "
              f"总路程: {metrics['total_distance']:.2f} m")
        print(f"  (其中: 机器人→起点 {metrics['sum_robot_to_start']:.2f}m, "
              f"起点→终点 {metrics['sum_start_to_goal']:.2f}m)")
        print(f"{'='*65}\n")

        for r in robots:
            r_id = r['id']
            task_list = assignments[r_id]
            s = metrics['robot_stats'][r_id]

            print(f"  [{r_id}]")
            print(f"    分配任务数: {s['task_count']} 个")
            print(f"    总路程:     {s['total_distance']:8.2f} m")
            print(f"    平均路程:   {s['avg_distance']:8.2f} m")
            print(f"    任务列表 (起点 → 终点):")
            for i, t_id in enumerate(task_list):
                t = task_map[t_id]
                d_r2s = s['r2s_distances'][i]
                d_s2g = s['s2g_distances'][i]
                print(f"      [{i+1}] ({t['start_x']:6.1f}, {t['start_y']:6.1f}) → "
                      f"({t['goal_x']:6.1f}, {t['goal_y']:6.1f})  "
                      f"路程={d_r2s:.1f}+{d_s2g:.1f}={d_r2s+d_s2g:.1f}m")
            print()

        print(f"  {'─'*55}")
        print(f"  负载均衡指标:")
        print(f"    平均任务数/机器人: {metrics['mean_task_per_robot']:.2f}")
        print(f"    负载标准差:        {metrics['load_balance_std']:.2f}")
        print(f"    (0 = 完全均衡, 值越大表示分配越不均)")
        print(f"{'='*65}\n")
