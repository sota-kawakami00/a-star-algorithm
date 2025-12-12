"""
A*アルゴリズム実装
混雑度を考慮した経路探索システム
"""

import heapq
import math
from typing import List, Tuple, Dict, Set, Optional
import random
from dataclasses import dataclass, field


@dataclass
class Node:
    """ノード（座標点）を表すクラス"""
    x: int
    y: int
    g_cost: float = 0.0  # スタートからの実際のコスト
    h_cost: float = 0.0  # ゴールまでのヒューリスティックコスト
    f_cost: float = field(init=False)  # g_cost + h_cost
    parent: Optional['Node'] = None
    congestion: float = 0.0  # 混雑度 (0: 空いている, 1: 混雑)

    def __post_init__(self):
        self.f_cost = self.g_cost + self.h_cost

    def __lt__(self, other):
        return self.f_cost < other.f_cost

    def __eq__(self, other):
        return self.x == other.x and self.y == other.y

    def __hash__(self):
        return hash((self.x, self.y))


class CongestionManager:
    """混雑度管理システム"""

    def __init__(self, grid_size: Tuple[int, int]):
        self.grid_width, self.grid_height = grid_size
        self.sensors = {}  # センサー位置: {座標: センサー名}
        self.congestion_data = {}  # 混雑度データ
        self.influence_radius = 3  # センサーの影響範囲

    def add_sensor(self, x: int, y: int, sensor_name: str):
        """センサーを追加"""
        self.sensors[(x, y)] = sensor_name
        self.congestion_data[sensor_name] = 0.0

    def update_sensor_data(self, sensor_name: str, congestion_value: float):
        """センサーデータを更新 (0: 混雑なし, 1: 混雑)"""
        if sensor_name in self.congestion_data:
            self.congestion_data[sensor_name] = max(0.0, min(1.0, congestion_value))

    def get_congestion_at(self, x: int, y: int) -> float:
        """指定座標の混雑度を計算"""
        total_influence = 0.0
        total_weight = 0.0

        for (sx, sy), sensor_name in self.sensors.items():
            distance = math.sqrt((x - sx) ** 2 + (y - sy) ** 2)

            if distance <= self.influence_radius:
                # 距離に応じた重み（近いほど影響大）
                weight = max(0, 1 - (distance / self.influence_radius))
                congestion = self.congestion_data[sensor_name]
                total_influence += congestion * weight
                total_weight += weight

        if total_weight > 0:
            return total_influence / total_weight
        return 0.0


class AStarPathfinder:
    """A*アルゴリズム経路探索クラス"""

    def __init__(self, grid_size: Tuple[int, int], obstacles: Set[Tuple[int, int]] = None):
        self.grid_width, self.grid_height = grid_size
        self.obstacles = obstacles or set()
        self.congestion_manager = CongestionManager(grid_size)

        # A*パラメータ
        self.congestion_weight = 10.0  # 混雑度の重み
        self.diagonal_cost = math.sqrt(2)  # 斜め移動のコスト
        self.straight_cost = 1.0  # 直線移動のコスト

    def heuristic(self, node: Node, goal: Node) -> float:
        """ヒューリスティック関数（マンハッタン距離）"""
        return abs(node.x - goal.x) + abs(node.y - goal.y)

    def get_neighbors(self, node: Node) -> List[Tuple[int, int]]:
        """隣接ノードの座標を取得（8方向）"""
        neighbors = []
        directions = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

        for dx, dy in directions:
            nx, ny = node.x + dx, node.y + dy

            # グリッド範囲内かつ障害物でない場合
            if (0 <= nx < self.grid_width and
                0 <= ny < self.grid_height and
                (nx, ny) not in self.obstacles):
                neighbors.append((nx, ny))

        return neighbors

    def calculate_movement_cost(self, from_node: Node, to_x: int, to_y: int) -> float:
        """移動コストを計算（混雑度を考慮）"""
        # 基本移動コスト
        if abs(from_node.x - to_x) == 1 and abs(from_node.y - to_y) == 1:
            base_cost = self.diagonal_cost
        else:
            base_cost = self.straight_cost

        # 目的地の混雑度を取得
        congestion = self.congestion_manager.get_congestion_at(to_x, to_y)

        # 混雑度に基づくペナルティを追加
        congestion_penalty = congestion * self.congestion_weight

        return base_cost + congestion_penalty

    def find_path(self, start: Tuple[int, int], goal: Tuple[int, int]) -> Tuple[List[Tuple[int, int]], Dict]:
        """A*アルゴリズムで経路を探索"""
        start_node = Node(start[0], start[1])
        goal_node = Node(goal[0], goal[1])

        # オープンリスト（未探索ノード）とクローズドリスト（探索済みノード）
        open_list = []
        closed_set = set()

        # ノード管理用辞書
        all_nodes = {(start[0], start[1]): start_node}

        heapq.heappush(open_list, start_node)

        # デバッグ情報
        debug_info = {
            'nodes_explored': 0,
            'max_open_list_size': 0,
            'path_cost': 0,
            'congestion_avoided': 0
        }

        while open_list:
            debug_info['max_open_list_size'] = max(debug_info['max_open_list_size'], len(open_list))

            current_node = heapq.heappop(open_list)
            debug_info['nodes_explored'] += 1

            # ゴールに到達した場合
            if current_node.x == goal_node.x and current_node.y == goal_node.y:
                path = self._reconstruct_path(current_node)
                debug_info['path_cost'] = current_node.g_cost
                return path, debug_info

            closed_set.add((current_node.x, current_node.y))

            # 隣接ノードを探索
            for neighbor_x, neighbor_y in self.get_neighbors(current_node):
                if (neighbor_x, neighbor_y) in closed_set:
                    continue

                # 移動コストを計算
                movement_cost = self.calculate_movement_cost(current_node, neighbor_x, neighbor_y)
                tentative_g_cost = current_node.g_cost + movement_cost

                # 既存ノードか新規ノードかを確認
                neighbor_key = (neighbor_x, neighbor_y)
                if neighbor_key not in all_nodes:
                    neighbor_node = Node(neighbor_x, neighbor_y)
                    neighbor_node.congestion = self.congestion_manager.get_congestion_at(neighbor_x, neighbor_y)
                    all_nodes[neighbor_key] = neighbor_node
                else:
                    neighbor_node = all_nodes[neighbor_key]

                # より良いパスが見つかった場合
                if tentative_g_cost < neighbor_node.g_cost or neighbor_node.g_cost == 0:
                    neighbor_node.parent = current_node
                    neighbor_node.g_cost = tentative_g_cost
                    neighbor_node.h_cost = self.heuristic(neighbor_node, goal_node)
                    neighbor_node.f_cost = neighbor_node.g_cost + neighbor_node.h_cost

                    if neighbor_node not in open_list:
                        heapq.heappush(open_list, neighbor_node)

        return [], debug_info  # パスが見つからない場合

    def _reconstruct_path(self, goal_node: Node) -> List[Tuple[int, int]]:
        """ゴールノードから逆算してパスを構築"""
        path = []
        current = goal_node

        while current is not None:
            path.append((current.x, current.y))
            current = current.parent

        path.reverse()
        return path


def simulate_sensor_data() -> Dict[str, float]:
    """センサーデータをシミュレート"""
    return {
        'A': random.uniform(0, 1),
        'B': random.uniform(0, 1),
        'C': random.uniform(0, 1),
        'D': random.uniform(0, 1)
    }


if __name__ == "__main__":
    # テスト実行
    grid_size = (20, 20)
    pathfinder = AStarPathfinder(grid_size)

    # センサーを配置（A, B, C, D）
    pathfinder.congestion_manager.add_sensor(5, 5, 'A')
    pathfinder.congestion_manager.add_sensor(15, 5, 'B')
    pathfinder.congestion_manager.add_sensor(5, 15, 'C')
    pathfinder.congestion_manager.add_sensor(15, 15, 'D')

    # 混雑度をシミュレート
    sensor_data = simulate_sensor_data()
    for sensor_name, congestion in sensor_data.items():
        pathfinder.congestion_manager.update_sensor_data(sensor_name, congestion)

    print("センサーデータ:", sensor_data)

    # 経路探索
    start = (0, 0)
    goal = (19, 19)
    path, debug_info = pathfinder.find_path(start, goal)

    print(f"経路: {path}")
    print(f"デバッグ情報: {debug_info}")