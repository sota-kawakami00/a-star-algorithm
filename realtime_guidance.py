"""
リアルタイム誘導システム
動的な混雑状況に応じた経路の再計算と誘導
"""

import time
import threading
import json
from typing import Dict, List, Tuple, Callable, Optional
from dataclasses import dataclass
from astar_algorithm import AStarPathfinder, simulate_sensor_data


@dataclass
class GuidanceStep:
    """誘導ステップ"""
    position: Tuple[int, int]
    direction: str
    distance: float
    congestion_level: str
    estimated_time: float


class RealtimeGuidanceSystem:
    """リアルタイム誘導システム"""

    def __init__(self, grid_size: Tuple[int, int]):
        self.pathfinder = AStarPathfinder(grid_size)
        self.setup_sensors()

        # 誘導状態
        self.current_position = (0, 0)
        self.target_position = (19, 19)
        self.current_path = []
        self.path_index = 0

        # リアルタイム更新
        self.update_interval = 1.0  # 1秒ごと
        self.is_running = False
        self.update_thread = None

        # コールバック
        self.on_path_updated: Optional[Callable] = None
        self.on_guidance_step: Optional[Callable] = None
        self.on_congestion_alert: Optional[Callable] = None

        # パフォーマンス監視
        self.stats = {
            'path_calculations': 0,
            'reroutes': 0,
            'total_distance': 0.0,
            'estimated_arrival': 0.0
        }

    def setup_sensors(self):
        """センサーを設定"""
        sensors = {
            'A': (5, 5),
            'B': (15, 5),
            'C': (5, 15),
            'D': (15, 15)
        }

        for sensor_name, (x, y) in sensors.items():
            self.pathfinder.congestion_manager.add_sensor(x, y, sensor_name)

    def calculate_direction(self, from_pos: Tuple[int, int], to_pos: Tuple[int, int]) -> str:
        """方向を計算"""
        dx = to_pos[0] - from_pos[0]
        dy = to_pos[1] - from_pos[1]

        if dx == 0 and dy == 0:
            return "到着"
        elif dx > 0 and dy == 0:
            return "東"
        elif dx < 0 and dy == 0:
            return "西"
        elif dx == 0 and dy > 0:
            return "南"
        elif dx == 0 and dy < 0:
            return "北"
        elif dx > 0 and dy > 0:
            return "南東"
        elif dx < 0 and dy > 0:
            return "南西"
        elif dx > 0 and dy < 0:
            return "北東"
        elif dx < 0 and dy < 0:
            return "北西"

    def get_congestion_level_text(self, congestion: float) -> str:
        """混雑度をテキストに変換"""
        if congestion < 0.3:
            return "空いています"
        elif congestion < 0.7:
            return "やや混雑"
        else:
            return "混雑中"

    def calculate_path(self) -> bool:
        """経路を計算"""
        new_path, debug_info = self.pathfinder.find_path(
            self.current_position, self.target_position
        )

        if new_path:
            # 経路が変更された場合のみ更新
            if new_path != self.current_path:
                self.current_path = new_path
                self.path_index = 0
                self.stats['path_calculations'] += 1

                # 既存経路からの大幅な変更を検出
                if len(new_path) > 1:
                    self.stats['reroutes'] += 1

                if self.on_path_updated:
                    self.on_path_updated(self.current_path, debug_info)

            return True
        return False

    def get_current_guidance_step(self) -> Optional[GuidanceStep]:
        """現在の誘導ステップを取得"""
        if not self.current_path or self.path_index >= len(self.current_path) - 1:
            return None

        current_pos = self.current_path[self.path_index]
        next_pos = self.current_path[self.path_index + 1]

        # 方向と距離を計算
        direction = self.calculate_direction(current_pos, next_pos)
        distance = ((next_pos[0] - current_pos[0]) ** 2 +
                   (next_pos[1] - current_pos[1]) ** 2) ** 0.5

        # 混雑度を確認
        congestion = self.pathfinder.congestion_manager.get_congestion_at(
            next_pos[0], next_pos[1]
        )
        congestion_level = self.get_congestion_level_text(congestion)

        # 推定時間（混雑度を考慮）
        base_time = distance * 0.5  # 基本移動時間
        congestion_penalty = congestion * 2.0  # 混雑ペナルティ
        estimated_time = base_time + congestion_penalty

        return GuidanceStep(
            position=next_pos,
            direction=direction,
            distance=distance,
            congestion_level=congestion_level,
            estimated_time=estimated_time
        )

    def advance_position(self):
        """位置を進める（シミュレーション用）"""
        if self.current_path and self.path_index < len(self.current_path) - 1:
            self.path_index += 1
            self.current_position = self.current_path[self.path_index]

            # 統計更新
            if self.path_index > 0:
                prev_pos = self.current_path[self.path_index - 1]
                distance = ((self.current_position[0] - prev_pos[0]) ** 2 +
                           (self.current_position[1] - prev_pos[1]) ** 2) ** 0.5
                self.stats['total_distance'] += distance

    def check_congestion_alerts(self):
        """混雑アラートをチェック"""
        if not self.current_path:
            return

        # 先の経路の混雑度をチェック
        look_ahead = min(3, len(self.current_path) - self.path_index - 1)

        for i in range(1, look_ahead + 1):
            if self.path_index + i < len(self.current_path):
                pos = self.current_path[self.path_index + i]
                congestion = self.pathfinder.congestion_manager.get_congestion_at(
                    pos[0], pos[1]
                )

                if congestion > 0.8:  # 高い混雑度
                    if self.on_congestion_alert:
                        self.on_congestion_alert(pos, congestion)
                    break

    def update_sensor_data(self):
        """センサーデータを更新"""
        sensor_data = simulate_sensor_data()
        for sensor_name, congestion in sensor_data.items():
            self.pathfinder.congestion_manager.update_sensor_data(sensor_name, congestion)

    def guidance_loop(self):
        """誘導メインループ"""
        while self.is_running:
            try:
                # センサーデータ更新
                self.update_sensor_data()

                # 経路再計算
                self.calculate_path()

                # 混雑アラートチェック
                self.check_congestion_alerts()

                # 誘導ステップの提供
                guidance_step = self.get_current_guidance_step()
                if guidance_step and self.on_guidance_step:
                    self.on_guidance_step(guidance_step)

                time.sleep(self.update_interval)

            except Exception as e:
                print(f"誘導ループエラー: {e}")
                break

    def start_guidance(self, start_pos: Tuple[int, int], target_pos: Tuple[int, int]):
        """誘導開始"""
        self.current_position = start_pos
        self.target_position = target_pos
        self.path_index = 0
        self.stats = {
            'path_calculations': 0,
            'reroutes': 0,
            'total_distance': 0.0,
            'estimated_arrival': 0.0
        }

        # 初期経路計算
        self.calculate_path()

        # バックグラウンドで誘導開始
        if not self.is_running:
            self.is_running = True
            self.update_thread = threading.Thread(target=self.guidance_loop)
            self.update_thread.daemon = True
            self.update_thread.start()

    def stop_guidance(self):
        """誘導停止"""
        self.is_running = False
        if self.update_thread:
            self.update_thread.join(timeout=2.0)

    def get_navigation_summary(self) -> Dict:
        """ナビゲーション要約を取得"""
        if not self.current_path:
            return {}

        remaining_distance = 0.0
        remaining_time = 0.0

        for i in range(self.path_index, len(self.current_path) - 1):
            current_pos = self.current_path[i]
            next_pos = self.current_path[i + 1]

            distance = ((next_pos[0] - current_pos[0]) ** 2 +
                       (next_pos[1] - current_pos[1]) ** 2) ** 0.5
            congestion = self.pathfinder.congestion_manager.get_congestion_at(
                next_pos[0], next_pos[1]
            )

            remaining_distance += distance
            remaining_time += distance * 0.5 + congestion * 2.0

        progress = self.path_index / max(1, len(self.current_path) - 1) * 100

        return {
            'current_position': self.current_position,
            'target_position': self.target_position,
            'progress_percent': progress,
            'remaining_distance': remaining_distance,
            'estimated_remaining_time': remaining_time,
            'total_steps': len(self.current_path),
            'completed_steps': self.path_index,
            'stats': self.stats.copy()
        }


class GuidanceDemo:
    """誘導システムのデモンストレーション"""

    def __init__(self):
        self.guidance_system = RealtimeGuidanceSystem((20, 20))
        self.setup_callbacks()

    def setup_callbacks(self):
        """コールバックを設定"""
        self.guidance_system.on_path_updated = self.on_path_updated
        self.guidance_system.on_guidance_step = self.on_guidance_step
        self.guidance_system.on_congestion_alert = self.on_congestion_alert

    def on_path_updated(self, path: List[Tuple[int, int]], debug_info: Dict):
        """経路更新時のコールバック"""
        print(f"\n📍 経路が更新されました:")
        print(f"   経路長: {len(path)} ステップ")
        print(f"   探索ノード数: {debug_info.get('nodes_explored', 0)}")
        print(f"   経路コスト: {debug_info.get('path_cost', 0):.2f}")

    def on_guidance_step(self, step: GuidanceStep):
        """誘導ステップのコールバック"""
        print(f"🧭 次の誘導: {step.direction}方向へ {step.distance:.1f}m")
        print(f"   目的地: {step.position}")
        print(f"   混雑状況: {step.congestion_level}")
        print(f"   推定時間: {step.estimated_time:.1f}秒")

    def on_congestion_alert(self, position: Tuple[int, int], congestion: float):
        """混雑アラートのコールバック"""
        print(f"⚠️  混雑警告: 位置{position}で高い混雑度 ({congestion:.1%})")

    def run_demo(self):
        """デモ実行"""
        print("=== A*アルゴリズム リアルタイム誘導システム デモ ===\n")

        # 誘導開始
        start_pos = (0, 0)
        target_pos = (19, 19)
        print(f"🚀 誘導開始: {start_pos} → {target_pos}")

        self.guidance_system.start_guidance(start_pos, target_pos)

        try:
            # シミュレーション実行
            for step in range(30):  # 30ステップのシミュレーション
                time.sleep(2)

                # 位置を進める
                self.guidance_system.advance_position()

                # 現在状況を表示
                summary = self.guidance_system.get_navigation_summary()
                if summary:
                    print(f"\n📊 現在の状況 (ステップ {step + 1}):")
                    print(f"   現在位置: {summary['current_position']}")
                    print(f"   進捗: {summary['progress_percent']:.1f}%")
                    print(f"   残り距離: {summary['remaining_distance']:.1f}")
                    print(f"   推定残り時間: {summary['estimated_remaining_time']:.1f}秒")

                # 目標到達チェック
                if summary['current_position'] == target_pos:
                    print(f"\n🎉 目標に到達しました！")
                    break

        except KeyboardInterrupt:
            print("\n\n⏸️  デモを停止しています...")

        finally:
            self.guidance_system.stop_guidance()
            print("\n✅ デモが完了しました。")


if __name__ == "__main__":
    demo = GuidanceDemo()
    demo.run_demo()