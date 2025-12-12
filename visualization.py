"""
A*アルゴリズム視覚化システム
リアルタイム混雑度更新と経路表示
"""

import pygame
import sys
import time
import random
import math
from typing import List, Tuple, Dict
from astar_algorithm import AStarPathfinder, simulate_sensor_data

# 色定義
COLORS = {
    'WHITE': (255, 255, 255),
    'BLACK': (0, 0, 0),
    'RED': (255, 0, 0),
    'GREEN': (0, 255, 0),
    'BLUE': (0, 0, 255),
    'GRAY': (128, 128, 128),
    'LIGHT_GRAY': (200, 200, 200),
    'DARK_GRAY': (64, 64, 64),
    'YELLOW': (255, 255, 0),
    'ORANGE': (255, 165, 0),
    'PURPLE': (128, 0, 128),
    'CYAN': (0, 255, 255),
    'PINK': (255, 192, 203)
}

class CongestionVisualizer:
    """混雑度可視化システム"""

    def __init__(self, grid_size: Tuple[int, int], cell_size: int = 25):
        pygame.init()
        self.grid_width, self.grid_height = grid_size
        self.cell_size = cell_size
        self.width = grid_size[0] * cell_size + 400  # 右側に情報パネル
        self.height = grid_size[1] * cell_size + 100

        # Pygameウィンドウ設定
        self.screen = pygame.display.set_mode((self.width, self.height))
        pygame.display.set_caption("A*アルゴリズム 混雑回避経路探索システム")

        # フォント設定
        self.font = pygame.font.Font(None, 24)
        self.small_font = pygame.font.Font(None, 18)

        # A*経路探索システム
        self.pathfinder = AStarPathfinder(grid_size)
        self.setup_sensors()

        # 表示状態
        self.current_path = []
        self.start_pos = (0, 0)
        self.goal_pos = (grid_size[0] - 1, grid_size[1] - 1)
        self.debug_info = {}
        self.sensor_data = {}

        # アニメーション
        self.last_update = time.time()
        self.update_interval = 2.0  # 2秒ごとに更新

        # クリック処理
        self.setting_start = False
        self.setting_goal = False

    def setup_sensors(self):
        """センサーを初期配置"""
        sensors = {
            'A': (5, 5),
            'B': (15, 5),
            'C': (5, 15),
            'D': (15, 15)
        }

        for sensor_name, (x, y) in sensors.items():
            self.pathfinder.congestion_manager.add_sensor(x, y, sensor_name)

    def update_congestion_data(self):
        """混雑度データを更新"""
        self.sensor_data = simulate_sensor_data()
        for sensor_name, congestion in self.sensor_data.items():
            self.pathfinder.congestion_manager.update_sensor_data(sensor_name, congestion)

    def find_new_path(self):
        """新しい経路を探索"""
        self.current_path, self.debug_info = self.pathfinder.find_path(
            self.start_pos, self.goal_pos
        )

    def get_congestion_color(self, x: int, y: int) -> Tuple[int, int, int]:
        """混雑度に応じた色を取得"""
        congestion = self.pathfinder.congestion_manager.get_congestion_at(x, y)

        if congestion == 0:
            return COLORS['WHITE']
        elif congestion < 0.3:
            # 薄い黄色
            ratio = congestion / 0.3
            return (255, 255, int(255 * (1 - ratio * 0.5)))
        elif congestion < 0.7:
            # 黄色からオレンジ
            ratio = (congestion - 0.3) / 0.4
            return (255, int(255 * (1 - ratio * 0.4)), 0)
        else:
            # オレンジから赤
            ratio = (congestion - 0.7) / 0.3
            return (255, int(165 * (1 - ratio)), 0)

    def draw_grid(self):
        """グリッドと混雑度を描画"""
        for x in range(self.grid_width):
            for y in range(self.grid_height):
                rect = pygame.Rect(
                    x * self.cell_size,
                    y * self.cell_size,
                    self.cell_size,
                    self.cell_size
                )

                # 混雑度に応じた背景色
                color = self.get_congestion_color(x, y)
                pygame.draw.rect(self.screen, color, rect)
                pygame.draw.rect(self.screen, COLORS['GRAY'], rect, 1)

    def draw_sensors(self):
        """センサー位置を描画"""
        sensor_colors = {
            'A': COLORS['RED'],
            'B': COLORS['BLUE'],
            'C': COLORS['GREEN'],
            'D': COLORS['PURPLE']
        }

        for (x, y), sensor_name in self.pathfinder.congestion_manager.sensors.items():
            center = (
                x * self.cell_size + self.cell_size // 2,
                y * self.cell_size + self.cell_size // 2
            )
            pygame.draw.circle(self.screen, sensor_colors[sensor_name], center, 8)

            # センサー名を描画
            text = self.small_font.render(sensor_name, True, COLORS['WHITE'])
            text_rect = text.get_rect(center=center)
            self.screen.blit(text, text_rect)

    def draw_path(self):
        """経路を描画"""
        if len(self.current_path) < 2:
            return

        # 経路のライン
        for i in range(len(self.current_path) - 1):
            start_pos = (
                self.current_path[i][0] * self.cell_size + self.cell_size // 2,
                self.current_path[i][1] * self.cell_size + self.cell_size // 2
            )
            end_pos = (
                self.current_path[i + 1][0] * self.cell_size + self.cell_size // 2,
                self.current_path[i + 1][1] * self.cell_size + self.cell_size // 2
            )
            pygame.draw.line(self.screen, COLORS['CYAN'], start_pos, end_pos, 4)

        # 経路のポイント
        for i, (x, y) in enumerate(self.current_path):
            center = (
                x * self.cell_size + self.cell_size // 2,
                y * self.cell_size + self.cell_size // 2
            )
            if i == 0:  # スタート
                pygame.draw.circle(self.screen, COLORS['GREEN'], center, 10)
            elif i == len(self.current_path) - 1:  # ゴール
                pygame.draw.circle(self.screen, COLORS['RED'], center, 10)
            else:  # 経路ポイント
                pygame.draw.circle(self.screen, COLORS['CYAN'], center, 5)

    def draw_info_panel(self):
        """情報パネルを描画"""
        panel_x = self.grid_width * self.cell_size + 10
        y_offset = 10

        # タイトル
        title = self.font.render("A*アルゴリズム情報", True, COLORS['BLACK'])
        self.screen.blit(title, (panel_x, y_offset))
        y_offset += 40

        # センサーデータ
        sensor_title = self.font.render("センサーデータ:", True, COLORS['BLACK'])
        self.screen.blit(sensor_title, (panel_x, y_offset))
        y_offset += 30

        for sensor_name, congestion in self.sensor_data.items():
            congestion_percent = f"{congestion:.1%}"
            text = self.small_font.render(
                f"センサー{sensor_name}: {congestion_percent}",
                True, COLORS['BLACK']
            )
            self.screen.blit(text, (panel_x + 20, y_offset))
            y_offset += 25

        y_offset += 20

        # パス情報
        if self.debug_info:
            path_title = self.font.render("経路情報:", True, COLORS['BLACK'])
            self.screen.blit(path_title, (panel_x, y_offset))
            y_offset += 30

            info_items = [
                f"探索ノード数: {self.debug_info.get('nodes_explored', 0)}",
                f"経路コスト: {self.debug_info.get('path_cost', 0):.2f}",
                f"経路長: {len(self.current_path)}",
                f"最大オープンリスト: {self.debug_info.get('max_open_list_size', 0)}"
            ]

            for item in info_items:
                text = self.small_font.render(item, True, COLORS['BLACK'])
                self.screen.blit(text, (panel_x + 20, y_offset))
                y_offset += 25

        y_offset += 30

        # 操作説明
        instructions = [
            "操作方法:",
            "- Sキー: スタート地点設定",
            "- Gキー: ゴール地点設定",
            "- Rキー: 手動更新",
            "- Spaceキー: 一時停止/再開"
        ]

        for instruction in instructions:
            text = self.small_font.render(instruction, True, COLORS['BLACK'])
            self.screen.blit(text, (panel_x, y_offset))
            y_offset += 25

    def handle_click(self, pos: Tuple[int, int]):
        """マウスクリック処理"""
        grid_x = pos[0] // self.cell_size
        grid_y = pos[1] // self.cell_size

        if 0 <= grid_x < self.grid_width and 0 <= grid_y < self.grid_height:
            if self.setting_start:
                self.start_pos = (grid_x, grid_y)
                self.setting_start = False
                self.find_new_path()
            elif self.setting_goal:
                self.goal_pos = (grid_x, grid_y)
                self.setting_goal = False
                self.find_new_path()

    def run(self):
        """メインループ"""
        clock = pygame.time.Clock()
        running = True
        paused = False

        # 初期データ更新と経路探索
        self.update_congestion_data()
        self.find_new_path()

        while running:
            current_time = time.time()

            # イベント処理
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_s:
                        self.setting_start = True
                        self.setting_goal = False
                    elif event.key == pygame.K_g:
                        self.setting_goal = True
                        self.setting_start = False
                    elif event.key == pygame.K_r:
                        self.update_congestion_data()
                        self.find_new_path()
                    elif event.key == pygame.K_SPACE:
                        paused = not paused

                elif event.type == pygame.MOUSEBUTTONDOWN:
                    if event.button == 1:  # 左クリック
                        self.handle_click(event.pos)

            # 定期的な更新
            if not paused and current_time - self.last_update >= self.update_interval:
                self.update_congestion_data()
                self.find_new_path()
                self.last_update = current_time

            # 描画
            self.screen.fill(COLORS['WHITE'])
            self.draw_grid()
            self.draw_sensors()
            self.draw_path()
            self.draw_info_panel()

            # 設定モード表示
            if self.setting_start:
                text = self.font.render("スタート地点をクリック", True, COLORS['RED'])
                self.screen.blit(text, (10, self.height - 30))
            elif self.setting_goal:
                text = self.font.render("ゴール地点をクリック", True, COLORS['RED'])
                self.screen.blit(text, (10, self.height - 30))

            pygame.display.flip()
            clock.tick(60)

        pygame.quit()


if __name__ == "__main__":
    # 可視化実行
    visualizer = CongestionVisualizer((20, 20))
    visualizer.run()