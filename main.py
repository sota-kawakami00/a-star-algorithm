"""
A*アルゴリズム混雑回避経路探索システム
メインエントリーポイント
"""

import sys
import argparse
from visualization import CongestionVisualizer
from realtime_guidance import GuidanceDemo
from astar_algorithm import AStarPathfinder, simulate_sensor_data


def run_basic_test():
    """基本的なA*アルゴリズムテスト"""
    print("=== A*アルゴリズム基本テスト ===")

    # パスファインダー作成
    pathfinder = AStarPathfinder((20, 20))

    # センサーを配置
    pathfinder.congestion_manager.add_sensor(5, 5, 'A')
    pathfinder.congestion_manager.add_sensor(15, 5, 'B')
    pathfinder.congestion_manager.add_sensor(5, 15, 'C')
    pathfinder.congestion_manager.add_sensor(15, 15, 'D')

    # センサーデータをシミュレート
    sensor_data = simulate_sensor_data()
    print(f"シミュレートされたセンサーデータ:")
    for sensor_name, congestion in sensor_data.items():
        pathfinder.congestion_manager.update_sensor_data(sensor_name, congestion)
        print(f"  センサー{sensor_name}: {congestion:.1%}")

    # 経路探索
    start = (0, 0)
    goal = (19, 19)
    print(f"\n経路探索: {start} → {goal}")

    path, debug_info = pathfinder.find_path(start, goal)

    if path:
        print(f"✅ 経路発見:")
        print(f"  経路長: {len(path)} ステップ")
        print(f"  探索ノード数: {debug_info['nodes_explored']}")
        print(f"  経路コスト: {debug_info['path_cost']:.2f}")
        print(f"  最大オープンリスト: {debug_info['max_open_list_size']}")

        print(f"\n経路詳細:")
        for i, (x, y) in enumerate(path[:10]):  # 最初の10ステップのみ表示
            congestion = pathfinder.congestion_manager.get_congestion_at(x, y)
            print(f"  {i+1:2d}. ({x:2d}, {y:2d}) - 混雑度: {congestion:.1%}")

        if len(path) > 10:
            print(f"  ... (残り {len(path)-10} ステップ)")

    else:
        print("❌ 経路が見つかりませんでした")

    print("\n" + "="*50)


def run_visualization():
    """視覚化システムを実行"""
    print("=== 視覚化システム起動 ===")
    print("操作方法:")
    print("- Sキー: スタート地点設定")
    print("- Gキー: ゴール地点設定")
    print("- Rキー: 手動更新")
    print("- Spaceキー: 一時停止/再開")
    print("- ESC: 終了")
    print("\nウィンドウを閉じるか、ESCキーで終了してください。")
    print("="*50)

    try:
        visualizer = CongestionVisualizer((20, 20))
        visualizer.run()
    except ImportError as e:
        print(f"❌ Pygameが見つかりません: {e}")
        print("次のコマンドでインストールしてください:")
        print("pip install pygame")
    except Exception as e:
        print(f"❌ 視覚化システムエラー: {e}")


def run_guidance_demo():
    """リアルタイム誘導デモを実行"""
    print("=== リアルタイム誘導デモ ===")
    print("30ステップの自動シミュレーションを実行します。")
    print("Ctrl+Cで中断できます。")
    print("="*50)

    try:
        demo = GuidanceDemo()
        demo.run_demo()
    except KeyboardInterrupt:
        print("\n⏸️  ユーザーによりデモが中断されました。")
    except Exception as e:
        print(f"❌ 誘導システムエラー: {e}")


def main():
    """メイン関数"""
    parser = argparse.ArgumentParser(
        description="A*アルゴリズム混雑回避経路探索システム",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
使用例:
  python main.py --test          # 基本テスト実行
  python main.py --visual        # 視覚化システム起動
  python main.py --demo          # リアルタイム誘導デモ
  python main.py --all           # 全機能を順次実行
        """
    )

    parser.add_argument('--test', action='store_true',
                       help='基本的なA*アルゴリズムテストを実行')
    parser.add_argument('--visual', action='store_true',
                       help='視覚化システムを起動')
    parser.add_argument('--demo', action='store_true',
                       help='リアルタイム誘導デモを実行')
    parser.add_argument('--all', action='store_true',
                       help='全機能を順次実行')

    args = parser.parse_args()

    # 引数が何も指定されていない場合はヘルプを表示
    if not any(vars(args).values()):
        print("🚀 A*アルゴリズム混雑回避経路探索システムへようこそ！\n")

        print("実行したい機能を選択してください:")
        print("1. 基本テスト")
        print("2. 視覚化システム")
        print("3. リアルタイム誘導デモ")
        print("4. すべて実行")
        print("5. 終了")

        while True:
            try:
                choice = input("\n選択 (1-5): ").strip()

                if choice == '1':
                    run_basic_test()
                    break
                elif choice == '2':
                    run_visualization()
                    break
                elif choice == '3':
                    run_guidance_demo()
                    break
                elif choice == '4':
                    run_basic_test()
                    input("\nEnterキーで次に進む...")
                    run_guidance_demo()
                    input("\nEnterキーで視覚化システムを起動...")
                    run_visualization()
                    break
                elif choice == '5':
                    print("システムを終了します。")
                    return
                else:
                    print("無効な選択です。1-5の数字を入力してください。")

            except KeyboardInterrupt:
                print("\n\nシステムを終了します。")
                return
            except EOFError:
                print("\n\nシステムを終了します。")
                return

    # コマンドライン引数での実行
    if args.test or args.all:
        run_basic_test()

    if args.demo or args.all:
        if args.all:
            input("\nEnterキーでリアルタイム誘導デモを開始...")
        run_guidance_demo()

    if args.visual or args.all:
        if args.all:
            input("\nEnterキーで視覚化システムを起動...")
        run_visualization()


if __name__ == "__main__":
    main()