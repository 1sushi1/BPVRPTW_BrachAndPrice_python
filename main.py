import os
import sys
import time  # 1. 引入 time 模块


from algo.branch_and_bound import BranchAndBound
from algo.params_vrp import ParamsVRP





def main():
    # 2. 记录开始时间
    start_time = time.time()

    try:
        # --- 原有逻辑开始 ---
        # 1. 初始化算法对象
        bp = BranchAndBound()
        instance = ParamsVRP()

        # 2. 读取数据
        input_file = "dataset/C102.TXT"
        if not os.path.exists(input_file):
            print(f"错误: 找不到文件 '{input_file}'")
            print("请在当前目录下创建 'dataset' 文件夹并将 Solomon 格式的数据文件 (如 C101.TXT) 放入其中。")
            return

        print(f"正在读取数据文件: {input_file} ...")
        instance.init_params(input_file)

        print(f"成功读取参数: {instance.nbclients} 个客户, 车辆容量 {instance.capacity}")

        # 3. 准备路径列表
        init_routes = []
        best_routes = []

        # 4. 启动分支定界 (Branch and Bound)
        print("\n=== 开始 Branch and Price 算法 ===")
        bp.bb_node(instance, init_routes, None, best_routes, 0)

        # 5. 输出结果
        opt_cost = 0.0
        print("\n" + "=" * 40)
        print("最终解决方案 (Solution) >>>")

        if not best_routes:
            print("未找到可行解 (No feasible solution found).")
        else:
            for i, best_route in enumerate(best_routes):
                path = best_route.path
                cost = best_route.cost
                print(f"Vehicle {i + 1}: {path} (Cost: {cost:.2f})")
                opt_cost += cost

            print("-" * 40)
            print(f"Best Total Cost = {opt_cost:.2f}")
            print("=" * 40)
        # --- 原有逻辑结束 ---

        # 3. 记录结束时间并计算耗时
        end_time = time.time()
        elapsed_time = end_time - start_time

        # 打印时间 (保留4位小数)
        print(f"\n程序总运行时间: {elapsed_time:.4f} 秒")

        # 如果时间很长，可以额外显示分钟数 (可选)
        if elapsed_time > 60:
            print(f"(约 {elapsed_time / 60:.2f} 分钟)")

    except Exception as e:
        print(f"\n程序运行中发生异常: {e}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()