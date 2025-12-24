import sys
import copy
import math
from typing import List, Optional, Any
from algo.columngen import ColumnGen

# 假设 Route 类保存在 route.py 中，或者在同一文件中定义
from algo.route import Route


class TreeBB:
    """
    分支定界搜索树的节点 (Node)
    保存了当前节点的分支状态、父子关系以及计算出的下界。
    """

    # --- 树结构关系 ---
    father: Optional['TreeBB'] = None # 父节点指针：指向生成当前节点的上一级节点，用于回溯 (Backtracking) 和获取祖先节点的约束。


    son0: Optional['TreeBB'] = None # 左子节点指针：通常指向代表 "禁止边 (value=0)" 的分支。

    branch_from: int = -1 # 分支边的起点城市 ID (Origin City)


    branch_to: int = -1 # 分支边的终点城市 ID (Destination City)

    # 分支的具体决策值：
    # 0 (branch_value < 1): 代表 Forbid，即禁止走这条边 (from -> to)。
    # 1 (branch_value >= 1): 代表 Impose，即强制走这条边 (from -> to)。
    branch_value: int = -1

    # 当前节点的局部下界 (Local Lower Bound)。
    # 通常是通过列生成 (Column Generation) 求解线性松弛得到的成本。
    # 如果这个值 > 全局上界 (Upper Bound)，则该节点会被剪枝 (Prune)。
    lowest_value: float = 0.0

    # 标记位：用于辅助计算全局下界。
    # 如果为 True，通常表示该节点及其上层/左侧的节点都已处理完毕，
    # 我们可以安全地根据它的兄弟节点来更新全局下界。
    toplevel: bool = False




class BranchAndBound:
    def __init__(self):
        self.lowerbound: float = -1e10
        self.upperbound: float = 1e10

    def edges_based_on_branching(self, user_param: Any, branching: TreeBB, recur: bool):
        """
        根据分支决策修改距离矩阵。
        """
        if branching.father is not None:  # stop before root node
            if branching.branch_value == 0:
                # 禁止这条边 (forbid this edge)
                user_param.dist[branching.branch_from][branching.branch_to] = user_param.verybig
            else:
                # 强制这条边 (impose this edge)
                # 1. 禁止从 branch_from 出发的其他所有边 (除了去 branch_to)
                if branching.branch_from != 0:
                    for i in range(user_param.nbclients + 2):
                        if i != branching.branch_to:
                            user_param.dist[branching.branch_from][i] = user_param.verybig

                # 2. 禁止到达 branch_to 的其他所有边 (除了来自 branch_from)
                if branching.branch_to != user_param.nbclients + 1:
                    for i in range(user_param.nbclients + 2):
                        if i != branching.branch_from:
                            user_param.dist[i][branching.branch_to] = user_param.verybig

                # 3. 禁止反向边
                user_param.dist[branching.branch_to][branching.branch_from] = user_param.verybig

            if recur:
                self.edges_based_on_branching(user_param, branching.father, True)

    def bb_node(self, user_param: Any, routes: List['Route'],
                branching: Optional[TreeBB], best_routes: List['Route'], depth: int) -> bool:
        """
        分支定界主逻辑
        """
        try:
            # 1. 间隙检查 (Gap Check)
            if self.upperbound > 0 and (self.upperbound - self.lowerbound) / self.upperbound < user_param.gap:
                return True

            # 2. 初始化根节点
            if branching is None:
                new_node = TreeBB()
                new_node.father = None
                new_node.toplevel = True
                new_node.branch_from = -1
                new_node.branch_to = -1
                new_node.branch_value = -1
                new_node.son0 = None
                branching = new_node

            # 3. 显示信息
            if branching.branch_value != -1:
                status = "forbid" if branching.branch_value < 1 else "set"
                print(f"\nEdge from {branching.branch_from} to {branching.branch_to}: {status}")

            # 简单打印内存/进度
            print(f"Java Memory=> (Simulated) Depth: {depth} | Processing Routes: {len(routes)}")

            # 4. 列生成计算 (Column Generation)

            cg = ColumnGen()

            # 传入 routes 列表，CG 内部会调用 route.get_cost(), route.get_path() 等
            cg_obj = cg.compute_col_gen(user_param, routes)

            # 5. 松弛解可行性检查
            if cg_obj > 2 * user_param.maxlength or cg_obj < -1e-6:
                gap_val = (self.upperbound - self.lowerbound) / self.upperbound if self.upperbound != 0 else 0
                print(
                    f"RELAX INFEASIBLE | Lower bound: {self.lowerbound:.2f} | Upper bound: {self.upperbound:.2f} | Gap: {gap_val:.4f} | BB Depth: {depth} | {len(routes)} routes")
                return True

            branching.lowest_value = cg_obj

            # 6. 更新全局 Lower Bound
            if branching.father and branching.father.son0 and branching.father.toplevel:
                self.lowerbound = min(branching.lowest_value, branching.father.son0.lowest_value)
                branching.toplevel = True
            elif branching.father is None:
                self.lowerbound = cg_obj

            # 7. 剪枝 (Pruning)
            if branching.lowest_value > self.upperbound:
                gap_val = (self.upperbound - self.lowerbound) / self.upperbound if self.upperbound != 0 else 0
                print(
                    f"CUT | Lower bound: {self.lowerbound:.2f} | Upper bound: {self.upperbound:.2f} | Gap: {gap_val:.4f} | BB Depth: {depth} | Local CG cost: {cg_obj:.2f}")
                return True

            # 8. 整数可行性检查
            feasible = True
            best_edge1 = -1
            best_edge2 = -1
            best_obj = -1.0
            best_val = 0

            # 重置边流量矩阵
            for i in range(user_param.nbclients + 2):
                for j in range(user_param.nbclients + 2):
                    user_param.edges[i][j] = 0.0

            # 将路径变量转换为边变量
            for r in routes:
                # 使用 Route 类的新方法 get_q()
                if r.q > 1e-6:
                    # 使用 Route 类的新方法 get_path()
                    path = r.path
                    prev_city = 0
                    for k in range(1, len(path)):
                        city = path[k]
                        user_param.edges[prev_city][city] += r.q
                        prev_city = city

            # 寻找分数边 (Fractional Edge)
            for i in range(user_param.nbclients + 2):
                for j in range(user_param.nbclients + 2):
                    coef = user_param.edges[i][j]
                    if 1e-6 < coef < 0.9999999999 or coef > 1.0000000001:
                        feasible = False
                        change = min(coef, abs(1.0 - coef))
                        # 注意：原 Java 代码这里似乎根据 routes.get(i).getcost() 乘 change
                        # 但 i 在这里是边的索引，不是 route 的索引。
                        # 如果原逻辑是 "Change * Cost of the route that uses this edge"，这里很难直接映射。
                        # 这里我们只根据系数的分数程度来选择分支变量 (Most fractional)。
                        if change > best_obj:
                            best_edge1 = i
                            best_edge2 = j
                            best_obj = change
                            best_val = 0 if abs(1.0 - coef) > coef else 1

            gap_val = (self.upperbound - self.lowerbound) / self.upperbound if self.upperbound != 0 else 0

            if feasible:
                if branching.lowest_value < self.upperbound:
                    # 发现新最优解
                    self.upperbound = branching.lowest_value
                    best_routes.clear()
                    for r in routes:
                        if r.q > 1e-6:
                            # === 使用 Route 类创建新对象 ===
                            # 必须手动导入 Route 类
                            from algo.route import Route  # 这里假设路径
                            optim = Route()
                            optim.cost = r.cost  # 使用 set_cost / get_cost
                            # path 是 public list，可以直接赋值副本
                            optim.path = list(r.path)
                            optim.q = r.q  # 使用 set_q / get_q
                            best_routes.append(optim)

                    print(
                        f"OPT | Lower bound: {self.lowerbound:.2f} | Upper bound: {self.upperbound:.2f} | Gap: {gap_val:.4f} | BB Depth: {depth} | Local CG cost: {cg_obj:.2f}")
                    sys.stdout.flush()
                else:
                    print(
                        f"FEAS | Lower bound: {self.lowerbound:.2f} | Upper bound: {self.upperbound:.2f} | Gap: {gap_val:.4f} | BB Depth: {depth} | Local CG cost: {cg_obj:.2f}")
                return True
            else:
                print(
                    f"INTEG INFEAS | Lower bound: {self.lowerbound:.2f} | Upper bound: {self.upperbound:.2f} | Gap: {gap_val:.4f} | BB Depth: {depth} | Local CG cost: {cg_obj:.2f}")
                sys.stdout.flush()

                # === 分支策略 (Branching) ===

                # --- 分支 1: Forbid Edge (bestVal) ---
                new_node1 = TreeBB()
                new_node1.father = branching
                new_node1.branch_from = best_edge1
                new_node1.branch_to = best_edge2
                new_node1.branch_value = best_val
                new_node1.lowest_value = -1e10
                new_node1.son0 = None

                self.edges_based_on_branching(user_param, new_node1, False)

                node_routes1 = []
                for r in routes:
                    path = r.path
                    accept = True
                    if len(path) > 3:
                        prev_city = 0
                        for k in range(1, len(path)):
                            city = path[k]
                            # 如果当前分支是禁止该边，且路径包含该边，则移除
                            # 这里假设 bestVal 逻辑：如果是禁止分支，则过滤
                            if new_node1.branch_value == 0:
                                if prev_city == best_edge1 and city == best_edge2:
                                    accept = False
                            prev_city = city
                    if accept:
                        node_routes1.append(r)

                ok = self.bb_node(user_param, node_routes1, new_node1, best_routes, depth + 1)
                del node_routes1  # 释放内存

                if not ok:
                    return False

                branching.son0 = new_node1

                # --- 分支 2: Set Edge (1 - bestVal) ---
                new_node2 = TreeBB()
                new_node2.father = branching
                new_node2.branch_from = best_edge1
                new_node2.branch_to = best_edge2
                new_node2.branch_value = 1 - best_val
                new_node2.lowest_value = -1e10
                new_node2.son0 = None

                # 重置距离矩阵
                if hasattr(user_param, 'dist_base'):
                    user_param.dist = copy.deepcopy(user_param.dist_base)

                self.edges_based_on_branching(user_param, new_node2, True)

                node_routes2 = []
                for r in routes:
                    path = r.path
                    accept = True
                    if len(path) > 3:
                        prev_city = 0
                        for k in range(1, len(path)):
                            city = path[k]
                            # 检查路径是否使用了被标记为 verybig 的边
                            if user_param.dist[prev_city][city] >= user_param.verybig - 1e-6:
                                accept = False
                            prev_city = city
                    if accept:
                        node_routes2.append(r)

                ok = self.bb_node(user_param, node_routes2, new_node2, best_routes, depth + 1)
                del node_routes2

                branching.lowest_value = min(new_node1.lowest_value, new_node2.lowest_value)
                return ok

        except Exception as e:
            print(f"Error: {e}")
            import traceback
            traceback.print_exc()
            return False