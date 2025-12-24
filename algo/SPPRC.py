import heapq
import math
import sys
from typing import List, Optional, Any, Tuple
from algo.route import Route  # 假设 Route 类在 algo.route 模块中


class Label:
    """
    标签类
    """

    def __init__(self, city, index_prev_label, cost,
                 t_time, demand, dominated,
                 vertex_visited):
        self.city = city # 标签所对应path的最后一个节点
        self.index_prev_label = index_prev_label  # 回溯路径，表示这个标签是从哪一个标签扩展来的
        self.cost = cost # 表示标签路径的成本
        self.t_time = t_time # 表示该标签所需要的时间
        self.demand = demand # 表示标签经过节点的总需求量
        self.dominated = dominated # 表示是否被占优
        self.vertex_visited = vertex_visited  # bool列表，表示这个标签是否访问了某个节点
        self.id = id(self)  # 用于在堆比较中打破平局 (Tie-breaking)

    def __lt__(self, other):
        """
        定义小于运算符，用于 heapq 的排序。
        """
        # 先比较cost
        if self.cost - other.cost < -1e-7:
            return True
        elif self.cost - other.cost > 1e-7:
            return False
        else:
            # 如果这两个标签的最后一个节点一致
            if self.city == other.city:
                # Time
                if self.t_time - other.t_time < -1e-7:
                    return True
                elif self.t_time - other.t_time > 1e-7:
                    return False
                # Demand
                elif self.demand - other.demand < -1e-7:
                    return True
                elif self.demand - other.demand > 1e-7:
                    return False
                else:
                    # --- 已访问节点的比较 (Visited vertices comparison) ---
                    # 对于 Python 的堆 (heap) 排序，我们需要通过 __lt__ 保持这种逻辑一致性。
                    # 即：当 self.visited[k] == True 且 other.visited[k] == False 时，
                    # self < other 应该成立 (返回 True)。

                    for k in range(len(self.vertex_visited)):
                        if self.vertex_visited[k] != other.vertex_visited[k]:
                            # 只要发现状态不同：
                            # 如果 self 是 True (说明 other 是 False)，我们需要返回 True (表示 self < other)。
                            # 如果 self 是 False (说明 other 是 True)，我们需要返回 False (表示 self > other)。
                            # 这正好对应布尔值本身：True 对应逻辑上的"小"(排前面)，所以直接返回 self 的状态即可。
                            return self.vertex_visited[k]

                    return False  # 如果所有属性完全相同，则认为两者相等 (不小于)
            elif self.city > other.city:  # Java: return 1 => A > B
                return False
            else:
                return True


class SPPRC:
    """
    带资源约束的最短路径问题 (SPPRC)
    使用标号设定算法 (Label Setting Algorithm) 来求解定价子问题
    """

    def __init__(self):
        self.user_param = None
        self.labels = []

    def shortest_path(self, user_param_arg: Any, routes: List[Any], nb_route: int):
        self.user_param = user_param_arg

        # 未处理的标签列表 (U) -> 使用最小堆 (Min-Heap) 实现
        # 存储元组：(Label对象, 索引) - 排序依赖于 Label 类中的 __lt__ 方法
        U = []

        # 已处理的标签列表 (P) -> 最优路径的候选集合 (通常是到达终点的标签)
        P = []

        # 标签列表
        self.labels = []

        # 初始已访问列表 (Depot 0 被标记为已访问)
        cust = [False] * (self.user_param.nbclients + 2)
        cust[0] = True

        # 在车场 (节点 0) 创建第一个标签
        # 参数: city=0, prev=-1, cost=0, time=0, demand=0, dominated=False, visited=cust
        first_label = Label(0, -1, 0.0, 0.0, 0.0, False, cust)
        self.labels.append(first_label)

        # 将索引 0 添加到堆中
        # 我们在堆中存储 (Label对象, 索引) 元组。
        # 主要是利用 Label 对象的 __lt__ 方法进行排序，同时保留索引以便在 self.labels 中查找。
        heapq.heappush(U, (first_label, 0))

        # city2labels: 映射 城市索引 -> 标签索引列表
        # 用于快速查找特定城市下的所有标签，以进行支配性检查
        city_2_labels = [[] for _ in range(self.user_param.nbclients + 2)]

        # checkDom: 记录每个城市在 city_2_labels 中需要开始检查支配性的起始索引
        # (即上次检查之后新加入的标签位置)
        check_dom = [0] * (self.user_param.nbclients + 2)

        city_2_labels[0].append(0)
        # 找的最多的标签数量
        nb_sol = 0
        max_sol = 2 * nb_route

        # --- 主循环 (Main Loop) ---
        while len(U) > 0 and nb_sol < max_sol:
            # 取出最佳标签 (Poll best label)
            current_label_obj, current_idx = heapq.heappop(U)
            current = self.labels[current_idx]

            # 懒惰删除处理 (Lazy Removal Handling):
            # 如果标签在加入堆之后被标记为被支配 (dominated)，则跳过它
            if current.dominated:
                continue

            # --- 支配性检查 (Dominance Check) ---
            # 将当前标签与同一城市下的所有其他标签进行比较
            # 逻辑：我们主要检查 "自上次访问该城市以来新添加的标签" 与 "所有现有标签" 之间的支配关系。
            # 这涵盖了新旧标签之间的相互检查。

            cleaning = []  # 待从 city_2_labels 中移除的标签索引列表

            c_city = current.city
            existing_indices = city_2_labels[c_city]
            start_check_index = check_dom[c_city]

            # 遍历检查支配关系
            for i in range(start_check_index, len(existing_indices)):
                for j in range(i):
                    l1_idx = existing_indices[i]
                    l2_idx = existing_indices[j]
                    la1 = self.labels[l1_idx]
                    la2 = self.labels[l2_idx]

                    if not (la1.dominated or la2.dominated):
                        # 检查 la1 是否支配 la2
                        # 规则：Cost1 <= Cost2 且 Time1 <= Time2 且 Demand1 <= Demand2
                        # 且 Visited1 是 Visited2 的子集 (即 Visited1 访问过的点更少或相同，潜力更大)

                        # 1. 检查子集关系 (Path Dom):
                        # 如果 la1 访问了某点 k，而 la2 没访问，则 la1 不可能支配 la2。
                        # (这意味着 la1 的限制比 la2 多，未来能去的点更少)

                        # 检查 la1 支配 la2
                        dom_1_over_2 = True
                        for k in range(1, self.user_param.nbclients + 2):
                            if la1.vertex_visited[k] and not la2.vertex_visited[k]:
                                dom_1_over_2 = False
                                break

                        if (dom_1_over_2 and
                                la1.cost <= la2.cost and
                                la1.t_time <= la2.t_time and
                                la1.demand <= la2.demand):

                            la2.dominated = True
                            # 在 Python 堆中无法直接移除，只能标记。
                            cleaning.append(l2_idx)
                            # 逻辑中断：la2 已经废了，不需要再拿 la2 去和其他人比了
                            # (此处逻辑通常意味着 la2 被淘汰，但在双重循环中 la1 还可以继续去支配别人)

                        # 检查 la2 支配 la1
                        else:  # 通常只有当 1 没有支配 2 时才检查反向
                            dom_2_over_1 = True
                            for k in range(1, self.user_param.nbclients + 2):
                                if la2.vertex_visited[k] and not la1.vertex_visited[k]:
                                    dom_2_over_1 = False
                                    break

                            if (dom_2_over_1 and
                                    la2.cost <= la1.cost and
                                    la2.t_time <= la1.t_time and
                                    la2.demand <= la1.demand):
                                la1.dominated = True
                                cleaning.append(l1_idx)
                                # 如果外层循环的 la1 被支配了，就没必要继续内层循环拿它去比别人了
                                break

            # 从 city_2_labels 列表中移除被支配的标签
            # 使用列表推导式进行安全移除
            if cleaning:
                clean_set = set(cleaning) # 转换为集合以实现 O(1) 查找
                city_2_labels[c_city] = [idx for idx in city_2_labels[c_city] if idx not in clean_set]

            # 更新 check_dom 索引
            # 标记该城市下所有当前标签都已经过检查
            check_dom[c_city] = len(city_2_labels[c_city])

            # --- 扩展标签 (Expand Label) ---
            if not current.dominated:
                # 情况 1: 到达车场 (终点节点)
                if current.city == self.user_param.nbclients + 1:
                    if current.cost < -1e-7:  # 发现了负的 Reduced Cost (降低费用的潜力)
                        P.append(current_idx)
                        # 重新统计 P 中未被支配的有效解数量
                        nb_sol = sum(1 for idx in P if not self.labels[idx].dominated)

                # 情况 2: 扩展路径 (延伸到下一个节点)
                else:
                    for i in range(self.user_param.nbclients + 2):
                        # 不要回到已访问的节点 (除非是去往终点?)
                        # 且不允许走被禁止的边 (距离为 verybig 的边)
                        if (not current.vertex_visited[i]) and (
                                self.user_param.dist[current.city][i] < self.user_param.verybig - 1e-6):

                            # 资源传播计算 (Resource Propagation)
                            # 时间资源
                            tt = current.t_time + self.user_param.ttime[current.city][i] + self.user_param.s[current.city]
                            if tt < self.user_param.a[i]:  # 如果到达太早，需要等待直到时间窗开启
                                tt = self.user_param.a[i]

                            # 需求/载重资源
                            d = current.demand + self.user_param.d[i]

                            # 检查可行性 (时间窗 + 容量)
                            if tt <= self.user_param.b[i] and d <= self.user_param.capacity:

                                # 准备新的已访问数组
                                new_cust = list(current.vertex_visited)  # 复制副本
                                new_cust[i] = True

                                # --- Feillet 2004 优化 (前瞻/Lookahead) ---
                                # 检查剩余的未访问节点在未来是否还可能到达。
                                # 如果基于当前资源已经无法到达某节点 j，则直接将 j 标记为 "已访问"。
                                # 这是一种强大的剪枝策略，能增加标签被支配的概率。
                                for j in range(1, self.user_param.nbclients + 1):
                                    if not new_cust[j]:
                                        tt2 = tt + self.user_param.ttime[i][j] + self.user_param.s[i]
                                        d2 = d + self.user_param.d[j]
                                        if tt2 > self.user_param.b[j] or d2 > self.user_param.capacity:
                                            new_cust[j] = True  # 未来无法访问该客户，现在就标记为已访问

                                # 创建新标签
                                idx = len(self.labels)
                                # 注意：这里累加的是 Reduced Cost (cost[i][j])
                                new_cost = current.cost + self.user_param.cost[current.city][i]
                                new_label = Label(i, current_idx, new_cost, tt, d, False, new_cust)

                                self.labels.append(new_label)

                                # 添加到堆 (U)
                                # Java 逻辑会检查是否添加成功 (唯一性)。
                                # Python 堆允许重复。如果有完全相同的状态，支配检查通常会删掉其中一个。
                                heapq.heappush(U, (new_label, idx))

                                # 添加到城市映射表
                                city_2_labels[i].append(idx)

        # --- 过滤与路径重构 (Filtering & Path Reconstruction) ---
        # P 包含了所有到达终点且 Reduced Cost 为负的标签索引。
        # 我们需要按成本排序 (负得最多的排前面)，以选择最好的列加入主问题。

        # 过滤掉被支配的标签
        valid_sol_indices = [idx for idx in P if not self.labels[idx].dominated]

        # 按成本排序 (升序，因为我们要找最负的数值)
        valid_sol_indices.sort(key=lambda idx: self.labels[idx].cost)

        count = 0
        for idx in valid_sol_indices:
            if count >= nb_route:
                break

            s = self.labels[idx]

            # 额外的检查 只保留显著为负的路径
            if s.cost < -1e-4:
                new_route = Route()
                new_route.cost = s.cost

                # 回溯以重构路径 (Backtrack)
                # 先倒着构建路径，最后再翻转 (Switch/Reverse)

                # 当前节点 (终点 Sink)
                curr_l = s
                # 先添加终点
                new_route.add_city(curr_l.city)

                path_idx = curr_l.index_prev_label
                while path_idx >= 0:
                    prev_l = self.labels[path_idx]
                    new_route.add_city(prev_l.city)
                    path_idx = prev_l.index_prev_label

                # 翻转路径，使其顺序变为 Depot -> Client -> ... -> Depot
                new_route.switch_path()

                routes.append(new_route)
                count += 1