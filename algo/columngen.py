import sys

import gurobipy as gp
from gurobipy import GRB
from algo.SPPRC import SPPRC  # 延迟导入

from algo.route import Route


class ColumnGen:
    """
    Column Generation for VRP (Branch and Price) using Gurobi
    """

    def compute_col_gen(self, user_param, routes) -> float:
        """
        构建并求解限制主问题 (RMP)，通过列生成添加新路径。
        """
        try:
            # ---------------------------------------------------------
            # 1. 初始化 Gurobi 模型 (Restricted Master Problem)
            # ---------------------------------------------------------
            # 创建环境并禁止输出 (LogToConsole=0)
            env = gp.Env(empty=True)
            env.setParam("LogToConsole", 0)
            env.start()

            model = gp.Model("VRP_Column_Generation", env=env)

            # 设置为原初单纯形法 (Primal Simplex) - Method=0
            model.setParam("Method", 0)

            # 设置为最小化问题
            # (Gurobi 默认就是 Min，但显式声明更好)
            model.ModelSense = GRB.MINIMIZE

            # ---------------------------------------------------------
            # 2. 定义约束 (Constraints)
            # ---------------------------------------------------------
            # 含义：每个客户至少被访问一次 (sum(y_p) >= 1)
            # 我们先创建线性约束，右端项为 1.0，符号为 >= (GRB.GREATER_EQUAL)
            # 注意：初始时 LHS 为空，稍后通过 Column 添加变量

            constrs = []
            for i in range(user_param.nbclients):
                # addConstr(lhs, sense, rhs, name)
                # 初始 lhs 为 0
                # 显式创建一个空的线性表达式对象作为左端项
                # --- 推荐写法 (Pythonic Style) ---
                # 含义：创建一个初始为空的约束 (0 >= 1)，稍后我们会通过 Column 把变量填进去
                ct = model.addConstr(gp.LinExpr(0.0)>= 1.0, name=f"client_{i + 1}")
                constrs.append(ct)

            # ---------------------------------------------------------
            # 3. 初始化变量 (Variables / Columns)
            # ---------------------------------------------------------
            # 变量列表 (用于最后获取解)
            y_vars = []

            # 如果初始路径不足以覆盖所有客户，添加简单的往返路径 (Depot -> Client -> Depot)
            if len(routes) < user_param.nbclients:
                for i in range(user_param.nbclients):
                    # 简化逻辑：如果没有覆盖就全加
                    dist_cost = (user_param.dist[0][i + 1] +
                                 user_param.dist[i + 1][user_param.nbclients + 1])

                    new_route = Route()
                    new_route.add_city(0)  # Start Depot
                    new_route.add_city(i + 1)  # Client
                    new_route.add_city(user_param.nbclients + 1)  # End Depot
                    new_route.cost = dist_cost
                    routes.append(new_route)

            # 将现有的 routes 添加到模型中
            for r_idx, r in enumerate(routes):
                path = r.path

                # 重新计算成本
                cost = 0.0
                prev_city = 0
                if len(path) > 1:
                    for k in range(1, len(path)):
                        city = path[k]
                        cost += user_param.dist[prev_city][city]
                        prev_city = city
                r.cost = cost

                # --- 创建 Gurobi Column 对象 ---
                # Gurobi 的 Column 用于指定新变量在哪些约束中系数不为 0
                col = gp.Column()

                # 找出路径覆盖了哪些客户
                # path[1] 到 path[-2] 是客户
                for k in range(1, len(path) - 1):
                    client_id = path[k]
                    # client_id 1 对应 constrs[0]
                    # 向 Column 添加项：系数 1.0，对应约束 constrs[client_id - 1]
                    col.addTerms(1.0, constrs[client_id - 1])

                # 添加变量: addVar(lb, ub, obj, vtype, name, column)
                # 注意 column 参数放最后
                var = model.addVar(lb=0.0, ub=GRB.INFINITY, obj=cost, vtype=GRB.CONTINUOUS,
                                   name=f"y_{r_idx}", column=col)
                y_vars.append(var)

            # ---------------------------------------------------------
            # 4. 列生成循环 (Column Generation Loop)
            # ---------------------------------------------------------
            oncemore = True
            prev_obj = []
            iter_count = -1

            while oncemore:
                oncemore = False
                iter_count += 1

                # --- 求解 RMP ---
                model.optimize()

                # 检查求解状态
                if model.Status == GRB.INFEASIBLE:
                    print("CG: relaxation infeasible!")
                    return 1e10

                # 获取当前目标值
                current_obj_val = model.ObjVal
                prev_obj.append(current_obj_val)

                # --- 获取对偶值 (Dual Values / Pi) ---
                # 在 Gurobi 中，线性约束的对偶值存储在 Pi 属性中
                # pi_values 列表对应 constrs 列表
                pi_values = [c.Pi for c in constrs]

                # --- 更新子问题 (SPPRC) 的边权重 (Reduced Costs) ---
                # Reduced Cost C_ij = Dist_ij - Dual_i
                # 注意：Dual_i 对应客户 i 的约束。
                # Java 逻辑：cost[i][j] = dist[i][j] - pi[i-1]
                # 这意味着离开客户节点 i 时，边权减少 pi[i]

                for i in range(1, user_param.nbclients + 1):
                    dual_val = pi_values[i - 1]
                    for j in range(user_param.nbclients + 2):
                        user_param.cost[i][j] = user_param.dist[i][j] - dual_val

                # --- 求解子问题 (SPPRC) ---

                sp = SPPRC()
                routes_spprc = []

                nb_route_limit = user_param.nbclients

                # 调用 SPPRC (假设接口不变)
                sp.shortest_path(user_param, routes_spprc, nb_route_limit)

                # --- 检查是否找到负 Reduced Cost 的列 ---
                if len(routes_spprc) > 0:
                    for new_r in routes_spprc:
                        path = new_r.path

                        # 计算真实成本 (Real Cost)
                        real_cost = 0.0
                        prev_city = path[0]
                        for k in range(1, len(path)):
                            city = path[k]
                            real_cost += user_param.dist[prev_city][city]
                            prev_city = city

                        new_r.cost = real_cost

                        # 注意：Gurobi 这里的 routes 列表添加是 Python 层的
                        # 但是变量需要添加到 Gurobi 模型中
                        # 这里有一个潜在 BUG 风险：
                        # 在 `routes` 列表里的对象必须和 `y_vars` 里的变量一一对应，
                        # 否则后面更新 Q 值会乱。
                        # 所以我们先 append 到 routes，再 addVar 到 y_vars。
                        routes.append(new_r)

                        # --- 创建 Gurobi Column 对象 ---
                        col = gp.Column()
                        for k in range(1, len(path) - 1):
                            client_id = path[k]
                            col.addTerms(1.0, constrs[client_id - 1])

                        # 添加新变量
                        new_var = model.addVar(lb=0.0, ub=GRB.INFINITY, obj=real_cost,
                                               vtype=GRB.CONTINUOUS, name=f"P{len(routes)}", column=col)
                        y_vars.append(new_var)

                        oncemore = True

                    # 打印进度
                    print(f"CG Iter {iter_count} Current cost: {current_obj_val:.2f} | Routes: {len(routes)}", end='\r')
                    sys.stdout.flush()

            print()  # 换行

            # ---------------------------------------------------------
            # 5. 更新 Route 的 Q 值 (流量/概率) 并返回
            # ---------------------------------------------------------
            # Gurobi 变量的值存储在 .X 属性中
            # 注意：在获取 .X 之前，最好再 optimize 一次或者确保模型是最新的
            # 虽然上面循环结束前最后一次肯定 optimize 过，但为了保险起见，直接读即可。

            for i in range(len(y_vars)):
                val = y_vars[i].X
                routes[i].q = val

            final_obj = model.ObjVal

            # 释放模型资源 (Gurobi 会自动管理，但 dispose 是个好习惯)
            model.dispose()
            gp.disposeDefaultEnv()

            return final_obj

        except gp.GurobiError as e:
            print(f"Gurobi Error Code {e.errno}: {e}")
            return 1e10
        except Exception as e:
            print(f"Exception in Column Generation: {e}")
            import traceback
            traceback.print_exc()
            return 1e10