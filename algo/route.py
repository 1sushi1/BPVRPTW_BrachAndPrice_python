import copy

class Route:
    def __init__(self, path_size=0):
        self.path = []
        self.cost = 0.0
        self.q = 0.0  # q表示时间窗

    def clone(self):
        """
        深拷贝当前对象
        """
        # 使用 copy.deepcopy 确保 path 列表也被完整复制，而不是复制引用
        return copy.deepcopy(self)

    def remove_city(self, city):
        """
        移除指定的节点
        """
        if city in self.path:
            self.path.remove(city)

    def insert_city_after(self, f_city, city):
        """
        在 f_city 之后插入 city
        """
        try:
            index = self.path.index(f_city)
            self.path.insert(index + 1, city)
        except ValueError:
            # 如果 f_city 不在路径中，可以选择追加或抛出异常
            # 这里默认追加，防止报错中断
            self.path.append(city)

    def add_city(self, city):
        """
        在路径末尾添加城市
        """
        self.path.append(city)

    def switch_path(self):
        """
        翻转路径
        """
        # Python list 原地翻转
        self.path.reverse()

    def __repr__(self):
        """用于打印调试的字符串表示"""
        return f"Route(cost={self.cost}, q={self.q}, path={self.path})"