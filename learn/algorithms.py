"""
寻路算法核心实现
================
每个算法都是独立函数，输入输出完全统一，方便逐个对比学习：

输入:
    grid  : 二维列表, 1 = 障碍物, 0 = 空地
    start : 起点 (行, 列)
    goal  : 终点 (行, 列)

输出:
    steps : 搜索过程动画帧列表
            每帧 {"popped": [(r,c)...], "added": [(r,c)...]}
            popped = 本轮从"待选集合"中取出(展开)的格子
            added  = 本轮新加入"待选集合"的格子
    path  : 最终路径的格子序列(含起点和终点两端)
    stats : {"nodes_explored": 探索过的格子数,
             "path_length":    路径长度(边数),
             "max_frontier":   搜索过程中"待选集合"的最大规模}

坐标约定: 四方向邻域(上下左右)。行列从 0 开始。

新增 RRT / RRT* : 基于随机采样的树生长算法。
    它们不按"逐个格子扩展"，而是随机撒点、连成树，
    适合连续空间。这里演示放在网格上，用直线穿越检测代替碰撞检测。
    所有算法输出格式统一(栅格 steps), 最终路径由前端画线显示。
"""
import heapq
import math
import random
from collections import deque

DIRS = [(-1, 0), (1, 0), (0, -1), (0, 1)]  # 上 下 左 右


def neighbors(grid, r, c):
    """返回 (r,c) 所有合法的、非障碍的相邻格子。"""
    rows, cols = len(grid), len(grid[0])
    for dr, dc in DIRS:
        nr, nc = r + dr, c + dc
        if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0:
            yield nr, nc


def reconstruct(came_from, start, goal):
    """沿着 came_from 指针从终点一路回溯到起点，得到完整路径。"""
    if goal not in came_from:
        return []
    path = []
    cell = goal
    while cell is not None:
        path.append(cell)
        cell = came_from[cell]
    path.reverse()
    return path


def _result(steps, came_from, start, goal, explored_count, max_frontier, path_length=None):
    """把所有算法的返回值包装成统一格式。

    path_length: 路径长度。网格算法默认按"步数"(相邻格子边数)统计,
    树算法(RRT)可传入按实际穿过的格子数统计的数值, 保证单位一致。
    """
    path = reconstruct(came_from, start, goal)
    if path_length is None:
        path_length = len(path) - 1 if path else 0
    return {
        "type": "grid",
        "steps": steps,
        "path": path,
        "stats": {
            "nodes_explored": explored_count,
            "path_length": path_length,
            "max_frontier": max_frontier,
        },
    }


def astar(grid, start, goal):
    """
    A* 算法
    -------
    结合了 Dijkstra 的"已走代价 g"和贪心算法的"预估代价 h":
        优先级 f = g + h
    只要 h 不高估真实代价(曼哈顿距离满足)，就一定能找到最短路径，
    且因为优先探索"看起来更接近终点"的方向，通常比 Dijkstra 快得多。
    """
    def h(r, c):  # 启发式函数: 曼哈顿距离(忽略障碍，只做预估)
        return abs(r - goal[0]) + abs(c - goal[1])

    heap = [(h(*start), 0, start)]  # 待选集合(优先队列): (f, g, 格子)
    g_score = {start: 0}            # 起点到每个格子的真实最短代价
    came_from = {start: None}       # 记录每个格子是从哪个格子走来的
    closed = set()                  # 已展开(确定最优)的格子
    steps = []
    max_frontier = 1

    while heap:
        f, g, current = heapq.heappop(heap)
        if current in closed:       # 队列里可能残留旧记录，跳过
            continue
        closed.add(current)
        popped = [current]

        if current == goal:
            steps.append({"popped": popped, "added": []})
            break

        added = []
        for nb in neighbors(grid, *current):
            if nb in closed:
                continue
            ng = g + 1              # 四方向移动代价都是 1
            if nb not in g_score or ng < g_score[nb]:
                g_score[nb] = ng
                came_from[nb] = current
                heapq.heappush(heap, (ng + h(*nb), ng, nb))
                added.append(nb)

        steps.append({"popped": popped, "added": added})
        max_frontier = max(max_frontier, len(heap))

    return _result(steps, came_from, start, goal, len(closed), max_frontier)


def dijkstra(grid, start, goal):
    """
    Dijkstra 算法
    -------------
    只按"已走代价 g"来排序，等价于把 A* 的启发式 h 设成 0。
    结果是"均匀地向四周扩散"，一定能找到最短路径，但探索范围大。
    对比 A* 可以直观看到启发式的价值。
    """
    heap = [(0, start)]             # 待选集合(优先队列): (g, 格子)
    g_score = {start: 0}
    came_from = {start: None}
    closed = set()
    steps = []
    max_frontier = 1

    while heap:
        g, current = heapq.heappop(heap)
        if current in closed:
            continue
        closed.add(current)
        popped = [current]

        if current == goal:
            steps.append({"popped": popped, "added": []})
            break

        added = []
        for nb in neighbors(grid, *current):
            if nb in closed:
                continue
            ng = g + 1
            if nb not in g_score or ng < g_score[nb]:
                g_score[nb] = ng
                came_from[nb] = current
                heapq.heappush(heap, (ng, nb))
                added.append(nb)

        steps.append({"popped": popped, "added": added})
        max_frontier = max(max_frontier, len(heap))

    return _result(steps, came_from, start, goal, len(closed), max_frontier)


def greedy(grid, start, goal):
    """
    贪心最佳优先 (Greedy Best-First Search)
    --------------------------------------
    只按启发式 h 排序，完全忽略已走代价 g。
    速度通常极快、直奔终点，但容易撞上"死胡同"绕远路，
    不能保证找到最短路径。用它能反衬出 A* 的"全局视野"。
    """
    def h(r, c):
        return abs(r - goal[0]) + abs(c - goal[1])

    heap = [(h(*start), start)]
    visited = set()
    came_from = {start: None}
    steps = []
    max_frontier = 1

    while heap:
        _, current = heapq.heappop(heap)
        if current in visited:
            continue
        visited.add(current)
        popped = [current]

        if current == goal:
            steps.append({"popped": popped, "added": []})
            break

        added = []
        for nb in neighbors(grid, *current):
            if nb not in visited and nb not in came_from:
                came_from[nb] = current
                heapq.heappush(heap, (h(*nb), nb))
                added.append(nb)

        steps.append({"popped": popped, "added": added})
        max_frontier = max(max_frontier, len(heap))

    return _result(steps, came_from, start, goal, len(visited), max_frontier)


def bfs(grid, start, goal):
    """
    BFS 广度优先搜索
    ---------------
    用先进先出队列，按"距离起点越近越先展开"的顺序搜索。
    由于每步代价都是 1，BFS 保证找到最短路径。
    它没有优先级，像水波一样均匀扩散，可作"教科书级"参考。
    """
    queue = deque([start])
    visited = {start}
    came_from = {start: None}
    steps = []
    max_frontier = 1

    while queue:
        current = queue.popleft()
        popped = [current]

        if current == goal:
            steps.append({"popped": popped, "added": []})
            break

        added = []
        for nb in neighbors(grid, *current):
            if nb not in visited:
                visited.add(nb)
                came_from[nb] = current
                queue.append(nb)
                added.append(nb)

        steps.append({"popped": popped, "added": added})
        max_frontier = max(max_frontier, len(queue))

    return _result(steps, came_from, start, goal, len(visited), max_frontier)


def dfs(grid, start, goal):
    """
    DFS 深度优先搜索
    ---------------
    用后进先出栈，一条路走到黑，碰壁才回头。
    速度快、内存省，但不保证最短路径，甚至可能绕远路。
    与 BFS 对比最能理解"广度 vs 深度"的区别。
    """
    stack = [start]
    visited = set()
    came_from = {start: None}
    steps = []
    max_frontier = 1

    while stack:
        current = stack.pop()
        if current in visited:
            continue
        visited.add(current)
        popped = [current]

        if current == goal:
            steps.append({"popped": popped, "added": []})
            break

        added = []
        # 逆序压栈，保证按"上右下左"的顺序探索，与 BFS 方向一致
        for nb in reversed(list(neighbors(grid, *current))):
            if nb not in visited and nb not in came_from:
                came_from[nb] = current
                stack.append(nb)
                added.append(nb)

        steps.append({"popped": popped, "added": added})
        max_frontier = max(max_frontier, len(stack))

    return _result(steps, came_from, start, goal, len(visited), max_frontier)


# ======================================================================
#  RRT 与 RRT* (随机采样算法)
# ======================================================================

def _line_cells(a, b):
    """Bresenham 直线扫描: 返回线段 a->b 途经的所有格子(含两端)。"""
    r0, c0 = a
    r1, c1 = b
    dr, dc = abs(r1 - r0), abs(c1 - c0)
    sr = 1 if r0 < r1 else -1
    sc = 1 if c0 < c1 else -1
    err = dr - dc
    cells = []
    while True:
        cells.append((r0, c0))
        if r0 == r1 and c0 == c1:
            return cells
        e2 = 2 * err
        if e2 > -dc:
            err -= dc
            r0 += sr
        if e2 < dr:
            err += dr
            c0 += sc


def _line_clear(grid, a, b):
    """碰撞检测: 线段 a->b 途经的所有格子是否都非障碍(复用 _line_cells)。"""
    return all(grid[r][c] == 0 for r, c in _line_cells(a, b))


def _path_cell_steps(path):
    """把树路径折算成曼哈顿步数, 与网格算法(四方向移动)同一把尺子。

    线段是斜的, 但按 |dr|+|dc| 折算成等价的四方向移动步数,
    这样才能公平地和 A*/BFS 的路径长度对比(更短 = 更优)。
    """
    return sum(abs(a[0] - b[0]) + abs(a[1] - b[1])
               for a, b in zip(path, path[1:]))


def _propagate_cost(children, cost, node, delta):
    """重布线后, 把某个子树的代价整体加上 delta。

    因为节点被换了父节点, 它下面的所有子孙到起点的代价都要跟着变。
    这里用栈做一次简单的子树遍历。
    """
    stack = [node]
    while stack:
        n = stack.pop()
        for ch in children.get(n, ()):
            cost[ch] += delta
            stack.append(ch)


def _sample_and_steer(grid, nodes, start, goal, free, step, goal_bias):
    """RRT 公共步骤: 随机采样 + 找最近节点 + 走一步。

    返回新的候选节点; 如果本轮采样无效(撞墙/原地踏步)返回 None。
    """
    sample = goal if random.random() < goal_bias else random.choice(free)
    nearest_node = min(nodes, key=lambda n: math.hypot(n[0] - sample[0], n[1] - sample[1]))
    d = math.hypot(nearest_node[0] - sample[0], nearest_node[1] - sample[1])
    if d <= step:
        new = sample
    else:
        t = step / d
        new = (round(nearest_node[0] + (sample[0] - nearest_node[0]) * t),
               round(nearest_node[1] + (sample[1] - nearest_node[1]) * t))
    if new == nearest_node or new in nodes:
        return None
    if not _line_clear(grid, nearest_node, new):
        return None
    return nearest_node, new


def rrt(grid, start, goal, max_iter=5000, step=3.0, goal_bias=0.05):
    """
    RRT (Rapidly-exploring Random Tree) 快速随机扩展树
    ------------------------------------------------
    思路(每轮循环 4 步):
      1. 采样 : 以 goal_bias 概率直接采终点, 否则在自由空间随机撒一个点
      2. 最近 : 在已有树里找离采样点最近的节点
      3. 扩展 : 从最近节点朝采样点走固定一步, 得到新节点(撞墙则放弃本轮)
      4. 连接 : 新节点离终点足够近就补一条边直达终点, 找到路径

    栅格化显示: 每个新节点的"连线途经格子"都会一格一格染上颜色,
    和 A* / BFS 的格子动画一致; 成功后才在前端把路径画成线。

    特点: 探索快、无惧高维, 但路径是"随机拼凑"的, 远非最优。
    它和 RRT* 的唯一区别就是"新节点连给谁、加进来后要不要帮别人抄近路"。
    """
    rows, cols = len(grid), len(grid[0])
    free = [(r, c) for r in range(rows) for c in range(cols) if grid[r][c] == 0]

    if start == goal:
        return _result([], {start: None}, start, goal, 1, 1)

    nodes = {start}
    parent = {start: None}          # 记录树的结构: 子 -> 父
    cost = {start: 0.0}             # 每个节点到起点的累计路径长度
    tree_set = {start}              # 被染过色的所有格子(用于去重)
    steps = []
    pending = []                    # 上一帧新加入的格子, 本轮变为"已展开"
    max_frontier = 1

    for it in range(max_iter):
        result = _sample_and_steer(grid, nodes, start, goal, free, step, goal_bias)
        if result is None:
            continue
        nearest_node, new = result

        new_cells = [c for c in _line_cells(nearest_node, new) if c not in tree_set]
        tree_set.update(new_cells)
        nodes.add(new)
        parent[new] = nearest_node
        cost[new] = cost[nearest_node] + math.hypot(nearest_node[0] - new[0],
                                                    nearest_node[1] - new[1])
        steps.append({"popped": pending, "added": new_cells})
        pending = new_cells
        max_frontier = max(max_frontier, len(new_cells))

        # 4) 终点还没进树, 且新节点离终点够近 -> 直接连上
        if goal not in nodes and math.hypot(new[0] - goal[0], new[1] - goal[1]) <= step \
                and _line_clear(grid, new, goal):
            goal_cells = [c for c in _line_cells(new, goal) if c not in tree_set]
            tree_set.update(goal_cells)
            nodes.add(goal)
            parent[goal] = new
            cost[goal] = cost[new] + math.hypot(new[0] - goal[0], new[1] - goal[1])
            steps.append({"popped": pending, "added": goal_cells})
            pending = goal_cells
            break

    if pending:                     # 收尾: 让最后一帧的格子也从"待选"变"已展开"
        steps.append({"popped": pending, "added": []})

    path = reconstruct(parent, start, goal)
    return _result(steps, parent, start, goal, len(tree_set), max_frontier,
                   path_length=_path_cell_steps(path) if path else 0)


def rrt_star(grid, start, goal, max_iter=5000, step=3.0, goal_bias=0.05):
    """
    RRT* (RRT 的最优版本)
    --------------------
    在 RRT 基础上多了两步"事后诸葛亮":

      A. ChooseParent 重新选父: 新节点不急着挂到"最近节点"下面,
         而是在一定半径内所有节点里挑一个, 使得"到起点的总代价最小"。
         相当于出生就选了个好家庭。

      B. Rewire 重布线: 新节点加入后, 看看半径内的邻居——
         如果"先到我这, 再去你那儿"比邻居原来的路线更短, 就把邻居
         从旧父节点改挂到新节点下, 子树代价整体减少。
         这就是 RRT* 能不断优化路径的关键: 找到路径后不会停,
         继续让新节点帮旧路径"抄近路"。

    对比学习: 同一张地图, RRT 第一条路径又长又绕; RRT* 多跑一会儿后
    路径长度会不断下降。代价是每轮要扫描半径内的所有节点, 慢一些。
    显示上同样采用栅格染色, 成功后再画路径线。
    """
    rows, cols = len(grid), len(grid[0])
    free = [(r, c) for r in range(rows) for c in range(cols) if grid[r][c] == 0]

    if start == goal:
        return _result([], {start: None}, start, goal, 1, 1)

    nodes = {start}
    parent = {start: None}
    cost = {start: 0.0}
    children = {start: set()}       # 父 -> 子 集合, 重布线时需要更新子树
    tree_set = {start}
    steps = []
    pending = []
    max_frontier = 1

    for it in range(max_iter):
        result = _sample_and_steer(grid, nodes, start, goal, free, step, goal_bias)
        if result is None:
            continue
        nearest_node, new = result

        # ---- A. ChooseParent: 半径内选"总代价最小"的父节点 ----
        radius = min(step * 4, math.hypot(start[0] - goal[0], start[1] - goal[1]))
        near = [n for n in nodes if math.hypot(n[0] - new[0], n[1] - new[1]) <= radius]

        best_parent = nearest_node
        best_cost = cost[nearest_node] + math.hypot(nearest_node[0] - new[0],
                                                    nearest_node[1] - new[1])
        for cand in near:
            if cand == nearest_node or not _line_clear(grid, cand, new):
                continue
            c = cost[cand] + math.hypot(cand[0] - new[0], cand[1] - new[1])
            if c < best_cost:
                best_cost = c
                best_parent = cand

        nodes.add(new)
        parent[new] = best_parent
        cost[new] = best_cost
        children[new] = set()
        children[best_parent].add(new)

        # ---- B. Rewire: 帮半径内的邻居抄近路 ----
        for cand in near:
            if cand == new:
                continue
            via_new = best_cost + math.hypot(new[0] - cand[0], new[1] - cand[1])
            if via_new < cost[cand] and _line_clear(grid, new, cand):
                old_parent = parent[cand]
                children[old_parent].discard(cand)
                children[new].add(cand)
                delta = via_new - cost[cand]       # 子树整体减少的量
                parent[cand] = new
                cost[cand] = via_new
                _propagate_cost(children, cost, cand, delta)

        new_cells = [c for c in _line_cells(best_parent, new) if c not in tree_set]
        tree_set.update(new_cells)
        steps.append({"popped": pending, "added": new_cells})
        pending = new_cells
        max_frontier = max(max_frontier, len(new_cells))

        # ---- 终点进树(找到路径)后并不退出, 继续迭代让 Rewire 优化 ----
        if goal not in nodes and math.hypot(new[0] - goal[0], new[1] - goal[1]) <= step \
                and _line_clear(grid, new, goal):
            goal_cells = [c for c in _line_cells(new, goal) if c not in tree_set]
            tree_set.update(goal_cells)
            nodes.add(goal)
            parent[goal] = new
            cost[goal] = best_cost + math.hypot(new[0] - goal[0], new[1] - goal[1])
            children[goal] = set()
            children[new].add(goal)
            steps.append({"popped": pending, "added": goal_cells})
            pending = goal_cells

    if pending:
        steps.append({"popped": pending, "added": []})

    path = reconstruct(parent, start, goal)
    return _result(steps, parent, start, goal, len(tree_set), max_frontier,
                   path_length=_path_cell_steps(path) if path else 0)
