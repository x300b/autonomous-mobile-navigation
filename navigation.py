"""Grid planning and differential-drive waypoint tracking; synthetic demo."""
import heapq
import math

def plan(grid, start, goal):
    rows, cols = len(grid), len(grid[0])
    def valid(p):
        return 0 <= p[0] < rows and 0 <= p[1] < cols and not grid[p[0]][p[1]]
    if not valid(start) or not valid(goal):
        raise ValueError("Invalid start or goal")
    queue = [(0, 0, start)]
    costs, parent = {start: 0}, {}
    while queue:
        _, cost, cell = heapq.heappop(queue)
        if cost != costs[cell]:
            continue
        if cell == goal:
            path = [cell]
            while cell != start:
                cell = parent[cell]
                path.append(cell)
            return path[::-1]
        for dr, dc in ((1,0),(-1,0),(0,1),(0,-1)):
            nxt = cell[0]+dr, cell[1]+dc
            if valid(nxt) and cost+1 < costs.get(nxt, math.inf):
                costs[nxt] = cost+1
                parent[nxt] = cell
                h = abs(nxt[0]-goal[0])+abs(nxt[1]-goal[1])
                heapq.heappush(queue, (cost+1+h, cost+1, nxt))
    raise RuntimeError("No collision-free path")

def wheel_speeds(pose, target, radius=0.05, track=0.32):
    x,y,yaw = pose
    dx,dy = target[0]-x,target[1]-y
    error = math.atan2(math.sin(math.atan2(dy,dx)-yaw), math.cos(math.atan2(dy,dx)-yaw))
    v = min(0.5, math.hypot(dx,dy))*max(0,math.cos(error))
    w = max(-1.5,min(1.5,2*error))
    return (v-w*track/2)/radius,(v+w*track/2)/radius

if __name__ == "__main__":
    grid = [[0]*12 for _ in range(12)]
    for col in range(10):
        grid[5][col] = 1
    route = plan(grid,(1,1),(10,10))
    assert all(not grid[r][c] for r,c in route)
    print(route, wheel_speeds((1,1,0),route[1]))

