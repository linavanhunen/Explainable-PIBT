import matplotlib.pyplot as plt
import networkx as nx
import re
from collections import deque

def compute_distance_map(G, goal):
    dist = {node: float('inf') for node in G.nodes()}
    queue = deque([goal])
    dist[goal] = 0

    while queue:
        current = queue.popleft()
        for neighbor in G.neighbors(current):
            if dist[neighbor] == float('inf'):
                dist[neighbor] = dist[current] + 1
                queue.append(neighbor)

    return dist


def place_label_right(x, y, used, base_offset=0.6):
    offset = base_offset
    new_x = x + offset
    new_y = y

    step = 0
    while any(abs(new_x - ux) < 0.6 and abs(new_y - uy) < 0.6
              for ux, uy in used):
        step += 1
        new_x = x + base_offset + 0.25 * step
        new_y = y - 0.25 * step

    used.append((new_x, new_y))
    return new_x, new_y

def load_obstacles(filename):
    obstacles = set()
    with open(filename) as f:
        lines = f.read().splitlines()

    start = lines.index("map") + 1
    grid = lines[start:]

    for y, row in enumerate(grid):
        for x, char in enumerate(row):
            if char == "@":
                obstacles.add((x, y))

    return obstacles

def extract_focus_coord(line, focus):
    coords = re.findall(r"\(\d+,\d+\)", line)
    token = coords[focus]
    x, y = token.strip("()").split(",")
    return int(x), int(y)

def extract_agent_coord(line, agent_id):
    coords = re.findall(r"\(\d+,\d+\)", line)
    if agent_id >= len(coords):
        return None 
    token = coords[agent_id]
    x, y = token.strip("()").split(",")
    return int(x), int(y)

# dependency chains and pushes
def extract_pushes(logfile, focus):
    pushes = {}
    current_timestep = None

    with open(logfile) as f:
        for line in f:
            if "timestep" in line:
                current_timestep = int(line.split()[-1].rstrip(":"))
                continue

            if "->" in line:

                agents = [int(a) for a in re.findall(r"\d+", line)]
                if focus in agents:
                    idx = agents.index(focus)
                    if idx > 7:
                        pusher = agents[idx - 1]
                        pushes[current_timestep] = pusher
    return pushes

def generate_explanations(route, pushes, pusher_positions, focus, lines, waits):
    explanations = []

    for t in sorted(set(pushes.keys()) | set(waits.keys())):
        fx, fy = route[t]

        # collect agent positions at t and t-1
        coords_t = [
            tuple(map(int, token.strip("()").split(",")))
            for token in re.findall(r"\(\d+,\d+\)", lines[t])
        ]

        coords_prev = []
        if t > 0:
            coords_prev = [
                tuple(map(int, token.strip("()").split(",")))
                for token in re.findall(r"\(\d+,\d+\)", lines[t-1])
            ]

        # adjacency directions
        directions = {
            "up":    (fx, fy - 1),
            "down":  (fx, fy + 1),
            "left":  (fx - 1, fy),
            "right": (fx + 1, fy)
        }

        blockers = set()
        obstacles = load_obstacles("src/pypibt/random-32-32-10.map")

        # detect blockers
        for dir_name, cell in directions.items():

            # static blockers
            for agent_id, pos in enumerate(coords_t):
                if pos == cell and agent_id != focus:
                    blockers.add((agent_id, pos, dir_name, "static"))

            # dynamic blockers
            if t > 0:
                for agent_id, pos_prev in enumerate(coords_prev):
                    if agent_id < len(coords_t):
                        pos_curr = coords_t[agent_id]
                        if pos_curr == cell and pos_prev != cell and agent_id != focus:
                            # remove static if present
                            blockers.discard((agent_id, pos_curr, dir_name, "static"))
                            blockers.add((agent_id, pos_curr, dir_name, "dynamic"))

            # obstacle blockers
            if cell in obstacles:
                blockers.add(("obstacle", cell, dir_name, "static"))

        # --- explanation formatting ---
        if t in pushes:
            pusher = pushes[t]
            text = (
                f"Q: Why did agent {focus} have restricted movement at timestep {t}?\n"
                f"A: Agent {focus} was pushed by agent {pusher}."
            )
        else:
            text = (
                f"Q: Why did agent {focus} wait at timestep {t}?\n"
                f"A: Agent {focus} remained at {route[t]} because movement was blocked."
            )

        # blockers section
        if blockers:
            text += "\nAdditionally, the following blocked movement:"
            for agent_id, pos, dir_name, block_type in blockers:
                if agent_id == "obstacle":
                    text += f"\n - Obstacle at {pos} blocked movement {dir_name}."
                else:
                    text += f"\n - Agent {agent_id} at {pos} blocked movement {dir_name} ({block_type})."
        else:
            text += "\nNo agents or obstacles blocked movement in adjacent cells."

        explanations.append(text)

    return explanations


def main():
    
    with open("output.txt") as file:
        lines = file.read().splitlines()
    ###################################################
    focus = 92
    

    ###################################################
    route = [extract_focus_coord(line, focus) for line in lines]

    waits={}
    prev=(-1,-1)
    t=0
    for r in route:
        if r==prev and r!=route[-1]:
            waits[t]=r
        prev=r
        t+=1

    xs = [x for x, y in route]
    ys = [y for x, y in route]
    xs = [x for x, y in route]
    ys = [y for x, y in route]

    min_x = min(xs) - 3
    max_x = max(xs) + 3
    min_y = min(ys) - 3
    max_y = max(ys) + 3

    G = nx.grid_2d_graph(32, 32)
    end_x, end_y = route[-1]
    distance_map = compute_distance_map(G, (end_x, end_y))

    plt.figure(figsize=((max_x-min_x)/5,(max_y-min_y)/2.5))
    plt.plot(xs, ys, marker="o", label="PIBT route", zorder=3)
    plt.gca().invert_yaxis()
    plt.grid(True)

    plt.legend()
    plt.show()

if __name__ == "__main__":
    main()
