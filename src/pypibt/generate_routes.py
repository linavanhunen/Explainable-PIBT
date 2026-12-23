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
    focus = 101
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

    used_labels = []
    obstacles = load_obstacles("src/pypibt/random-32-32-10.map")
    pushes = extract_pushes("dependencies.log", focus)
    
    pusher_positions = {}
    for t, pusher in pushes.items():
        pos = extract_agent_coord(lines[t], pusher)
        if pos is not None:
            pusher_positions[t] = pos

    for t, pusher in pushes.items():
        if t not in pusher_positions:
            continue

        bx, by = pusher_positions[t]
        prev_pos = extract_agent_coord(lines[t], pusher)

        if prev_pos is None:
            continue
        fx, fy = route[t]
        focus_dist = distance_map[(fx, fy)]
        pusher_dist = distance_map[(bx, by)]
        if focus_dist <= pusher_dist:
            del pusher_positions[t]

        
    for t, (x, y) in enumerate(route):
        if t in pusher_positions:
            pusher = pushes[t]
            new_x, new_y = place_label_right(x-0.2, y-0.6, used_labels)
            plt.text(
                new_x, new_y,
                f"{t}",
                fontsize=8,
                color="black",
                ha="left",
                va="center",
                zorder=100
            )
            plt.text(
                new_x, new_y+0.4,
                f"{pusher}",
                fontsize=8,
                color="orange",
                ha="left",
                va="center",
                zorder=100
            )
        if t in waits:
            new_x, new_y = place_label_right(x-0.2, y-0.6, used_labels)
            plt.text(
                new_x, new_y,
                f"{t}",
                fontsize=8,
                color="black",
                ha="left",
                va="center",
                zorder=100
            )

    for t, pusher in pushes.items():
        if t not in pusher_positions:
            continue

        fx, fy = route[t]
        bx, by = pusher_positions[t]

        # temporal arrow: pusher movement t-1 → t
        if t > 0:
            prev_pos = extract_agent_coord(lines[t-1], pusher)
            if prev_pos is not None:
                px, py = prev_pos
                plt.annotate(
                    "",
                    xy=(bx, by),
                    xytext=(px, py),
                    arrowprops=dict(
                        arrowstyle="->",
                        color="orange",
                        lw=1,
                    ),
                    zorder=100
                )

    explanations = generate_explanations(route, pushes, pusher_positions, focus, lines, waits)
    with open("explanations.txt", "w") as f:
        f.write("Movement Explanations for agent " + str(focus) + "\n")
        for e in explanations:
            f.write(e + "\n")

    for t in pushes.keys():
        if t in pusher_positions and t > 0:
            x_prev, y_prev = route[t-1]
            x_curr, y_curr = route[t]

            # bold segment
            plt.plot(
                [x_prev, x_curr],
                [y_prev, y_curr],
                color="#1f77b4",
                linewidth=3,
                alpha=1.0,
                zorder=0
            )
            mid_x = (x_prev + x_curr) / 2
            mid_y = (y_prev + y_curr) / 2
            dx = x_curr - x_prev
            dy = y_curr - y_prev
            length = (dx**2 + dy**2)**0.5
            if length == 0:
                continue
            ndx = dx / length
            ndy = dy / length
            shaft = 0.35   # arrow size
            tail_x = mid_x - ndx * shaft
            tail_y = mid_y - ndy * shaft
            head_x = mid_x + ndx * shaft
            head_y = mid_y + ndy * shaft
            plt.annotate(
                "",
                xy=(head_x, head_y),
                xytext=(tail_x, tail_y),
                arrowprops=dict(
                    arrowstyle="simple",
                    color="#1f77b4",
                    lw=0.05,
                    mutation_scale=16,
                ),
                zorder=99
            )

    for (ox, oy) in obstacles:
        if min_x <= ox <= max_x and min_y <= oy <= max_y:
            plt.scatter(ox, oy, color="grey", s=40, marker="s", zorder=1)

    route = [extract_focus_coord(line, focus) for line in lines]
    start_x, start_y = route[0]
    end_x, end_y = route[-1]
    plt.scatter(start_x, start_y, color="green", s=80, marker="o", edgecolors="black", zorder=200)
    plt.scatter(end_x, end_y, color="red", s=80, marker="o", edgecolors="black", zorder=200)

    plt.plot([], [], color="#1f77b4", linewidth=5, label="Pushed segment")
    plt.scatter([], [], color="grey", s=40, marker="s", label="Obstacle")
    plt.plot([], [], color="orange", marker=">", label="Pusher origin direction")
    plt.scatter([], [], color="green", s=80, marker="o", edgecolors="black", label="Origin")
    plt.scatter([], [], color="red", s=80, marker="o", edgecolors="black", label="Goal")

    plt.legend()
    plt.show()

if __name__ == "__main__":
    main()
