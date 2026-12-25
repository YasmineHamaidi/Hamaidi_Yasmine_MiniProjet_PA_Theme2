import tkinter as tk
import random
import time
from collections import deque


# PARAMETERS

ROWS = 60
COLS = 60
CELL = 10
WIDTH = COLS * CELL
HEIGHT = ROWS * CELL

FREE = 0
WALL = 1

MAX_TIME_MS = 50.0      # default time limit in ms
SPEED = 0.5             # robot speed (clearly this is not realistic speed, just for animation purposes)
WALL_SPEED = 0.3        # probability that a wall moves per frame (used in "moving obstacle" mode)

# colors
BG_MAIN = "#2b2d42"
BG_PANEL = "#edf2f4"
TEXT_DARK = "#2b2d42"
TEXT_LIGHT = "#8d99ae"

C_FREE = "#ffffff"
C_WALL = "#2b2d42"
C_START = "#06d6a0"
C_END = "#ef476f"
C_PATH = "#118ab2"
C_ROBOT = "#ffd166"










# GLOBAL VARIABLES
grid = []
start = (0, 0)
end = (ROWS - 1, COLS - 1)
path = []

anim_id = None
robot_pos = None
finished = False

moving_walls = set()
moving_mode = False

# hidden potential map: distance of each cell to the destination
distance_map = []

# hidden random value for each cell (0 to 10), not drawn on screen
cell_values = []

last_time_ms = 0.0
last_explored = 0
last_path_len = 0
last_timeout = False
current_time_limit = MAX_TIME_MS
current_algo_name = "Distance Map"

# animation state kept global so obstacle buttons can resync without restart
anim_step_index = 0
anim_progress = 0.0


# generate the grid with random walls
def make_grid(density=0.25):
    s = (0, random.randint(0, COLS - 1))
    e = (ROWS - 1, random.randint(0, COLS - 1))

    g = []
    for i in range(ROWS):
        row = []
        for j in range(COLS):
            row.append(WALL if random.random() < density else FREE)
        g.append(row)

    g[s[0]][s[1]] = FREE
    g[e[0]][e[1]] = FREE
    return g, s, e


# generate random hidden values (0 to 10) for every cell
def make_cell_values():
    vals = []
    for i in range(ROWS):
        row = []
        for j in range(COLS):
            row.append(random.randint(0, 10))
        vals.append(row)
    return vals


# simple BFS just to check if a path exists when generating the map
# et aussi pour eviter que le code plante si le robot est bloque (just in case)
def path_exists(g, s, e):
    q = deque([s])
    seen = {s}
    while q:
        r, c = q.popleft()
        if (r, c) == e:
            return True
        for dr, dc in [(1,0), (-1,0), (0,1), (0,-1)]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < ROWS and 0 <= nc < COLS:
                if g[nr][nc] == FREE and (nr, nc) not in seen:
                    seen.add((nr, nc))
                    q.append((nr, nc))
    return False


def generate_new_grid():
    global grid, start, end, path, moving_walls, cell_values
    global finished, robot_pos, anim_step_index, anim_progress, moving_mode

    cancel_animation()
    finished = False
    robot_pos = None
    anim_step_index = 0
    anim_progress = 0.0
    moving_mode = False

    tries = 0
    while tries < 50:
        g, s, e = make_grid()
        if path_exists(g, s, e):
            break
        tries += 1

    grid = g
    start = s
    end = e
    path = []
    moving_walls = set()
    cell_values = make_cell_values()

    show_info("New 60x60 map generated.\nClick an algorithm to start.")
    render([], None)


# **************************
# HIDDEN POTENTIAL MAP (reverse BFS wavefront)
# ==========================
def compute_distance_map(g, e):
    # reverse BFS from the destination: every free cell gets its true distance to e
    dist = [[999999 for _ in range(COLS)] for _ in range(ROWS)]
    q = deque()
    q.append(e)
    dist[e[0]][e[1]] = 0

    while q:
        r, c = q.popleft()
        for dr, dc in [(1,0), (-1,0), (0,1), (0,-1)]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < ROWS and 0 <= nc < COLS:
                if g[nr][nc] == FREE and dist[nr][nc] == 999999:
                    dist[nr][nc] = dist[r][c] + 1
                    q.append((nr, nc))
    return dist


# **************************
# ALGO 1: Greedy Pursuit with Distance Map (BFS)
# ==========================
def algo_bfs(g, s, e, max_time_ms):
    global distance_map

    t0 = time.perf_counter()
    timeout = False

    # precompute the hidden distance map
    distance_map = compute_distance_map(g, e)

    if (time.perf_counter() - t0) * 1000 > max_time_ms:
        return [], 0, True

    visited = {s}
    p = [s]
    explored = 0
    tried = {}
    current = s

    while current != e:
        # check time limit
        if (time.perf_counter() - t0) * 1000 > max_time_ms:
            timeout = True
            break

        r, c = current
        explored += 1

        voisins = []
        for dr, dc in [(1,0), (-1,0), (0,1), (0,-1)]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < ROWS and 0 <= nc < COLS:
                if g[nr][nc] == FREE:
                    voisins.append((nr, nc))

        deja = tried.get(current, set())
        candidats = [v for v in voisins if v not in deja]

        if not candidats:
            if len(p) <= 1:
                return [], explored, timeout
            p.pop()
            parent = p[-1]
            tried.setdefault(parent, set()).add(current)
            current = parent
            continue

        # greedy choice: smallest hidden distance to destination
        candidats.sort(key=lambda v: distance_map[v[0]][v[1]])
        best = candidats[0]

        if best in visited:
            tried.setdefault(current, set()).add(best)
            continue

        tried.setdefault(current, set())
        visited.add(best)
        p.append(best)
        current = best

    return p, explored, timeout


# **************************
# ALGO 2: Pure Random Values (NO BFS)
# ==========================
def algo_random(g, s, e, max_time_ms):
    t0 = time.perf_counter()
    timeout = False
    visited = {s}
    p = [s]
    explored = 0
    tried = {}
    current = s

    while current != e:
        if (time.perf_counter() - t0) * 1000 > max_time_ms:
            timeout = True
            break

        r, c = current
        explored += 1

        voisins = []
        for dr, dc in [(1,0), (-1,0), (0,1), (0,-1)]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < ROWS and 0 <= nc < COLS:
                if g[nr][nc] == FREE:
                    voisins.append((nr, nc))

        deja = tried.get(current, set())
        candidats = [v for v in voisins if v not in deja]

        if not candidats:
            if len(p) <= 1:
                return [], explored, timeout
            p.pop()
            parent = p[-1]
            tried.setdefault(parent, set()).add(current)
            current = parent
            continue

        # greedy choice: smallest random cell value (no distance info)
        candidats.sort(key=lambda v: cell_values[v[0]][v[1]])
        best = candidats[0]

        if best in visited:
            tried.setdefault(current, set()).add(best)
            continue

        tried.setdefault(current, set())
        visited.add(best)
        p.append(best)
        current = best

    return p, explored, timeout


# helper: run the currently selected algorithm only
def run_current_algo(g, s, e, max_time_ms):
    if current_algo_name == "Distance Map":
        return algo_bfs(g, s, e, max_time_ms)
    else:
        return algo_random(g, s, e, max_time_ms)


# ================
# MOVING WALLS
# ****************
def move_walls(robot_cell=None):
    global moving_walls

    if not moving_walls:
        return False

    moved = False
    new_set = set()

    for (r, c) in list(moving_walls):
        dirs = [(1,0), (-1,0), (0,1), (0,-1)]
        random.shuffle(dirs)

        for dr, dc in dirs:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < ROWS and 0 <= nc < COLS):
                continue
            if grid[nr][nc] == WALL:
                continue
            if (nr, nc) == start or (nr, nc) == end:
                continue
            if robot_cell is not None and (nr, nc) == robot_cell:
                continue
            if (nr, nc) in new_set:
                continue

            grid[r][c] = FREE
            grid[nr][nc] = WALL
            new_set.add((nr, nc))
            moved = True
            break
        else:
            new_set.add((r, c))

    moving_walls = new_set
    return moved


def set_moving_walls(percent=0.8):
    global moving_walls
    walls = []
    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == WALL:
                walls.append((r, c))

    random.shuffle(walls)
    n = int(len(walls) * percent)
    moving_walls = set(walls[:n])


def activate_moving_walls():
    global moving_mode
    if grid is None or len(grid) == 0:
        return
    set_moving_walls(0.8)
    moving_mode = True
    show_info("Moving walls activated.\n"
              "{} walls are now moving.".format(len(moving_walls)))


def stop_moving_walls():
    global moving_walls, moving_mode
    n = len(moving_walls)
    moving_walls = set()
    moving_mode = False
    show_info("Moving walls stopped.\n"
              "{} walls are now fixed.".format(n))





# DRAWING

canvas = None


def draw_grid(g, s, e):
    for r in range(ROWS):
        for c in range(COLS):
            x1 = c * CELL
            y1 = r * CELL
            x2 = x1 + CELL
            y2 = y1 + CELL

            if (r, c) == s:
                color = C_START
            elif (r, c) == e:
                color = C_END
            elif g[r][c] == WALL:
                color = C_WALL
            else:
                color = C_FREE

            canvas.create_rectangle(x1, y1, x2, y2, fill=color, outline=color)


def draw_path(p):
    if len(p) < 2:
        return
    points = []
    for (r, c) in p:
        cx = c * CELL + CELL // 2
        cy = r * CELL + CELL // 2
        points.append(cx)
        points.append(cy)
    canvas.create_line(points, fill=C_PATH, width=3, smooth=True)


def draw_robot(x, y):
    rad = CELL // 2 - 1
    canvas.create_oval(x - rad, y - rad, x + rad, y + rad,
                       fill=C_ROBOT, outline="black", width=1)


def render(p, r_pos=None):
    canvas.delete("all")
    draw_grid(grid, start, end)
    draw_path(p)
    if r_pos is not None:
        draw_robot(r_pos[0], r_pos[1])
    elif len(p) > 0:
        cx = p[-1][1] * CELL + CELL // 2
        cy = p[-1][0] * CELL + CELL // 2
        draw_robot(cx, cy)









# STATS DISPLAY

def build_stats_text(status_line=""):
    result = "ALGORITHM : {}\n".format(current_algo_name)
    result += "------------------------\n\n"
    result += "Grid :            60x60\n"
    result += "Time :            {:.2f} ms\n".format(last_time_ms)
    result += "Limit :           {:.0f} ms\n".format(current_time_limit)
    result += "Explored cells :  {}\n".format(last_explored)
    result += "Path length :     {} cells\n".format(last_path_len)
    if last_timeout:
        result += "\nTIME LIMIT EXCEEDED\n"
    if status_line:
        result += "\n" + status_line + "\n"
    return result







# ANIMATION

def animate_path(step_index=0, progress=0.0):
    global path, last_time_ms, last_explored, last_path_len, last_timeout
    global anim_id, robot_pos, finished, anim_step_index, anim_progress

    anim_step_index = step_index
    anim_progress = progress

    if finished:
        return

    if not path or len(path) < 2:
        anim_id = None
        return

    if step_index >= len(path) - 1:
        anim_id = None
        cx = path[-1][1] * CELL + CELL // 2
        cy = path[-1][0] * CELL + CELL // 2
        robot_pos = (cx, cy)
        render(path, (cx, cy))
        finished = True
        show_info(build_stats_text("WIN: Destination reached"))
        return

    # move walls randomly
    if moving_mode and random.random() < WALL_SPEED:
        r_cur, c_cur = path[step_index]
        move_walls(robot_cell=(r_cur, c_cur))

    # check if current cell OR next cell is blocked
    (r1, c1) = path[step_index]
    (r2, c2) = path[step_index + 1]

    if grid[r2][c2] == WALL or grid[r1][c1] == WALL:
        # recalculate with time limit from current cell
        t0 = time.perf_counter()
        p, explored, timeout = run_current_algo(grid, (r1, c1), end, current_time_limit)
        t1 = time.perf_counter()

        last_time_ms = (t1 - t0) * 1000
        last_explored = explored
        last_timeout = timeout
        last_path_len = len(p)

        if timeout:
            anim_id = None
            finished = True
            show_info(build_stats_text("LOSE: Time limit exceeded."))
            return

        if len(p) == 0:
            anim_id = None
            finished = True
            show_info(build_stats_text("LOSE: Path blocked, no route found."))
            render([], None)
            return

        path = p
        step_index = 0
        progress = 0.0
        anim_step_index = 0
        anim_progress = 0.0
        show_info(build_stats_text())

    (r1, c1) = path[step_index]
    (r2, c2) = path[step_index + 1]

    # re-check after recalculation
    if grid[r2][c2] == WALL:
        cx = c1 * CELL + CELL // 2
        cy = r1 * CELL + CELL // 2
        robot_pos = (cx, cy)
        render(path, (cx, cy))
        anim_id = canvas.after(30, animate_path, step_index, 0.0)
        return

    x1 = c1 * CELL + CELL // 2
    y1 = r1 * CELL + CELL // 2
    x2 = c2 * CELL + CELL // 2
    y2 = r2 * CELL + CELL // 2

    cur_x = x1 + (x2 - x1) * progress
    cur_y = y1 + (y2 - y1) * progress

    robot_pos = (cur_x, cur_y)
    render(path, (cur_x, cur_y))

    new_progress = progress + SPEED
    while new_progress >= 1.0:
        new_progress -= 1.0
        step_index += 1
        if step_index >= len(path) - 1:
            anim_id = None
            cx = path[-1][1] * CELL + CELL // 2
            cy = path[-1][0] * CELL + CELL // 2
            robot_pos = (cx, cy)
            render(path, (cx, cy))
            finished = True
            show_info(build_stats_text("WIN: Destination reached."))
            return

        # if the new step_index points to a wall, stop advancing this frame
        if step_index + 1 < len(path) and grid[path[step_index + 1][0]][path[step_index + 1][1]] == WALL:
            new_progress = 0.0
            progress = 0.0
            break

    anim_step_index = step_index
    anim_progress = new_progress

    anim_id = canvas.after(30, animate_path, step_index, new_progress)


def cancel_animation():
    global anim_id
    if anim_id is not None:
        canvas.after_cancel(anim_id)
        anim_id = None


# update path only if a wall blocks it (no restart)
def update_path_if_blocked():
    global path, last_time_ms, last_explored, last_path_len, last_timeout
    global anim_step_index, anim_progress, finished

    if finished:
        return
    if not path or len(path) < 2:
        return

    # current cell of the robot according to animation state
    if anim_step_index >= len(path):
        return
    r1, c1 = path[anim_step_index]

    # is any remaining cell of the path blocked?
    blocked = False
    for i in range(anim_step_index, len(path)):
        rr, cc = path[i]
        if grid[rr][cc] == WALL:
            blocked = True
            break

    if not blocked:
        return

    # recalculate only the remaining part from the robot's current cell
    t0 = time.perf_counter()
    p, explored, timeout = run_current_algo(grid, (r1, c1), end, current_time_limit)
    t1 = time.perf_counter()

    last_time_ms = (t1 - t0) * 1000
    last_explored = explored
    last_timeout = timeout
    last_path_len = len(p)

    if timeout:
        cancel_animation()
        finished = True
        show_info(build_stats_text("LOSE: Time limit exceeded."))
        return

    if len(p) == 0:
        cancel_animation()
        finished = True
        show_info(build_stats_text("LOSE: Path blocked, no route found."))
        render([], None)
        return

    # replace only the remaining part, keep current animation progress
    # p[0] is (r1, c1) which is already the last cell of old_prefix (because i want to keep the current robot position)
    old_prefix = path[:anim_step_index]
    path = old_prefix[:-1] + p
    show_info(build_stats_text())
    # redraw immediately with current robot position
    cx = p[0][1] * CELL + CELL // 2
    cy = p[0][0] * CELL + CELL // 2
    render(path, (cx, cy))







#==============================
# ACTIONS
# ===========

def run_selected_algo(algo_func, name):
    global path, last_time_ms, last_explored, last_path_len, last_timeout
    global current_time_limit, finished, current_algo_name
    global anim_step_index, anim_progress

    if grid is None or len(grid) == 0:
        show_info("Generate a map first.")
        return

    # read time limit from entry
    try:
        val = float(time_limit_entry.get())
        if val <= 0:
            val = MAX_TIME_MS
        current_time_limit = val
    except ValueError:
        current_time_limit = MAX_TIME_MS
        time_limit_entry.delete(0, "end")
        time_limit_entry.insert(0, str(MAX_TIME_MS))

    cancel_animation()
    finished = False
    current_algo_name = name
    anim_step_index = 0
    anim_progress = 0.0

    t0 = time.perf_counter()
    p, explored, timeout = algo_func(grid, start, end, current_time_limit)
    t1 = time.perf_counter()

    last_time_ms = (t1 - t0) * 1000
    last_explored = explored
    last_path_len = len(p)
    last_timeout = timeout
    path = p

    if timeout:
        finished = True
        show_info(build_stats_text("LOSE: Time limit exceeded."))
        render([], None)
        return

    if len(p) == 0:
        finished = True
        show_info(build_stats_text("LOSE: No path found."))
        render([], None)
        return

    show_info(build_stats_text())
    animate_path()


def run_algo_bfs():
    run_selected_algo(algo_bfs, "Distance Map (BFS)")


def run_algo_random():
    run_selected_algo(algo_random, "Pure Random")


def add_random_obstacle():
    if grid is None:
        return
    for _ in range(50):
        r = random.randint(0, ROWS - 1)
        c = random.randint(0, COLS - 1)
        if (r, c) == start or (r, c) == end:
            continue
        if grid[r][c] == FREE:
            grid[r][c] = WALL
            if moving_mode:
                moving_walls.add((r, c))
            break

    # do not restart, just update path if needed
    update_path_if_blocked()
    if not finished:
        if anim_id is None:
            if len(path) > 0 and anim_step_index < len(path):
                r1, c1 = path[anim_step_index]
                cx = c1 * CELL + CELL // 2
                cy = r1 * CELL + CELL // 2
                render(path, (cx, cy))
            else:
                render(path, robot_pos)
        else:
            canvas.after_cancel(anim_id)
            anim_id = canvas.after(30, animate_path, anim_step_index, anim_progress)


def remove_random_obstacle():
    if grid is None:
        return
    walls = []
    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == WALL:
                walls.append((r, c))
    if walls:
        r, c = random.choice(walls)
        grid[r][c] = FREE
        moving_walls.discard((r, c))

    # removing a wall cannot block the path, just redraw
    if anim_id is None:
        if len(path) > 0 and anim_step_index < len(path):
            r1, c1 = path[anim_step_index]
            cx = c1 * CELL + CELL // 2
            cy = r1 * CELL + CELL // 2
            render(path, (cx, cy))
        else:
            render(path, robot_pos)
    else:
        canvas.after_cancel(anim_id)
        anim_id = canvas.after(30, animate_path, anim_step_index, anim_progress)









# GUI

def show_info(text):
    info_text.config(state="normal")
    info_text.delete("1.0", "end")
    info_text.insert("end", text)
    info_text.config(state="disabled")
    info_text.tag_remove("sel", "1.0", "end")


def main():
    global canvas, info_text, time_limit_entry

    root = tk.Tk()
    root.title("Robot Navigation 60x60 - Custom Algos")
    root.configure(bg=BG_MAIN)
    root.geometry("{}x{}".format(WIDTH + 320, HEIGHT))

    main_frame = tk.Frame(root, bg=BG_MAIN)
    main_frame.pack(fill="both", expand=True, padx=10, pady=10)

    left_panel = tk.Frame(main_frame, width=300, bg=BG_PANEL)
    left_panel.pack(side="left", fill="y", padx=(0, 10))
    left_panel.pack_propagate(False)

    tk.Label(left_panel, text="CONTROL PANEL",
             font=("Segoe UI", 14, "bold"),
             fg=TEXT_DARK, bg=BG_PANEL).pack(pady=(20, 5))
    tk.Label(left_panel, text="Custom Algos + moving obstacles",
             font=("Segoe UI", 9),
             fg=TEXT_LIGHT, bg=BG_PANEL).pack(pady=(0, 10))

    # time limit input
    time_frame = tk.Frame(left_panel, bg=BG_PANEL)
    time_frame.pack(pady=(0, 8), padx=20, fill="x")

    tk.Label(time_frame, text="Time limit (ms):",
             font=("Segoe UI", 9, "bold"),
             fg=TEXT_DARK, bg=BG_PANEL).pack(side="left")

    time_limit_entry = tk.Entry(time_frame, width=8, font=("Consolas", 10))
    time_limit_entry.pack(side="right")
    time_limit_entry.insert(0, str(int(MAX_TIME_MS)))

    info_text = tk.Text(left_panel, height=12, width=35,
                        font=("Consolas", 10),
                        bg="white", fg=TEXT_DARK,
                        relief="flat", padx=10, pady=10, bd=2)
    info_text.pack(pady=8, padx=20, fill="x")
    info_text.insert("end", "Welcome.\nClick 'Generate Map' to begin.")
    info_text.config(state="disabled")

    tk.Button(left_panel, text="GENERATE MAP",
              bg="#118ab2", fg="white",
              font=("Segoe UI", 11, "bold"),
              relief="flat",
              command=generate_new_grid
              ).pack(pady=(5, 10), fill="x", padx=20, ipady=5)

    tk.Button(left_panel, text="RUN ALGO (Distance Map)",
              bg="#06d6a0", fg="white",
              font=("Segoe UI", 10, "bold"),
              relief="flat",
              command=run_algo_bfs
              ).pack(pady=5, fill="x", padx=20, ipady=5)

    tk.Button(left_panel, text="RUN ALGO (Pure Random)",
              bg="#f4a261", fg="white",
              font=("Segoe UI", 10, "bold"),
              relief="flat",
              command=run_algo_random
              ).pack(pady=5, fill="x", padx=20, ipady=5)

    tk.Label(left_panel, text="DYNAMIC OBSTACLES",
             font=("Segoe UI", 9, "bold"),
             fg=TEXT_LIGHT, bg=BG_PANEL).pack(pady=(10, 5))

    tk.Button(left_panel, text="+ Moving obstacle",
              bg="#ef476f", fg="white",
              font=("Segoe UI", 10),
              relief="flat",
              command=add_random_obstacle
              ).pack(pady=3, fill="x", padx=20, ipady=4)

    tk.Button(left_panel, text="- Random obstacle",
              bg="#ffd166", fg=TEXT_DARK,
              font=("Segoe UI", 10),
              relief="flat",
              command=remove_random_obstacle
              ).pack(pady=3, fill="x", padx=20, ipady=4)

    tk.Button(left_panel, text="Start moving walls",
              bg="#9b5de5", fg="white",
              font=("Segoe UI", 10, "bold"),
              relief="flat",
              command=activate_moving_walls
              ).pack(pady=3, fill="x", padx=20, ipady=4)

    tk.Button(left_panel, text="Stop moving walls",
              bg="#8d99ae", fg="white",
              font=("Segoe UI", 10, "bold"),
              relief="flat",
              command=stop_moving_walls
              ).pack(pady=3, fill="x", padx=20, ipady=4)

    right_panel = tk.Frame(main_frame, bg=BG_MAIN)
    right_panel.pack(side="right", fill="both", expand=True)

    canvas = tk.Canvas(right_panel, width=WIDTH, height=HEIGHT,
                       bg="white", highlightthickness=0)
    canvas.pack()

    generate_new_grid()
    root.mainloop()


if __name__ == "__main__":
    main()