import pygame
import math
import random
from collections import deque

pygame.init()

# ============================================
# Settings
# ============================================
WIDTH, HEIGHT = 1000, 800
TILE = 110
ROWS = 8
COLS = 12

WIN = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Right-Side 2-Lane Traffic Simulation")

FPS = 60

# Car/Spawner settings
MAX_ACTIVE_CARS = 100
SPAWN_INTERVAL_MS = 1500  # try to spawn a car every 1.5s
MAX_SPAWN_TRIES = 12

# Colors
BG = (40, 40, 40)
ROAD_GRAY = (60, 60, 60)
LANE_LINE = (200, 200, 200)
PORTAL_COL = (200, 140, 20)
CAR_COLORS = [(220,30,30), (30,220,30), (30,30,220), (220,220,30), (220,30,220)]
BLACK = (0,0,0)
WHITE = (240,240,240)

# ============================================
# Road map format
# 0 - empty
# 1 - normal road tile (interior)
# >1 - portal / entry-exit tile IDs
# ============================================
"""
ROAD_MAP = [
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0],
    [0, 3, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0],
    [0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0],
    [0, 4, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0],
    [0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0],
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
]

ROAD_MAP = [
    [0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 1, 0, 0, 5, 0, 0, 0],
    [0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0],
    [0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0],
    [5, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 4],
    [0, 0, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0],
    [0, 0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 3, 0, 0, 0, 0, 0, 0],
]
"""

ROAD_MAP = [
    [0, 0, 2, 0, 0, ],
    [0, 0, 1, 0, 0, ],
    [0, 0, 1, 0, 0, ],
    [5, 1, 1, 1, 4, ],
    [0, 0, 1, 0, 0, ],
    [0, 0, 1, 0, 0, ],
    [0, 0, 3, 0, 0, ],
]

ROWS = len(ROAD_MAP)
COLS = len(ROAD_MAP[0])

# ============================================
# Helpers: tile <-> world coordinates, lane centers
# For right-side driving:
# - when moving right (east) vehicles use bottom lane (y + offset)
# - when moving left (west) vehicles use top lane (y - offset)
# - when moving down (south) vehicles use right lane (x + offset)
# - when moving up (north) vehicles use left lane (x - offset)
# ============================================

LANE_OFFSET = TILE // 4  # how far from tile center each lane sits

def tile_rect(tx, ty):
    return pygame.Rect(tx * TILE, ty * TILE, TILE, TILE)

def world_center(tx, ty):
    """Return tile center (base reference)."""
    return (tx * TILE + TILE // 2, ty * TILE + TILE // 2)

def lane_center_from_dir(cx, cy, dx, dy):
    """
    Given a current tile center (cx,cy) and a direction vector dx,dy
    to the next tile, return the correct lane center for right-side driving.
    dx,dy are differences in tile coordinates (next_tile - cur_tile).
    """
    base_x, base_y = world_center(cx, cy)
    if dx > 0:  # moving right (east)
        return base_x + LANE_OFFSET, base_y + LANE_OFFSET  # bottom-right lane
    if dx < 0:  # moving left (west)
        return base_x - LANE_OFFSET, base_y - LANE_OFFSET  # top-left lane
    if dy > 0:  # moving down (south)
        return base_x - LANE_OFFSET, base_y + LANE_OFFSET  # bottom-right (right-lane)
    if dy < 0:  # moving up (north)
        return base_x + LANE_OFFSET, base_y - LANE_OFFSET  # top-left (left-lane)
    return base_x, base_y

def lane_center_for_exit(tile_from, tile_to):
    """Compute a lane center at tile_from given the next tile tile_to."""
    fx, fy = tile_from
    tx, ty = tile_to
    dx = tx - fx
    dy = ty - fy
    return lane_center_from_dir(fx, fy, dx, dy)

def lane_center_last(tile_from, tile_to):
    """
    When arriving at the last tile (the goal tile),
    return the lane center inside the goal tile that corresponds to the final approach direction.
    """
    # same as lane_center_for_exit but on the goal tile (tile_to)
    gx, gy = tile_to
    # compute approach direction (tile_to - tile_from)
    dx = gx - tile_from[0]
    dy = gy - tile_from[1]
    # For the final tile we want the lane center for the direction of movement INTO the tile:
    # invert sign and compute lane center in the goal tile according to where we are coming from.
    # If we came from left (dx > 0) then movement is to the right, so goal tile lane should be right-lane (bottom-right)
    return lane_center_from_dir(gx, gy, dx, dy)

def outside_spawn_point(first_tile, second_tile):
    """
    Create a spawn point slightly outside the first_tile, positioned
    so the car appears to come from off-map along the lane.
    """
    fx, fy = first_tile
    sx, sy = second_tile
    dx = sx - fx
    dy = sy - fy
    base_x, base_y = world_center(fx, fy)
    # spawn a step backwards opposite the movement direction
    step = TILE // 2  # how far outside to spawn
    if dx > 0:  # moving right -> spawn left of tile center along lane vector
        spawn_x = base_x - step
        spawn_y = base_y + LANE_OFFSET
    elif dx < 0:
        spawn_x = base_x + step
        spawn_y = base_y - LANE_OFFSET
    elif dy > 0:
        spawn_x = base_x + LANE_OFFSET
        spawn_y = base_y - step
    elif dy < 0:
        spawn_x = base_x - LANE_OFFSET
        spawn_y = base_y + step
    else:
        spawn_x, spawn_y = base_x, base_y
    return spawn_x, spawn_y

# ============================================
# BFS tile pathfinder (grid-based)
# returns list of tile coords [(x,y), ...]
# ============================================
def bfs_find_path(start, goal, grid):
    sx, sy = start
    gx, gy = goal
    ROWS = len(grid)
    COLS = len(grid[0])
    q = deque([(sx, sy)])
    parent = { (sx, sy): None }
    visited = { (sx, sy) }
    dirs = [(1,0), (-1,0), (0,1), (0,-1)]

    while q:
        cx, cy = q.popleft()
        if (cx, cy) == (gx, gy):
            break
        for dx, dy in dirs:
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < COLS and 0 <= ny < ROWS:
                if (nx, ny) not in visited and grid[ny][nx] != 0:
                    visited.add((nx, ny))
                    parent[(nx, ny)] = (cx, cy)
                    q.append((nx, ny))

    if (gx, gy) not in parent:
        return []

    path = []
    cur = (gx, gy)
    while cur is not None:
        path.append(cur)
        cur = parent[cur]
    path.reverse()
    return path

# ============================================
# Convert tile path to lane-aware world coordinates (polyline)
# returns list of (x,y) points in world coordinates
# ============================================
def tile_path_to_lane_points(tile_path):
    if not tile_path:
        return []

    OFFSET = TILE * 0.25      # lane offset
    CURVE_RADIUS = TILE * 0.30  # how tight the curve is (Option A)
    CURVE_STEPS = 8           # number of points in the curve

    points = []

    for i in range(len(tile_path)):
        x, y = tile_path[i]
        cx, cy = world_center(x, y)

        # Determine movement direction (dx, dy)
        if i < len(tile_path)-1:
            nx, ny = tile_path[i+1]
            dx = nx - x
            dy = ny - y
        else:
            px, py = tile_path[i-1]
            dx = x - px
            dy = y - py

        # Apply RIGHT-HAND lane offset
        if dx == 1:           # east →
            cy += OFFSET
        elif dx == -1:        # west ←
            cy -= OFFSET
        elif dy == 1:         # south ↓
            cx -= OFFSET
        elif dy == -1:        # north ↑
            cx += OFFSET

        # -----------------------------------------------------------
        # CHECK IF THIS IS A TURN (previous→this→next directions differ)
        # -----------------------------------------------------------
        if 0 < i < len(tile_path)-1:
            # directions
            px, py = tile_path[i-1]
            nx, ny = tile_path[i+1]

            dx1, dy1 = x - px, y - py
            dx2, dy2 = nx - x, ny - y

            # Is this tile a corner?
            turning = (dx1, dy1) != (dx2, dy2)

            if turning:
                # ====== GENERATE A BEZIER CURVE ======

                # Entry point (before turn)
                ex = cx - dx1 * CURVE_RADIUS
                ey = cy - dy1 * CURVE_RADIUS

                # Exit point (after turn)
                lx = cx + dx2 * CURVE_RADIUS
                ly = cy + dy2 * CURVE_RADIUS

                # Determine turn direction using 2D cross product
                # turn > 0 means LEFT turn, turn < 0 means RIGHT turn
                turn = dx1 * dy2 - dy1 * dx2

                # Perpendicular vector to incoming direction
                perp_x = -dy1
                perp_y = dx1

                # Shift curve entry/exit toward correct turn direction
                if turn > 0:  # LEFT turn
                    ex += perp_x * OFFSET
                    ey += perp_y * OFFSET
                    lx += perp_x * (OFFSET * 0.5)
                    ly += perp_y * (OFFSET * 0.5)
                else:  # RIGHT turn
                    ex -= perp_x * OFFSET
                    ey -= perp_y * OFFSET
                    lx -= perp_x * (OFFSET * 0.5)
                    ly -= perp_y * (OFFSET * 0.5)

                # Control points
                ctrl1 = (ex, ey)
                ctrl2 = (lx, ly)

                # Sample Bezier curve
                for t_i in range(CURVE_STEPS + 1):
                    t = t_i / CURVE_STEPS
                    # cubic bezier:
                    bx = (1-t)**3 * ex + 3*(1-t)**2*t * ctrl1[0] + 3*(1-t)*t**2 * ctrl2[0] + t**3 * lx
                    by = (1-t)**3 * ey + 3*(1-t)**2*t * ctrl1[1] + 3*(1-t)*t**2 * ctrl2[1] + t**3 * ly
                    points.append((bx, by))

                continue   # skip normal point append

        # Normal straight point:
        points.append((cx, cy))

    return points

# ============================================
# Extract portal tiles (value > 1) mapped by portal_id -> list of tile coords
# ============================================
def collect_portals(grid):
    portals = {}
    for y,row in enumerate(grid):
        for x,val in enumerate(row):
            if val and val > 1:
                portals.setdefault(val, []).append((x,y))
    return portals

PORTALS = collect_portals(ROAD_MAP)


# ============================================
# Traffic light class
# ============================================
class TrafficLight:
    def __init__(self, tile_pos, light_id, green_duration=4000, red_duration=4000, start_green=True):
        self.tile_pos = tile_pos      # (x, y) tile coordinates
        self.light_id = light_id      # matrix id
        self.green_duration = green_duration
        self.red_duration = red_duration
        self.timer = 0
        self.green = start_green
        self.controlled_tiles = [self.tile_pos]


        cx, cy = world_center(*tile_pos)
        self.stop_point = (cx, cy)

    def update(self, dt):
        self.timer += dt * 1000  # dt in seconds, convert to ms
        duration = self.green_duration if self.green else self.red_duration
        if self.timer >= duration:
            self.green = not self.green
            self.timer = 0

    def car_can_pass(self, car, car_dx, car_dy):
        """
        A car should stop ONLY for its own controlling light.
        All other lights must be ignored completely.
        """

        # 1) This light does NOT control this car → IGNORE IT
        if car.control_light is not self:
            return True

        # 2) Car already cleared its own traffic light → IGNORE IT
        if car.has_cleared_light:
            return True

        # 3) If car is not moving, don't let it pass (rare)
        if car_dx == 0 and car_dy == 0:
            return False

        # 4) Green → pass
        if self.green:
            return True

        # ================================
        # RED LIGHT → block only if car is APPROACHING the light
        # ================================

        lx, ly = self.stop_point  # FIXED HERE

        # Vector from car to light
        dx = lx - car.x
        dy = ly - car.y

        # A positive dot product means car is moving TOWARD the light
        approaching = (dx * car_dx + dy * car_dy) > 0

        if approaching:
            return False  # must stop on red
        else:
            return True  # allowed (moving away or parallel)

    def draw(self, surf):
        cx, cy = self.stop_point  # use stored point
        color = (0, 200, 0) if self.green else (200, 0, 0)
        pygame.draw.circle(surf, color, (cx, cy), 10)
        font = pygame.font.SysFont(None, 20)
        txt = font.render(str(self.light_id), True, WHITE)
        surf.blit(txt, (cx - 6, cy - 6))



TRAFFIC_LIGHTS = [
    # vertical pair (green first)
    TrafficLight((2, 2), light_id=7, start_green=True),
    TrafficLight((2, 4), light_id=7, start_green=True),
    # horizontal pair (red first)
    TrafficLight((1, 3), light_id=7, start_green=False),
    TrafficLight((3, 3), light_id=7, start_green=False),
]

# Assign controlled tiles (portals) to each traffic light
for tl in TRAFFIC_LIGHTS:
    if tl.tile_pos == (2,2):     # top vertical light
        tl.controlled_tiles = [(2,0)]
    elif tl.tile_pos == (2,4):   # bottom vertical light
        tl.controlled_tiles = [(2,6)]
    elif tl.tile_pos == (1,3):   # left horizontal light
        tl.controlled_tiles = [(0,3)]
    elif tl.tile_pos == (3,3):   # right horizontal light
        tl.controlled_tiles = [(4,3)]

PORTAL_IDS = list(PORTALS.keys())

# Flatten road tile list
road_tiles = [(x,y) for y in range(ROWS) for x in range(COLS) if ROAD_MAP[y][x] != 0]

def compute_spawn(start_tile, next_tile):
    """
    Computes the correct spawn point and angle for a car based on:
    - first movement direction
    - right-hand traffic lane offsets
    - spawning slightly outside the map
    """

    sx, sy = start_tile
    nx, ny = next_tile

    dir_x = nx - sx
    dir_y = ny - sy

    cx, cy = world_center(sx, sy)

    OFFSET = TILE * 0.25          # right-hand lane offset (you already use this)
    SPAWN_DISTANCE = TILE * 0.6    # how far outside the map to spawn the car

    # ------------------------------
    # EAST → : dx = 1
    # ------------------------------
    if dir_x == 1 and dir_y == 0:
        spawn_x = cx - SPAWN_DISTANCE
        spawn_y = cy + OFFSET
        angle = 0  # facing east

    # ------------------------------
    # WEST ← : dx = -1
    # ------------------------------
    elif dir_x == -1 and dir_y == 0:
        spawn_x = cx + SPAWN_DISTANCE
        spawn_y = cy - OFFSET
        angle = 180  # facing west

    # ------------------------------
    # SOUTH ↓ : dy = 1
    # ------------------------------
    elif dir_x == 0 and dir_y == 1:
        spawn_x = cx - OFFSET
        spawn_y = cy - SPAWN_DISTANCE
        angle = 90  # facing down

    # ------------------------------
    # NORTH ↑ : dy = -1
    # ------------------------------
    elif dir_x == 0 and dir_y == -1:
        spawn_x = cx + OFFSET
        spawn_y = cy + SPAWN_DISTANCE
        angle = 270  # facing up

    else:
        # should never happen, but safe default
        spawn_x, spawn_y = cx, cy
        angle = 0

    return spawn_x, spawn_y, angle

def rects_overlap(ax, ay, aw, ah, bx, by, bw, bh):
    """Axis-aligned bounding box collision."""
    return (ax < bx + bw and ax + aw > bx and
            ay < by + bh and ay + ah > by)

# ============================================
# Car class
# ============================================
class Car:
    def __init__(self, start_tile, goal_tile, color):
        self.start_tile = start_tile
        self.goal_tile = goal_tile
        self.color = color

        # NEW FIELDS (Step 1)
        self.control_light = self.assign_control_light(start_tile)
        self.has_cleared_light = False

        # Compute tile path (tile coordinates)
        tile_path = bfs_find_path(start_tile, goal_tile, ROAD_MAP)
        self.tile_path = tile_path

        # Convert to lane points
        self.path = tile_path_to_lane_points(tile_path)

        # If possible set a spawn point slightly outside the first tile so car 'enters'
        if len(tile_path) > 1:
            # NEW: correct spawn system for right-hand traffic
            self.x, self.y, self.angle = compute_spawn(tile_path[0], tile_path[1])
            self.target_index = 0
        else:
            cx, cy = world_center(*start_tile)
            self.x, self.y = cx, cy
            self.angle = 0
            self.target_index = 0

        self.max_speed = 110.0  # pixels/sec
        # Start at 50% of max speed (realistic spawn)
        self.speed = self.max_speed * 0.5
        # Store previous direction for turn detection
        self.prev_dir = (0, 0)
        self.accel = 220.0  # pixels/sec^2
        self.brake = 500.0
        self.angle = 0.0
        self.drag = 0.98
        self.safe_distance = 36.0
        self.reached = False
        self.width = 36
        self.height = 18

        # If path empty -> mark reached so spawner can remove or reassign
        if not self.path:
            self.reached = True

    def assign_control_light(self, start_tile):
        sx, sy = start_tile

        for tl in TRAFFIC_LIGHTS:
            if (sx, sy) in tl.controlled_tiles:  # each TL knows which tiles it controls
                return tl

        return None

    def update(self, dt, other_cars):
        if self.reached:
            return

        # --------------------------------------------------------
        # 1) Get current movement direction toward next waypoint
        # --------------------------------------------------------
        if self.target_index >= len(self.path):
            self.reached = True
            return

        tx, ty = self.path[self.target_index]
        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)

        if dist > 0.001:
            move_dx = dx / dist
            move_dy = dy / dist
        else:
            move_dx = move_dy = 0

        # lane direction (for traffic lights)
        dir_dx = 1 if move_dx > 0.1 else (-1 if move_dx < -0.1 else 0)
        dir_dy = 1 if move_dy > 0.1 else (-1 if move_dy < -0.1 else 0)

        # Detect 90° turns: direction changed from previous frame
        is_turn = (dir_dx, dir_dy) != self.prev_dir and self.prev_dir != (0, 0)
        # Update previous direction
        self.prev_dir = (dir_dx, dir_dy)

        # --------------------------------------------------------
        # 2) Traffic-light logic — REALISTIC CROSSROAD LOGIC
        # --------------------------------------------------------
        stop_for_light = False
        STOP_DISTANCE = 55  # distance before line

        for tl in TRAFFIC_LIGHTS:
            lx, ly = tl.stop_point
            vec_x = lx - self.x
            vec_y = ly - self.y
            dist_to_light = math.hypot(vec_x, vec_y)

            if dist_to_light < STOP_DISTANCE:
                projection = vec_x * move_dx + vec_y * move_dy
                if projection > 0:
                    if not tl.car_can_pass(self, dir_dx, dir_dy):
                        stop_for_light = True
                        break

        # --------------------------------------------------------
        # 2.5) Detect that we have passed our controlling traffic light
        # --------------------------------------------------------
        if self.control_light is not None and not self.has_cleared_light:
            lx, ly = self.control_light.stop_point

            # vector from light → car (reverse of above)
            vec_x = self.x - lx
            vec_y = self.y - ly

            # positive projection means car is now PAST the stop line
            passed_projection = vec_x * move_dx + vec_y * move_dy

            if passed_projection > 20:  # threshold so we don't trigger too early
                self.has_cleared_light = True

        # --------------------------------------------------------
        # 3) Collision avoidance
        # --------------------------------------------------------
        slow_factor = 1.0
        for other in other_cars:
            if other is self or other.reached:
                continue

            od = math.hypot(other.x - self.x, other.y - self.y)
            if od < self.safe_distance:
                slow_factor = 0.4

        # --------------------------------------------------------
        # 4) Speed control (smooth, constant, realistic)
        # --------------------------------------------------------

        # Base desired speed
        if stop_for_light:
            desired_speed = 0.0
        else:
            desired_speed = self.max_speed

        # Slow down only if turning
        if is_turn:
            desired_speed = min(desired_speed, self.max_speed * 0.45)

        # Smooth speed change (prevents oscillation)
        self.speed += (desired_speed - self.speed) * 0.12
        self.speed = max(0, min(self.speed, self.max_speed))

        # --------------------------------------------------------
        # 5) Steering toward target lane point
        # --------------------------------------------------------
        if dist > 0.001:
            target_angle = math.degrees(math.atan2(dy, dx))
            diff = (target_angle - self.angle + 540) % 360 - 180
            self.angle += diff * min(1, 6 * dt)

        # --------------------------------------------------------
        # 6) Move
        # --------------------------------------------------------
        rad = math.radians(self.angle)
        self.x += math.cos(rad) * self.speed * dt
        self.y += math.sin(rad) * self.speed * dt

        self.speed *= self.drag  # friction

        # --------------------------------------------------------
        # 7) Waypoint reached?
        # --------------------------------------------------------
        if dist < 8:
            self.target_index += 1
            if self.target_index >= len(self.path):
                self.reached = True

    def draw(self, surf):
        if self.reached:
            return
        should_stop_for_light = False
        # create rotated rectangle
        car_surf = pygame.Surface((self.width, self.height), pygame.SRCALPHA)
        car_surf.fill(self.color)
        # small triangle to indicate front
        pygame.draw.polygon(car_surf, (255,240,240),
                            [(self.width-6, self.height//2),
                             (self.width-16, 4),
                             (self.width-16, self.height-4)])
        rotated = pygame.transform.rotate(car_surf, -self.angle)
        rect = rotated.get_rect(center=(int(self.x), int(self.y)))
        surf.blit(rotated, rect)



# ============================================
# Spawner & manager
# ============================================
cars = []
last_spawn_time = 0

def spawn_car_random():
    # Choose start portal id and goal portal id (different)
    if len(PORTAL_IDS) < 2:
        return None
    tries = 0
    while tries < MAX_SPAWN_TRIES:
        start_id = random.choice(PORTAL_IDS)
        goal_id = random.choice(PORTAL_IDS)
        if goal_id == start_id:
            tries += 1
            continue
        # pick random tile from those portal id lists
        start_tile = random.choice(PORTALS[start_id])
        goal_tile = random.choice(PORTALS[goal_id])

        # find path
        tile_path = bfs_find_path(start_tile, goal_tile, ROAD_MAP)
        if tile_path:
            color = random.choice(CAR_COLORS)
            car = Car(start_tile, goal_tile, color)
            return car
        tries += 1
    return None

# ============================================
# Drawing utilities
# ============================================
def draw_map(surf):
    # tiles
    for y in range(ROWS):
        for x in range(COLS):
            val = ROAD_MAP[y][x]
            r = tile_rect(x, y)
            if val == 0:
                continue
            # draw tile background
            pygame.draw.rect(surf, ROAD_GRAY, r)
            # draw two-lane suggestion: split with thin center line
            cx, cy = world_center(x, y)
            # draw small lane lines (visual)
            # horizontal and vertical orientation detection by checking neighbors
            horiz = False
            vert = False
            if x+1 < COLS and ROAD_MAP[y][x+1] != 0:
                horiz = True
            if x-1 >= 0 and ROAD_MAP[y][x-1] != 0:
                horiz = True or horiz
            if y+1 < ROWS and ROAD_MAP[y+1][x] != 0:
                vert = True
            if y-1 >= 0 and ROAD_MAP[y-1][x] != 0:
                vert = True or vert

            # simple lane lines: draw two thin parallel lines to show lanes
            # horizontal or vertical: choose visually appropriate lines
            if horiz and not vert:
                # horizontal tile
                pygame.draw.line(surf, LANE_LINE, (x*TILE, cy - 6), (x*TILE+TILE, cy - 6), 2)
                pygame.draw.line(surf, LANE_LINE, (x*TILE, cy + 6), (x*TILE+TILE, cy + 6), 2)
            elif vert and not horiz:
                pygame.draw.line(surf, LANE_LINE, (cx - 6, y*TILE), (cx - 6, y*TILE+TILE), 2)
                pygame.draw.line(surf, LANE_LINE, (cx + 6, y*TILE), (cx + 6, y*TILE+TILE), 2)
            else:
                # crossroads or ambiguous: draw diagonal markers / center
                pygame.draw.line(surf, LANE_LINE, (x*TILE+8, y*TILE+8), (x*TILE+TILE-8, y*TILE+TILE-8), 2)
                pygame.draw.line(surf, LANE_LINE, (x*TILE+8, y*TILE+TILE-8), (x*TILE+TILE-8, y*TILE+8), 2)

            # portal visualization
            if val > 1:
                pygame.draw.rect(surf, PORTAL_COL, r.inflate(-TILE//4, -TILE//4), 0)
                # draw portal id
                font = pygame.font.SysFont(None, 20)
                txt = font.render(str(val), True, BLACK)
                surf.blit(txt, (x*TILE + 6, y*TILE + 6))

            # tile border
            pygame.draw.rect(surf, BLACK, r, 2)

def draw_debug_paths(surf, cars_list):
    # optional: draw each car's planned path (lane points)
    for car in cars_list:
        if not car.path:
            continue
        pts = [(int(x), int(y)) for (x,y) in car.path]
        if len(pts) >= 2:
            pygame.draw.lines(surf, (120,120,255), False, pts, 2)
        for p in pts:
            pygame.draw.circle(surf, (255,255,255), p, 3)

# ============================================
# Main loop
# ============================================
clock = pygame.time.Clock()
running = True
spawn_event_timer = 0

# Use pygame.time.get_ticks for deterministic spawn scheduling
last_spawn_time = pygame.time.get_ticks()

while running:
    dt_ms = clock.tick(FPS)
    dt = dt_ms / 1000.0

    for ev in pygame.event.get():
        if ev.type == pygame.QUIT:
            running = False
        elif ev.type == pygame.KEYDOWN:
            if ev.key == pygame.K_ESCAPE:
                running = False

    # spawn logic
    now = pygame.time.get_ticks()
    if len(cars) < MAX_ACTIVE_CARS and now - last_spawn_time >= SPAWN_INTERVAL_MS:
        car = spawn_car_random()
        if car:
            cars.append(car)
        last_spawn_time = now

    # update cars
    for c in cars:
        c.update(dt, cars)

    # remove reached cars (they exit at their portal)
    cars = [c for c in cars if not c.reached]

    # draw
    WIN.fill(BG)
    draw_map(WIN)

    # draw debug planned paths (toggle as needed)
    draw_debug_paths(WIN, cars)

    for c in cars:
        c.draw(WIN)

    # draw traffic lights
    for tl in TRAFFIC_LIGHTS:
        tl.update(dt)
        tl.draw(WIN)  # <--- you were missing this


    # HUD: number of active cars and portals
    hud_font = pygame.font.SysFont(None, 22)
    hud = hud_font.render(f"Cars: {len(cars)} / {MAX_ACTIVE_CARS}   Portals: {len(PORTAL_IDS)}", True, WHITE)
    WIN.blit(hud, (8, 8))

    pygame.display.flip()

pygame.quit()
