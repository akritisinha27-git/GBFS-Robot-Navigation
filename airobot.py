
import pygame
import heapq
import sys

pygame.init()

# Window settings
WIDTH, HEIGHT = 900, 700
ROWS, COLS = 20, 20
CELL_SIZE = 27
GRID_X, GRID_Y = 30, 100

screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("AI Robot Navigation - GBFS")

clock = pygame.time.Clock()
font = pygame.font.SysFont("arial", 20)
small_font = pygame.font.SysFont("arial", 16)
title_font = pygame.font.SysFont("arial", 28, bold=True)

# Colors
WHITE = (245, 247, 250)
BLACK = (30, 35, 45)
GRAY = (205, 212, 220)
BLUE = (55, 130, 230)
GREEN = (50, 190, 110)
RED = (230, 75, 75)
YELLOW = (255, 205, 65)
LIGHT_BLUE = (190, 220, 255)
PURPLE = (175, 130, 230)

# Start and destination are (row, column)
START = (0, 0)
GOAL = (ROWS - 1, COLS - 1)

robot = START
obstacles = set()
explored = set()
path = []
animating = False
animation_index = 0
last_move_time = 0
status = "Click cells to place obstacles"


def heuristic(a, b):
    """Manhattan distance between two grid cells."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def get_neighbors(node):
    """Return valid neighboring cells."""
    row, col = node

    candidates = [
        (row - 1, col),
        (row + 1, col),
        (row, col - 1),
        (row, col + 1)
    ]

    return [
        cell for cell in candidates
        if 0 <= cell[0] < ROWS
        and 0 <= cell[1] < COLS
        and cell not in obstacles
    ]


def greedy_best_first_search(start, goal):
    """Find a route using GBFS."""

    priority_queue = []
    counter = 0

    heapq.heappush(
        priority_queue,
        (heuristic(start, goal), counter, start)
    )

    parent = {start: None}
    visited = {start}
    checked = set()

    while priority_queue:
        _, _, current = heapq.heappop(priority_queue)
        checked.add(current)

        if current == goal:
            result = []
            node = goal

            while node is not None:
                result.append(node)
                node = parent[node]

            result.reverse()
            return result, checked

        for neighbor in get_neighbors(current):
            if neighbor not in visited:
                visited.add(neighbor)
                parent[neighbor] = current
                counter += 1

                priority = heuristic(neighbor, goal)

                heapq.heappush(
                    priority_queue,
                    (priority, counter, neighbor)
                )

    return [], checked


def reset_search():
    global path, explored, animating, animation_index
    path = []
    explored = set()
    animating = False
    animation_index = 0


def find_path():
    global path, explored, robot, animating
    global animation_index, last_move_time, status

    reset_search()

    path, explored = greedy_best_first_search(robot, GOAL)

    if path:
        status = "AI found a route!"
        animating = True
        animation_index = 0
        last_move_time = pygame.time.get_ticks()
    else:
        status = "No route found! Remove some obstacles."


def draw_text(text, x, y, color=BLACK, font_type=font):
    image = font_type.render(text, True, color)
    screen.blit(image, (x, y))


def draw_button(text, x, y, width, height):
    rect = pygame.Rect(x, y, width, height)
    pygame.draw.rect(screen, BLUE, rect, border_radius=8)
    label = small_font.render(text, True, WHITE)
    screen.blit(label, label.get_rect(center=rect.center))
    return rect


def draw_grid():
    for row in range(ROWS):
        for col in range(COLS):
            cell = (row, col)

            x = GRID_X + col * CELL_SIZE
            y = GRID_Y + row * CELL_SIZE
            rect = pygame.Rect(
                x, y, CELL_SIZE, CELL_SIZE
            )

            color = WHITE

            if cell in explored:
                color = LIGHT_BLUE

            if cell in path:
                color = GREEN

            if cell in obstacles:
                color = BLACK

            if cell == START:
                color = PURPLE

            if cell == GOAL:
                color = RED

            if cell == robot:
                color = YELLOW

            pygame.draw.rect(screen, color, rect)
            pygame.draw.rect(screen, GRAY, rect, 1)

    # Draw a simple robot symbol
    cx = GRID_X + robot[1] * CELL_SIZE + CELL_SIZE // 2
    cy = GRID_Y + robot[0] * CELL_SIZE + CELL_SIZE // 2

    pygame.draw.circle(screen, BLACK, (cx, cy), 8)
    pygame.draw.circle(screen, YELLOW, (cx, cy), 5)


def draw_panel():
    panel_x = 600

    draw_text("AI ROBOT", panel_x, 110, BLUE, title_font)
    draw_text("Navigation Panel", panel_x, 145)

    draw_text("CONTROLS", panel_x, 200, BLACK)
    draw_text("Arrow keys: Move robot", panel_x, 235,
              BLACK, small_font)
    draw_text("Mouse: Add/remove walls", panel_x, 265,
              BLACK, small_font)
    draw_text("SPACE: Find AI route", panel_x, 295,
              BLACK, small_font)
    draw_text("R: Reset everything", panel_x, 325,
              BLACK, small_font)
    draw_text("C: Clear obstacles", panel_x, 355,
              BLACK, small_font)

    draw_text("STATISTICS", panel_x, 405, BLACK)

    length = len(path) - 1 if path else 0

    draw_text(
        f"Explored nodes: {len(explored)}",
        panel_x, 440, BLACK, small_font
    )
    draw_text(
        f"Path length: {length}",
        panel_x, 470, BLACK, small_font
    )
    draw_text(
        f"Obstacles: {len(obstacles)}",
        panel_x, 500, BLACK, small_font
    )

    draw_text("LEGEND", panel_x, 540, BLACK)

    legend = [
        (PURPLE, "Start"),
        (RED, "Destination"),
        (BLACK, "Obstacle"),
        (LIGHT_BLUE, "Explored"),
        (GREEN, "AI path"),
        (YELLOW, "Robot")
    ]

    for i, (color, label) in enumerate(legend):
        y = 570 + (i % 3) * 30
        x = panel_x + (i // 3) * 135

        pygame.draw.rect(
            screen, color,
            (x, y, 18, 18)
        )
        draw_text(label, x + 24, y, BLACK, small_font)


# Main loop
while True:
    screen.fill(WHITE)

    draw_text(
        "AI Robot Navigation using GBFS",
        30, 25, BLUE, title_font
    )

    draw_grid()
    draw_panel()

    draw_text(
        status, 30, 660, BLACK, small_font
    )

    pygame.display.flip()

    # Animate robot along the AI path
    if animating:
        now = pygame.time.get_ticks()

        if now - last_move_time >= 120:
            last_move_time = now
            animation_index += 1

            if animation_index < len(path):
                robot = path[animation_index]
            else:
                animating = False
                status = "Robot reached destination!"

    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            pygame.quit()
            sys.exit()

        if event.type == pygame.KEYDOWN:

            if event.key == pygame.K_ESCAPE:
                pygame.quit()
                sys.exit()

            if event.key == pygame.K_r:
                robot = START
                obstacles.clear()
                reset_search()
                status = "Board reset!"

            if event.key == pygame.K_c:
                obstacles.clear()
                reset_search()
                status = "Obstacles cleared!"

            if event.key == pygame.K_SPACE:
                find_path()

            if event.key in (
                pygame.K_UP,
                pygame.K_DOWN,
                pygame.K_LEFT,
                pygame.K_RIGHT
            ):
                if not animating:
                    dr, dc = 0, 0

                    if event.key == pygame.K_UP:
                        dr = -1
                    elif event.key == pygame.K_DOWN:
                        dr = 1
                    elif event.key == pygame.K_LEFT:
                        dc = -1
                    elif event.key == pygame.K_RIGHT:
                        dc = 1

                    new_pos = (
                        robot[0] + dr,
                        robot[1] + dc
                    )

                    if (
                        0 <= new_pos[0] < ROWS
                        and 0 <= new_pos[1] < COLS
                        and new_pos not in obstacles
                    ):
                        robot = new_pos
                        reset_search()
                        status = "Robot moved manually"

        if event.type == pygame.MOUSEBUTTONDOWN:
            if event.button == 1 and not animating:
                mx, my = event.pos

                # Check if the click is inside the grid
                if (
                    GRID_X <= mx < GRID_X + COLS * CELL_SIZE
                    and GRID_Y <= my < GRID_Y + ROWS * CELL_SIZE
                ):
                    col = (mx - GRID_X) // CELL_SIZE
                    row = (my - GRID_Y) // CELL_SIZE
                    cell = (row, col)

                    if cell != START and cell != GOAL:
                        if cell == robot:
                            status = "Cannot block the robot!"
                        elif cell in obstacles:
                            obstacles.remove(cell)
                            status = "Obstacle removed"
                        else:
                            obstacles.add(cell)
                            status = "Obstacle added"

                        reset_search()

    clock.tick(60)
