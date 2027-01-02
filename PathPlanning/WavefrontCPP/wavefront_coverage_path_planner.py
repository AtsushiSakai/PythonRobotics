"""
Distance/Path Transform Wavefront Coverage Path Planner

author: Todd Tang
paper: Planning paths of complete coverage of an unstructured environment
         by a mobile robot - Zelinsky et.al.
link: https://pinkwink.kr/attachment/cfile3.uf@1354654A4E8945BD13FE77.pdf
"""

import heapq
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
from scipy import ndimage

do_animation = True


def transform(
        grid_map, src, distance_type='chessboard',
        transform_type='path', alpha=0.01
):
    """transform

    calculating transform of transform_type from src
    in given distance_type

    :param grid_map: 2d binary map
    :param src: distance transform source
    :param distance_type: edge costs on the grid (chessboard or euclidean)
    :param transform_type: type of transform used
    :param alpha: nonnegative weight of the obstacle transform in path mode
    """

    n_rows, n_cols = grid_map.shape

    if n_rows == 0 or n_cols == 0:
        sys.exit('Empty grid_map.')

    inc_order = [[0, 1], [1, 1], [1, 0], [1, -1],
                 [0, -1], [-1, -1], [-1, 0], [-1, 1]]
    # Keep the original spelling working for existing examples.
    if distance_type == 'eculidean':
        distance_type = 'euclidean'
    if distance_type == 'chessboard':
        diagonal = 1.0
    elif distance_type == 'euclidean':
        diagonal = np.sqrt(2)
    else:
        sys.exit('Unsupported distance type.')

    obstacle_distance = np.zeros_like(grid_map, dtype=float)
    if transform_type == 'path':
        if alpha < 0:
            raise ValueError('alpha must be nonnegative')
        if np.any(grid_map):
            free = grid_map == 0
            if distance_type == 'euclidean':
                obstacle_distance = ndimage.distance_transform_edt(free)
            else:
                obstacle_distance = ndimage.distance_transform_cdt(
                    free, metric='chessboard')
    elif transform_type != 'distance':
        sys.exit('Unsupported transform type.')

    transform_matrix = np.full(grid_map.shape, np.inf)
    if grid_map[src[0], src[1]]:
        return transform_matrix

    # A route with more steps can cost less if it uses fewer diagonals.
    # Expand the lowest cost first, retaining the original penalty at (i, j).
    transform_matrix[src[0], src[1]] = 0
    frontier = [(0.0, src[0], src[1])]
    while frontier:
        cost, i, j = heapq.heappop(frontier)
        if cost > transform_matrix[i, j]:
            continue

        for di, dj in inc_order:
            ni, nj = i + di, j + dj
            if not (0 <= ni < n_rows and 0 <= nj < n_cols):
                continue
            if grid_map[ni, nj]:
                continue

            step = diagonal if di and dj else 1.0
            candidate = cost + step + alpha * obstacle_distance[i, j]
            if candidate < transform_matrix[ni, nj]:
                transform_matrix[ni, nj] = candidate
                heapq.heappush(frontier, (candidate, ni, nj))

    return transform_matrix


def get_search_order_increment(start, goal):
    if start[0] >= goal[0] and start[1] >= goal[1]:
        order = [[1, 0], [0, 1], [-1, 0], [0, -1],
                 [1, 1], [1, -1], [-1, 1], [-1, -1]]
    elif start[0] <= goal[0] and start[1] >= goal[1]:
        order = [[-1, 0], [0, 1], [1, 0], [0, -1],
                 [-1, 1], [-1, -1], [1, 1], [1, -1]]
    elif start[0] >= goal[0] and start[1] <= goal[1]:
        order = [[1, 0], [0, -1], [-1, 0], [0, 1],
                 [1, -1], [-1, -1], [1, 1], [-1, 1]]
    elif start[0] <= goal[0] and start[1] <= goal[1]:
        order = [[-1, 0], [0, -1], [0, 1], [1, 0],
                 [-1, -1], [-1, 1], [1, -1], [1, 1]]
    else:
        sys.exit('get_search_order_increment: cannot determine \
            start=>goal increment order')
    return order


def wavefront(transform_matrix, start, goal):
    """wavefront

    performing wavefront coverage path planning

    :param transform_matrix: the transform matrix
    :param start: start point of planning
    :param goal: goal point of planning
    """

    path = []
    n_rows, n_cols = transform_matrix.shape

    def is_valid_neighbor(g_i, g_j):
        is_i_valid_bounded = 0 <= g_i < n_rows
        is_j_valid_bounded = 0 <= g_j < n_cols
        if is_i_valid_bounded and is_j_valid_bounded:
            return not is_visited[g_i][g_j] and \
                   transform_matrix[g_i][g_j] != float('inf')
        return False

    inc_order = get_search_order_increment(start, goal)

    current_node = start
    is_visited = np.zeros_like(transform_matrix, dtype=bool)

    while current_node != goal:
        i, j = current_node
        path.append((i, j))
        is_visited[i][j] = True

        max_T = float('-inf')
        i_max = (-1, -1)
        i_last = 0
        for i_last in range(len(path)):
            current_node = path[-1 - i_last]  # get latest node in path
            for ci, cj in inc_order:
                ni, nj = current_node[0] + ci, current_node[1] + cj
                if is_valid_neighbor(ni, nj) and \
                        transform_matrix[ni][nj] > max_T:
                    i_max = (ni, nj)
                    max_T = transform_matrix[ni][nj]

            if i_max != (-1, -1):
                break

        if i_max == (-1, -1):
            break
        else:
            current_node = i_max
            if i_last != 0:
                print('backtracing to', current_node)
    path.append(goal)

    return path


def visualize_path(grid_map, start, goal, path):  # pragma: no cover
    oy, ox = start
    gy, gx = goal
    px, py = np.transpose(np.flipud(np.fliplr(path)))

    if not do_animation:
        plt.imshow(grid_map, cmap='Greys')
        plt.plot(ox, oy, "-xy")
        plt.plot(px, py, "-r")
        plt.plot(gx, gy, "-pg")
        plt.show()
    else:
        for ipx, ipy in zip(px, py):
            plt.cla()
            # for stopping simulation with the esc key.
            plt.gcf().canvas.mpl_connect(
                'key_release_event',
                lambda event: [exit(0) if event.key == 'escape' else None])
            plt.imshow(grid_map, cmap='Greys')
            plt.plot(ox, oy, "-xb")
            plt.plot(px, py, "-r")
            plt.plot(gx, gy, "-pg")
            plt.plot(ipx, ipy, "or")
            plt.axis("equal")
            plt.grid(True)
            plt.pause(0.1)


def main():
    dir_path = os.path.dirname(os.path.realpath(__file__))
    img = plt.imread(os.path.join(dir_path, 'map', 'test.png'))
    img = 1 - img  # revert pixel values

    start = (43, 0)
    goal = (0, 0)

    # distance transform wavefront
    DT = transform(img, goal, transform_type='distance')
    DT_path = wavefront(DT, start, goal)
    visualize_path(img, start, goal, DT_path)

    # path transform wavefront
    PT = transform(img, goal, transform_type='path', alpha=0.01)
    PT_path = wavefront(PT, start, goal)
    visualize_path(img, start, goal, PT_path)


if __name__ == "__main__":
    main()
