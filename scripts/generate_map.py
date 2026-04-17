#!/usr/bin/env python3
"""
generate_map.py - 生成工厂环境的 2D 栅格地图

功能点 1: 环境地图构建功能
  - 生成 2D 栅格地图并保存
  - 支持地图编辑与加载
"""

import struct
import os


def generate_factory_map(output_dir):
    """
    生成工厂环境栅格地图

    地图参数:
      - 分辨率: 0.05 m/pixel
      - 尺寸: 15m x 13m (300 x 260 像素)
      - 原点: (-5.0, -5.0, 0.0)
      - 阈值: occupied > 0.65, free < 0.25
    """
    resolution = 0.05
    width = 300   # 15m / 0.05
    height = 260  # 13m / 0.05
    origin_x = -5.0
    origin_y = -5.0

    # 初始化地图 (128 = unknown, 255 = free, 0 = occupied)
    grid = [[128 for _ in range(width)] for _ in range(height)]

    def world_to_pixel(wx, wy):
        px = int((wx - origin_x) / resolution)
        py = int((wy - origin_y) / resolution)
        return px, py

    def draw_line(grid, x1, y1, x2, y2, value=0, thickness=2):
        """在栅格地图上画线"""
        px1, py1 = world_to_pixel(x1, y1)
        px2, py2 = world_to_pixel(x2, y2)

        # Bresenham 算法
        dx = abs(px2 - px1)
        dy = abs(py2 - py1)
        sx = 1 if px1 < px2 else -1
        sy = 1 if py1 < py2 else -1
        err = dx - dy

        while True:
            for t in range(-thickness, thickness + 1):
                for t2 in range(-thickness, thickness + 1):
                    nx, ny = px1 + t, py1 + t2
                    if 0 <= nx < width and 0 <= ny < height:
                        grid[ny][nx] = value

            if px1 == px2 and py1 == py2:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                px1 += sx
            if e2 < dx:
                err += dx
                py1 += sy

    def fill_rect(grid, x1, y1, x2, y2, value=0):
        """填充矩形区域"""
        px1, py1 = world_to_pixel(x1, y1)
        px2, py2 = world_to_pixel(x2, y2)
        for y in range(min(py1, py2), max(py1, py2) + 1):
            for x in range(min(px1, px2), max(px1, px2) + 1):
                if 0 <= x < width and 0 <= y < height:
                    grid[y][x] = value

    # ========== 外墙 ==========
    draw_line(grid, -5.0, -5.0, 10.0, -5.0, 0, 3)
    draw_line(grid, 10.0, -5.0, 10.0, 8.0, 0, 3)
    draw_line(grid, 10.0, 8.0, -5.0, 8.0, 0, 3)
    draw_line(grid, -5.0, 8.0, -5.0, -5.0, 0, 3)

    # ========== 内部区域墙壁 ==========
    # 生产线 A
    fill_rect(grid, -3.0, 3.0, 0.0, 5.0, 0)

    # 生产线 B
    fill_rect(grid, 2.0, 4.0, 5.0, 6.0, 0)

    # 仓库区
    fill_rect(grid, 5.0, -3.0, 8.0, 0.0, 0)

    # 质检台
    fill_rect(grid, 1.0, -3.0, 3.0, -1.0, 0)

    # 办公区
    fill_rect(grid, -3.0, -2.0, -1.0, 0.0, 0)

    # 设备柱
    fill_rect(grid, 1.5, 1.5, 2.0, 2.0, 0)

    # 传送带
    fill_rect(grid, -1.0, 0.5, 1.0, 1.0, 0)

    # ========== 将内部未知区域标记为 free ==========
    # 简单洪水填充从原点开始
    from collections import deque
    sx, sy = world_to_pixel(0.0, 0.0)
    queue = deque([(sx, sy)])
    visited = set()
    while queue:
        x, y = queue.popleft()
        if (x, y) in visited:
            continue
        if not (0 <= x < width and 0 <= y < height):
            continue
        if grid[y][x] != 128:
            continue
        visited.add((x, y))
        grid[y][x] = 254
        for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
            queue.append((x + dx, y + dy))

    # ========== 保存 PGM 文件 ==========
    pgm_path = os.path.join(output_dir, 'factory_map.pgm')
    with open(pgm_path, 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode())
        for row in grid:
            f.write(bytes(row))

    print(f'地图已生成: {pgm_path} ({width}x{height} pixels, resolution={resolution}m)')

    # ========== 保存 YAML 文件 ==========
    yaml_content = f"""# 工厂巡检机器人栅格地图
# 自动生成于 generate_map.py

image: factory_map.pgm
mode: trinary
resolution: {resolution}
origin: [{origin_x}, {origin_y}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
"""
    yaml_path = os.path.join(output_dir, 'factory_map.yaml')
    with open(yaml_path, 'w') as f:
        f.write(yaml_content)

    print(f'地图配置: {yaml_path}')

    return pgm_path, yaml_path


if __name__ == '__main__':
    import sys
    output_dir = sys.argv[1] if len(sys.argv) > 1 else '.'
    generate_factory_map(output_dir)
