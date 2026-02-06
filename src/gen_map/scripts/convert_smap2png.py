#!/usr/bin/env python3
import json
import numpy as np
import matplotlib.pyplot as plt

# Đọc file testmap.smap
try:
    with open('/home/sangmeiko/SEER_ws_camel_1000/src/gen_map/maps/map_mkac/test_sac_update.smap', 'r') as file:
        data = json.load(file)
except FileNotFoundError:
    print("Lỗi: Không tìm thấy file testmap.smap. Vui lòng kiểm tra đường dẫn.")
    exit(1)
except json.JSONDecodeError:
    print("Lỗi: File testmap.smap không đúng định dạng JSON.")
    exit(1)

# Kiểm tra cấu trúc
if 'header' not in data or 'normalPosList' not in data:
    print("Lỗi: File thiếu 'header' hoặc 'normalPosList'.")
    exit(1)

header = data['header']
min_x = header['minPos']['x']
min_y = header['minPos']['y']
max_x = header['maxPos']['x']
max_y = header['maxPos']['y']
# res = header['resolution']
res = 0.04

# Tính kích thước grid (thêm 1 để bao quát đầy đủ)
width = int((max_x - min_x) / res) + 1
height = int((max_y - min_y) / res) + 1

# Tạo grid mặc định là unknown (205 - xám)
grid = np.full((height, width), 205, dtype=np.uint8)

# Đánh dấu occupied (0 - đen) tại các điểm trong normalPosList
for point in data['normalPosList']:
    try:
        px = int((point['x'] - min_x) / res)
        py = int((point['y'] - min_y) / res)
        if 0 <= px < width and 0 <= py < height:
            grid[py, px] = 0  # occupied
    except KeyError as e:
        print(f"Lỗi: Điểm {point} thiếu khóa {e}. Bỏ qua.")
        continue

# Flip y-axis để origin ở dưới trái (giống chuẩn ROS/GMapping map)
grid = np.flipud(grid)

# Lưu thành PNG grayscale (giống PGM export từ GMapping)
plt.imsave('test_sac_update.png', grid, cmap='gray', vmin=0, vmax=255)
