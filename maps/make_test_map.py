W, H, RES = 80, 50, 0.05          # 80 × 50 cells, 5 cm each → 4.0 m × 2.5 m
OX, OY = -2.0, -1.25

img = [[254] * W for _ in range(H)]
for r in range(H):
    for c in range(W):
        x = OX + (c + 0.5) * RES             # Day 24 formula: cell center
        y = OY + (H - 1 - r + 0.5) * RES
        border = r == 0 or r == H - 1 or c == 0 or c == W - 1
        wall = -0.05 <= x <= 0.05 and y < 0.75
        if border or wall:
            img[r][c] = 0

with open('test_map.pgm', 'wb') as f:
    f.write(f'P5\n{W} {H}\n255\n'.encode())
    for row in img:
        f.write(bytes(row))
print('test_map.pgm written')