from pathlib import Path

WIDTH = 622
HEIGHT = 863

output = Path("hazard_keepout.pgm")

# White = allowed, black = keepout
pixels = bytearray([255] * (WIDTH * HEIGHT))


def add_hazard(x1, y1, x2, y2):
    """Paint a rectangular hazardous region using image pixels."""
    for y in range(max(0, y1), min(HEIGHT, y2)):
        for x in range(max(0, x1), min(WIDTH, x2)):
            pixels[y * WIDTH + x] = 0


# Hazard 1: Left aisle
add_hazard(145, 415, 255, 790)

# Hazard 2: Middle aisle
add_hazard(290, 410, 405, 800)

# Hazard 3: Upper-right aisle
add_hazard(400, 195, 510, 450)

# Save the PGM mask
with output.open("wb") as f:
    f.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
    f.write(pixels)

print(f"Created {output}")
