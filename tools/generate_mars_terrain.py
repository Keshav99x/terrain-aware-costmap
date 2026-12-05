#!/usr/bin/env python3
"""Generate deterministic Mars-like heightfield, texture, and rock assets.

The generated assets are project-owned and follow the DTM-plus-rock-population
architecture described by MarsSim without copying its ambiguously licensed
ROS 1 / Gazebo 8 assets.

Usage:
  python3 tools/generate_mars_terrain.py
      Regenerate the default world (seed 24032020) in the package, keeping
      the 13 hand-placed rocks. Output is byte-identical to earlier runs.
  python3 tools/generate_mars_terrain.py --seed 7 --output-dir output/worlds/seed_7
      Write a complete world (world.sdf, models/, terrain_metadata.json) for
      another seed; launch it with world_dir:=output/worlds/seed_7.
  --rocks golombek [--cfa 0.02]
      Replace the hand-placed rocks with a Golombek-distributed rock field
      (cumulative fractional area F(D) = k exp(-q(k) D), q = 1.79 + 0.152/k).
"""

from __future__ import annotations

import argparse
import json
import math
import re
import shutil
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter


ROOT = Path(__file__).resolve().parents[1]
MODEL_ROOT = ROOT / "src" / "costmap_research_bringup" / "models"
TERRAIN_ROOT = MODEL_ROOT / "mars_terrain"
ROCK_ROOT = MODEL_ROOT / "mars_rocks"
TEXTURE_ROOT = TERRAIN_ROOT / "materials" / "textures"
MESH_ROOT = ROCK_ROOT / "meshes"
WORLD_SDF = ROOT / "src" / "costmap_research_bringup" / "worlds" / "test_zone_world.sdf"

GRID_SIZE = 513
TEXTURE_SIZE = 1024
EXTENT_METRES = 18.0
MIN_HEIGHT_METRES = -0.50
MAX_HEIGHT_METRES = 0.70
DEFAULT_SEED = 24032020
SEED = DEFAULT_SEED
# TurtleBot 3 Waffle wheel bottoms sit 0.010 m below its model origin.
SPAWN_CLEARANCE_METRES = 0.02


def smoothstep(edge0: float, edge1: float, values: np.ndarray) -> np.ndarray:
    scaled = np.clip((values - edge0) / (edge1 - edge0), 0.0, 1.0)
    return scaled * scaled * (3.0 - 2.0 * scaled)


def octave_noise(rng: np.random.Generator, size: int) -> np.ndarray:
    noise = np.zeros((size, size), dtype=np.float64)
    amplitude_sum = 0.0
    for coarse_size, amplitude in ((7, 0.46), (13, 0.27), (27, 0.17), (55, 0.10)):
        coarse = rng.normal(0.0, 1.0, (coarse_size, coarse_size))
        coarse -= coarse.mean()
        coarse /= max(coarse.std(), 1.0e-9)
        source = Image.fromarray(np.float32(coarse), mode="F")
        resized = source.resize((size, size), Image.Resampling.BICUBIC)
        noise += amplitude * np.asarray(resized, dtype=np.float64)
        amplitude_sum += amplitude
    noise /= amplitude_sum
    return noise


def crater(x: np.ndarray, y: np.ndarray, cx: float, cy: float, radius: float,
           depth: float, rim_height: float) -> np.ndarray:
    radial = np.hypot(x - cx, y - cy)
    bowl = -depth * np.exp(-np.power(radial / (0.67 * radius), 4.0))
    rim = rim_height * np.exp(-np.square((radial - radius) / (0.16 * radius)))
    ejecta = 0.035 * np.exp(-np.square((radial - 1.35 * radius) / (0.42 * radius)))
    return bowl + rim + ejecta


def generate_heightfield() -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(SEED)
    axis = np.linspace(-EXTENT_METRES / 2.0, EXTENT_METRES / 2.0, GRID_SIZE)
    x, y = np.meshgrid(axis, axis)

    noise = octave_noise(rng, GRID_SIZE)
    height = 0.10 * noise
    height += 0.055 * np.sin(0.42 * x + 0.17 * y)
    height += 0.035 * np.sin(0.23 * x - 0.51 * y + 1.1)
    if SEED == DEFAULT_SEED:
        # Hand-designed layout of the original world (kept byte-identical).
        ridges = [(0.22, -3.6, 0.22, 1.25), (0.14, 3.8, -0.12, 1.7)]
        craters = [(3.0, 2.4, 1.35, 0.32, 0.17), (-4.2, -2.8, 1.75, 0.28, 0.14),
                   (5.5, -4.0, 0.85, 0.18, 0.10), (-5.8, 3.6, 0.70, 0.13, 0.08)]
    else:
        # Other seeds also move the large features, so seeds differ in layout
        # and not only in small-scale noise.
        layout = np.random.default_rng(SEED + 4)
        ridges = [(layout.uniform(0.10, 0.22), layout.uniform(-5.0, -2.5),
                   layout.uniform(-0.25, 0.25), layout.uniform(1.0, 1.8)),
                  (layout.uniform(0.10, 0.22), layout.uniform(2.5, 5.0),
                   layout.uniform(-0.25, 0.25), layout.uniform(1.0, 1.8))]
        craters = []
        while len(craters) < 4:
            cx, cy = layout.uniform(-7.0, 7.0, 2)
            radius = layout.uniform(0.7, 1.8)
            if math.hypot(cx, cy) > radius + 2.2 and all(
                    math.hypot(cx - c[0], cy - c[1]) > radius + c[2] + 0.5 for c in craters):
                craters.append((cx, cy, radius, layout.uniform(0.13, 0.32),
                                layout.uniform(0.08, 0.17)))
    for amplitude, offset, tilt, width in ridges:
        height += amplitude * np.exp(-np.square((y - offset - tilt * x) / width))

    for cx, cy, radius, depth, rim in craters:
        height += crater(x, y, cx, cy, radius, depth, rim)

    # Keep a stable landing zone around the origin while preserving roughness
    # directly ahead of the depth camera.
    distance_from_spawn = np.hypot(x, y)
    landing_blend = smoothstep(1.15, 1.75, distance_from_spawn)
    height *= landing_blend

    # A traversable but clearly measurable ridge, step, and rough patch occupy
    # the forward camera sector.
    height += 0.17 * np.exp(-np.square((x - 2.5) / 0.72)) * np.exp(-np.square(y / 1.9))
    step_window = smoothstep(1.45, 1.60, x) * (1.0 - smoothstep(2.15, 2.30, x))
    step_window *= 1.0 - smoothstep(0.55, 0.85, np.abs(y - 1.25))
    height += 0.12 * step_window

    height = np.clip(height, MIN_HEIGHT_METRES + 0.015, MAX_HEIGHT_METRES - 0.015)
    # Use an 8-bit grayscale heightmap that spans the full 0-255 range.
    # Gazebo Harmonic's DART collision path scales samples by the brightest
    # pixel and ignores <pos>, while Ogre2 rendering scales by 255 and applies
    # <pos>. A full-range image with no <pos> makes both paths identical.
    encoded = np.rint(
        255.0 * (height - height.min()) / (height.max() - height.min())
    ).astype(np.uint8)
    return height, encoded


def generate_textures(height: np.ndarray) -> tuple[Image.Image, Image.Image]:
    rng = np.random.default_rng(SEED + 1)
    height_image = Image.fromarray(np.float32(height), mode="F")
    height_large = np.asarray(
        height_image.resize((TEXTURE_SIZE, TEXTURE_SIZE), Image.Resampling.BICUBIC),
        dtype=np.float64,
    )
    fine = rng.normal(0.0, 1.0, (TEXTURE_SIZE, TEXTURE_SIZE))
    fine_image = Image.fromarray(np.uint8(np.clip(128 + 34 * fine, 0, 255)), mode="L")
    fine_blurred = np.asarray(fine_image.filter(ImageFilter.GaussianBlur(1.0)), dtype=np.float64)
    fine_blurred = (fine_blurred - 128.0) / 128.0

    gy, gx = np.gradient(height_large, EXTENT_METRES / (TEXTURE_SIZE - 1))
    slope = np.clip(np.hypot(gx, gy), 0.0, 0.8)
    light = np.clip(0.84 - 0.36 * gx + 0.22 * gy, 0.58, 1.12)
    normalized_height = np.clip(
        (height_large - MIN_HEIGHT_METRES) / (MAX_HEIGHT_METRES - MIN_HEIGHT_METRES),
        0.0,
        1.0,
    )

    red = 142 + 38 * normalized_height + 19 * fine_blurred - 22 * slope
    green = 72 + 24 * normalized_height + 10 * fine_blurred - 14 * slope
    blue = 44 + 15 * normalized_height + 6 * fine_blurred - 10 * slope
    diffuse = np.stack((red, green, blue), axis=-1) * light[..., None]
    diffuse = Image.fromarray(np.uint8(np.clip(diffuse, 0, 255)), mode="RGB")

    normal_strength = 1.9
    nx = -gx * normal_strength
    ny = -gy * normal_strength
    nz = np.ones_like(nx)
    length = np.sqrt(nx * nx + ny * ny + nz * nz)
    normals = np.stack((nx / length, ny / length, nz / length), axis=-1)
    normal_map = Image.fromarray(
        np.uint8(np.clip((normals * 0.5 + 0.5) * 255.0, 0, 255)), mode="RGB"
    )
    return diffuse, normal_map


def generate_rock_obj(path: Path) -> None:
    rng = np.random.default_rng(SEED + 2)
    rings = 8
    segments = 14
    vertices: list[tuple[float, float, float]] = []

    vertices.append((0.0, 0.0, 0.58))
    for ring in range(1, rings):
        phi = math.pi * ring / rings
        for segment in range(segments):
            theta = 2.0 * math.pi * segment / segments
            irregularity = 1.0 + rng.uniform(-0.11, 0.11)
            x = irregularity * math.sin(phi) * math.cos(theta)
            y = 0.82 * irregularity * math.sin(phi) * math.sin(theta)
            z = 0.62 * irregularity * math.cos(phi)
            vertices.append((x, y, z))
    vertices.append((0.0, 0.0, -0.50))

    faces: list[tuple[int, int, int]] = []
    top = 1
    bottom = len(vertices)
    for segment in range(segments):
        current = 2 + segment
        nxt = 2 + (segment + 1) % segments
        faces.append((top, current, nxt))
    for ring in range(rings - 2):
        first = 2 + ring * segments
        next_first = first + segments
        for segment in range(segments):
            a = first + segment
            b = first + (segment + 1) % segments
            c = next_first + segment
            d = next_first + (segment + 1) % segments
            faces.append((a, c, b))
            faces.append((b, c, d))
    last_ring = 2 + (rings - 2) * segments
    for segment in range(segments):
        current = last_ring + segment
        nxt = last_ring + (segment + 1) % segments
        faces.append((current, bottom, nxt))

    normals: list[tuple[float, float, float]] = []
    for x, y, z in vertices:
        nx, ny, nz = x, y / 0.82, z / 0.62
        length = max(math.sqrt(nx * nx + ny * ny + nz * nz), 1.0e-9)
        normals.append((nx / length, ny / length, nz / length))

    lines = ["# Deterministic low-poly Mars rock generated by Costmap project"]
    lines.extend(f"v {x:.7f} {y:.7f} {z:.7f}" for x, y, z in vertices)
    lines.extend(f"vn {x:.7f} {y:.7f} {z:.7f}" for x, y, z in normals)
    lines.extend(f"f {a}//{a} {b}//{b} {c}//{c}" for a, b, c in faces)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def golombek_rocks(height: np.ndarray, cfa: float, min_diameter: float,
                   max_diameter: float, keep_clear: float) -> list[dict]:
    """Rock population from the Golombek & Rapp (1997) model used by MarsSim.

    Cumulative fractional area covered by rocks of diameter >= D is
    F(D) = k exp(-q D) with q = 1.79 + 0.152 / k. Rocks per diameter bin:
    n = S (F(D_i) - F(D_i+1)) / (pi (D_mid / 2)^2). Rocks are placed
    uniformly, away from the spawn area, and partly buried.
    """
    rng = np.random.default_rng(SEED + 3)
    q = 1.79 + 0.152 / cfa
    area = EXTENT_METRES * EXTENT_METRES
    edges = np.arange(min_diameter, max_diameter + 1e-9, 0.05)
    rocks = []
    for low, high in zip(edges[:-1], edges[1:]):
        fraction = cfa * (math.exp(-q * low) - math.exp(-q * high))
        mid = 0.5 * (low + high)
        expected = area * fraction / (math.pi * (mid / 2.0) ** 2)
        for _ in range(rng.poisson(expected)):
            diameter = rng.uniform(low, high)
            while True:
                x, y = rng.uniform(-EXTENT_METRES / 2 + 0.5, EXTENT_METRES / 2 - 0.5, 2)
                if math.hypot(x, y) > keep_clear:
                    break
            # World y is the generator's y mirrored (image row 0 is +y in Gazebo).
            row = int(round((EXTENT_METRES / 2 - y) / EXTENT_METRES * (GRID_SIZE - 1)))
            col = int(round((x + EXTENT_METRES / 2) / EXTENT_METRES * (GRID_SIZE - 1)))
            scale = diameter / 2.0
            rocks.append({
                "x": float(x), "y": float(y), "diameter": float(diameter),
                # Mesh spans z -0.50..0.58 at unit scale; bury about 40 %.
                "z": float(height[row, col] + 0.10 * scale * 0.85),
                "scale": (scale, 0.85 * scale, 0.85 * scale),
                "rpy": tuple(float(v) for v in rng.uniform(-0.15, 0.15, 2)) + (
                    float(rng.uniform(-math.pi, math.pi)),),
                "shade": float(rng.uniform(-0.04, 0.04)),
            })
    return rocks


def write_rock_sdf(path: Path, rocks: list[dict]) -> None:
    lines = ['<?xml version="1.0"?>', '<sdf version="1.9">', '  <model name="mars_rocks">',
             "    <static>true</static>", '    <link name="rock_field_link">']
    for index, rock in enumerate(rocks, start=1):
        pose = (f"{rock['x']:.3f} {rock['y']:.3f} {rock['z']:.3f} "
                + " ".join(f"{v:.3f}" for v in rock["rpy"]))
        scale = " ".join(f"{v:.3f}" for v in rock["scale"])
        geometry = (f"<geometry><mesh><uri>model://mars_rocks/meshes/mars_rock.obj</uri>"
                    f"<scale>{scale}</scale></mesh></geometry>")
        a, d = 0.30 + rock["shade"], 0.46 + rock["shade"]
        lines += [
            f'      <collision name="rock_{index:03d}_collision">',
            f"        <pose>{pose}</pose>", f"        {geometry}", "      </collision>",
            f'      <visual name="rock_{index:03d}_visual">',
            f"        <pose>{pose}</pose>", f"        {geometry}",
            f"        <material><ambient>{a:.2f} {0.4 * a:.2f} {0.23 * a:.2f} 1</ambient>"
            f"<diffuse>{d:.2f} {0.43 * d:.2f} {0.24 * d:.2f} 1</diffuse></material>",
            "      </visual>"]
    lines += ["    </link>", "  </model>", "</sdf>"]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def sync_sdf(span: float, world_z_offset: float, terrain_root: Path, world_sdf: Path) -> None:
    """Keep the terrain size and rock-field offset consistent with the image."""
    terrain_sdf = terrain_root / "model.sdf"
    text = terrain_sdf.read_text(encoding="utf-8")
    text, count = re.subn(
        r"<size>18 18 [0-9.]+</size>",
        f"<size>{EXTENT_METRES:g} {EXTENT_METRES:g} {span:.4f}</size>",
        text,
    )
    if count != 2:
        raise RuntimeError(f"Expected 2 heightmap <size> tags in {terrain_sdf}, found {count}")
    terrain_sdf.write_text(text, encoding="utf-8")

    text = world_sdf.read_text(encoding="utf-8")
    text, count = re.subn(
        r"(<name>mars_boulder_field</name>\s*<pose>)0 0 [-0-9.]+( 0 0 0</pose>)",
        rf"\g<1>0 0 {world_z_offset:.4f}\g<2>",
        text,
    )
    if count != 1:
        raise RuntimeError(f"Expected the mars_boulder_field pose in {world_sdf}, found {count}")
    world_sdf.write_text(text, encoding="utf-8")


def main() -> None:
    global SEED
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--seed", type=int, default=SEED)
    parser.add_argument("--output-dir", type=Path, default=None,
                        help="write a standalone world here instead of the package")
    parser.add_argument("--rocks", choices=("hand", "golombek"), default=None,
                        help="hand: keep the 13 hand-placed rocks (default for the "
                        "default seed); golombek: generated rock field")
    parser.add_argument("--cfa", type=float, default=0.02,
                        help="Golombek cumulative fractional area k (default 0.02)")
    parser.add_argument("--min-rock", type=float, default=0.15, help="metres")
    parser.add_argument("--max-rock", type=float, default=0.60, help="metres")
    args = parser.parse_args()
    SEED = args.seed
    rocks_mode = args.rocks or ("hand" if args.output_dir is None else "golombek")

    if args.output_dir is None:
        terrain_root, rock_root, world_sdf = TERRAIN_ROOT, ROCK_ROOT, WORLD_SDF
    else:
        out = args.output_dir.resolve()
        terrain_root = out / "models" / "mars_terrain"
        rock_root = out / "models" / "mars_rocks"
        world_sdf = out / "world.sdf"
        for source, target in ((TERRAIN_ROOT, terrain_root), (ROCK_ROOT, rock_root)):
            target.mkdir(parents=True, exist_ok=True)
            for name in ("model.sdf", "model.config"):
                shutil.copyfile(source / name, target / name)
        shutil.copyfile(WORLD_SDF, world_sdf)
    texture_root = terrain_root / "materials" / "textures"
    mesh_root = rock_root / "meshes"
    texture_root.mkdir(parents=True, exist_ok=True)
    mesh_root.mkdir(parents=True, exist_ok=True)

    height, encoded = generate_heightfield()
    diffuse, normal = generate_textures(height)

    Image.fromarray(encoded).save(texture_root / "mars_heightmap.png")
    diffuse.save(texture_root / "mars_diffuse.png", optimize=True)
    normal.save(texture_root / "mars_normal.png", optimize=True)
    generate_rock_obj(mesh_root / "mars_rock.obj")

    rocks = []
    if rocks_mode == "golombek":
        rocks = golombek_rocks(height, args.cfa, args.min_rock, args.max_rock, keep_clear=1.5)
        write_rock_sdf(rock_root / "model.sdf", rocks)

    # The heightfield occupies world z in [0, span]; everything authored in
    # design heights (rocks) is shifted up by world_z_offset.
    span = float(height.max() - height.min())
    world_z_offset = -float(height.min())
    ground_at_origin = span * float(encoded[GRID_SIZE // 2, GRID_SIZE // 2]) / 255.0
    sync_sdf(span, world_z_offset, terrain_root, world_sdf)

    metadata = {
        "seed": SEED,
        "grid_size": GRID_SIZE,
        "heightmap_bit_depth": 8,
        "height_resolution_metres": span / 255.0,
        "extent_metres": EXTENT_METRES,
        "minimum_height_metres": float(height.min()),
        "maximum_height_metres": float(height.max()),
        "sdf_height_span_metres": span,
        "world_z_offset_metres": world_z_offset,
        "ground_height_at_origin_metres": ground_at_origin,
        "spawn_z_metres": ground_at_origin + SPAWN_CLEARANCE_METRES,
        "architecture_reference": "MorpheusPD/MarsSim DTM plus rock populations",
        "asset_provenance": "Generated by this project; no upstream asset files copied",
    }
    if rocks_mode == "golombek":
        metadata["rocks"] = {"model": "golombek", "cfa": args.cfa, "count": len(rocks),
                             "diameter_range_metres": [args.min_rock, args.max_rock]}
    (terrain_root / "terrain_metadata.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
