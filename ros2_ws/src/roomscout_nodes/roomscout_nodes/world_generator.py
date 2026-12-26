import json
import math
import os
import random


WALL_THICKNESS = 0.15
WALL_HEIGHT = 1.60


def _box_xml(name, cx, cy, cz, sx, sy, sz, yaw, rgba, collide=True):
    r, g, b, a = rgba
    col_block = (
        f'<collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>'
        if collide
        else ''
    )
    return (
        f'    <model name="{name}"><static>true</static>'
        f'<pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.4f}</pose>'
        f'<link name="l">{col_block}'
        f'<visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
        f'<material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse></material>'
        f'</visual></link></model>'
    )


def _cyl_xml(name, cx, cy, cz, radius, length, rgba):
    r, g, b, a = rgba
    return (
        f'    <model name="{name}"><static>true</static>'
        f'<pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>'
        f'<link name="l">'
        f'<collision name="c"><geometry><cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder></geometry></collision>'
        f'<visual name="v"><geometry><cylinder><radius>{radius:.4f}</radius><length>{length:.4f}</length></cylinder></geometry>'
        f'<material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse></material>'
        f'</visual></link></model>'
    )


def _add_legged_table(models, gt_obs, keepout, prefix, cx, cy, sx, sy, top_z, leg_w, rgba_leg, rgba_top):
    """4 floor-reaching legs + high tabletop (>0.32 m so 0.20 m rover clears safely underneath)."""
    top_thick = 0.04
    leg_h = top_z - top_thick
    dx = sx / 2.0 - leg_w / 2.0 - 0.02
    dy = sy / 2.0 - leg_w / 2.0 - 0.02

    for idx, (ox, oy) in enumerate([(-dx, -dy), (-dx, dy), (dx, -dy), (dx, dy)]):
        lx, ly = cx + ox, cy + oy
        lname = f'{prefix}_leg_{idx}'
        models.append(_box_xml(lname, lx, ly, leg_h / 2.0, leg_w, leg_w, leg_h, 0.0, rgba_leg))
        gt_obs.append({
            'name': lname, 'category': 'wall_furniture', 'shape': 'box',
            'x': lx, 'y': ly, 'sx': leg_w, 'sy': leg_w, 'yaw': 0.0,
        })

    models.append(_box_xml(f'{prefix}_top', cx, cy, top_z - top_thick / 2.0, sx, sy, top_thick, 0.0, rgba_top))
    keepout.append((cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0))


def _room_outer_walls(models, gt_obs, width, height):
    t = WALL_THICKNESS
    h = WALL_HEIGHT
    rgba = (0.78, 0.78, 0.76, 1.0)
    walls = [
        ('wall_north', 0.0, height / 2.0 + t / 2.0, width + 2 * t, t),
        ('wall_south', 0.0, -(height / 2.0 + t / 2.0), width + 2 * t, t),
        ('wall_east', width / 2.0 + t / 2.0, 0.0, t, height),
        ('wall_west', -(width / 2.0 + t / 2.0), 0.0, t, height),
    ]
    for name, cx, cy, sx, sy in walls:
        models.append(_box_xml(name, cx, cy, h / 2.0, sx, sy, h, 0.0, rgba))
        gt_obs.append({
            'name': name, 'category': 'wall_furniture', 'shape': 'box',
            'x': cx, 'y': cy, 'sx': sx, 'sy': sy, 'yaw': 0.0,
        })


def _add_solid_furniture(models, gt_obs, keepout, name, cx, cy, sx, sy, sz, yaw, rgba):
    models.append(_box_xml(name, cx, cy, sz / 2.0, sx, sy, sz, yaw, rgba))
    gt_obs.append({
        'name': name, 'category': 'wall_furniture', 'shape': 'box',
        'x': cx, 'y': cy, 'sx': sx, 'sy': sy, 'yaw': yaw,
    })
    keepout.append((cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0))


def _build_layout(world_name):
    models = []
    gt_obs = []
    keepout = []  # (xmin, ymin, xmax, ymax) zones where random floor items should not spawn

    if world_name == 'living_room':
        width, height = 5.0, 4.2
        spawn = (-1.80, 0.0, 0.0)
        obj_range = (4, 6)
        _room_outer_walls(models, gt_obs, width, height)

        # Interior partition wall with 0.95 m doorway (y in [-0.475, 0.475])
        _add_solid_furniture(models, gt_obs, keepout, 'doorway_wall_n', -1.10, 1.2875, 0.14, 1.625, WALL_HEIGHT, 0.0, (0.76, 0.76, 0.74, 1.0))
        _add_solid_furniture(models, gt_obs, keepout, 'doorway_wall_s', -1.10, -1.2875, 0.14, 1.625, WALL_HEIGHT, 0.0, (0.76, 0.76, 0.74, 1.0))
        keepout.append((-1.45, -0.55, -0.75, 0.55))  # Keep doorway clear

        # Sofa, coffee table, TV unit
        _add_solid_furniture(models, gt_obs, keepout, 'sofa', 0.75, 1.65, 1.85, 0.85, 0.78, 0.0, (0.28, 0.36, 0.48, 1.0))
        _add_legged_table(models, gt_obs, keepout, 'coffee_table', 0.75, 0.20, 1.00, 0.55, 0.38, 0.05, (0.45, 0.30, 0.18, 1.0), (0.55, 0.38, 0.22, 1.0))
        _add_solid_furniture(models, gt_obs, keepout, 'tv_unit', 0.75, -1.85, 1.50, 0.45, 0.55, 0.0, (0.22, 0.22, 0.24, 1.0))

    elif world_name == 'bedroom':
        width, height = 4.2, 3.8
        spawn = (-1.10, -1.10, 0.0)
        obj_range = (5, 8)
        _room_outer_walls(models, gt_obs, width, height)

        # Bed leaving exact 0.70 m gap to north wall (y=1.90 vs bed north face y=1.20)
        _add_solid_furniture(models, gt_obs, keepout, 'bed', -1.08, 0.50, 2.00, 1.40, 0.55, 0.0, (0.35, 0.48, 0.62, 1.0))
        keepout.append((-2.10, 1.15, 0.10, 1.90))  # Keep 70 cm bed-wall corridor navigable

        # Wardrobe, study table, chair
        _add_solid_furniture(models, gt_obs, keepout, 'wardrobe', 1.78, 1.10, 0.60, 1.50, 1.80, 0.0, (0.48, 0.34, 0.22, 1.0))
        _add_legged_table(models, gt_obs, keepout, 'study_table', 0.75, -1.58, 1.20, 0.60, 0.74, 0.05, (0.35, 0.25, 0.16, 1.0), (0.58, 0.44, 0.28, 1.0))
        _add_legged_table(models, gt_obs, keepout, 'study_chair', 0.75, -0.92, 0.44, 0.44, 0.45, 0.04, (0.25, 0.25, 0.28, 1.0), (0.30, 0.30, 0.34, 1.0))

    elif world_name == 'kitchen':
        width, height = 4.2, 3.4
        spawn = (-0.95, -0.95, 0.0)
        obj_range = (4, 6)
        _room_outer_walls(models, gt_obs, width, height)

        # Counters on north and west walls
        _add_solid_furniture(models, gt_obs, keepout, 'counter_north', 0.0, 1.40, 4.18, 0.60, 0.88, 0.0, (0.86, 0.85, 0.82, 1.0))
        _add_solid_furniture(models, gt_obs, keepout, 'counter_west', -1.80, -0.30, 0.60, 2.78, 0.88, 0.0, (0.86, 0.85, 0.82, 1.0))

        # Island leaving exact 0.90 m aisle to north counter (y=1.10 vs island north face y=0.20)
        _add_solid_furniture(models, gt_obs, keepout, 'kitchen_island', 0.35, -0.15, 1.50, 0.70, 0.88, 0.0, (0.52, 0.40, 0.30, 1.0))
        keepout.append((-0.60, 0.15, 1.30, 1.15))  # Keep 90 cm aisle clear

        # Stools with thin legs
        _add_legged_table(models, gt_obs, keepout, 'stool_1', -0.05, -0.82, 0.34, 0.34, 0.62, 0.035, (0.20, 0.20, 0.22, 1.0), (0.65, 0.32, 0.22, 1.0))
        _add_legged_table(models, gt_obs, keepout, 'stool_2', 0.75, -0.82, 0.34, 0.34, 0.62, 0.035, (0.20, 0.20, 0.22, 1.0), (0.65, 0.32, 0.22, 1.0))

    elif world_name == 'baby_room':
        width, height = 3.8, 3.4
        spawn = (-1.15, -0.95, 0.0)
        obj_range = (10, 15)
        _room_outer_walls(models, gt_obs, width, height)

        # Crib, toy shelf, flat drivable play mat (visual only so rover drives over safely)
        _add_solid_furniture(models, gt_obs, keepout, 'crib', -1.20, 1.28, 1.30, 0.75, 0.95, 0.0, (0.92, 0.90, 0.85, 1.0))
        _add_solid_furniture(models, gt_obs, keepout, 'toy_shelf', 1.68, 0.0, 0.40, 1.40, 1.00, 0.0, (0.76, 0.58, 0.36, 1.0))
        models.append(_box_xml('play_mat', -0.05, -0.10, 0.002, 1.40, 1.10, 0.004, 0.0, (0.92, 0.78, 0.42, 1.0), collide=False))

    else:
        raise ValueError(f'Unknown world "{world_name}". Choose: living_room, bedroom, kitchen, baby_room')

    return width, height, spawn, obj_range, models, gt_obs, keepout


def _spawn_seeded_objects(rng, width, height, spawn, obj_range, models, gt_obs, keepout):
    """Spawn random loose floor objects strictly >= 0.25 m tall (> LiDAR 0.182 m + 0.05 m)."""
    catalog = [
        ('bottle', 'cylinder', (0.055, 0.28), (0.15, 0.65, 0.85, 1.0)),
        ('toy_block', 'box', (0.14, 0.14, 0.26), (0.90, 0.25, 0.25, 1.0)),
        ('book_stack', 'box', (0.20, 0.15, 0.26), (0.20, 0.65, 0.35, 1.0)),
        ('shoe_box', 'box', (0.22, 0.12, 0.25), (0.60, 0.35, 0.18, 1.0)),
        ('plush_bucket', 'cylinder', (0.085, 0.30), (0.85, 0.65, 0.15, 1.0)),
        ('toy_tower', 'box', (0.13, 0.13, 0.32), (0.68, 0.28, 0.78, 1.0)),
    ]

    count = rng.randint(obj_range[0], obj_range[1])
    placed = []  # (x, y, radius)
    margin_wall = 0.28
    spawn_clear = 0.68

    for idx in range(count):
        label, shape, dims, rgba = rng.choice(catalog)
        if shape == 'cylinder':
            rad, h = dims
            footprint_r = rad
        else:
            sx, sy, h = dims
            footprint_r = 0.5 * math.hypot(sx, sy)

        ok = False
        for _ in range(300):
            x = rng.uniform(-width / 2.0 + margin_wall, width / 2.0 - margin_wall)
            y = rng.uniform(-height / 2.0 + margin_wall, height / 2.0 - margin_wall)

            # Keep clear of robot start pose
            if math.hypot(x - spawn[0], y - spawn[1]) < spawn_clear + footprint_r:
                continue

            # Keep clear of fixed furniture and designated corridors
            blocked = False
            for (x0, y0, x1, y1) in keepout:
                pad = footprint_r + 0.16
                if (x0 - pad) <= x <= (x1 + pad) and (y0 - pad) <= y <= (y1 + pad):
                    blocked = True
                    break
            if blocked:
                continue

            # Keep clear of previously spawned floor objects
            min_sep = 0.22 if obj_range[1] >= 10 else 0.38
            if any(math.hypot(x - px, y - py) < (footprint_r + pr + min_sep) for (px, py, pr) in placed):
                continue

            ok = True
            break

        if not ok:
            continue

        yaw = rng.uniform(-math.pi, math.pi)
        name = f'floor_{label}_{idx}'
        if shape == 'cylinder':
            models.append(_cyl_xml(name, x, y, h / 2.0, dims[0], h, rgba))
            gt_obs.append({
                'name': name, 'category': 'foreign_object', 'shape': 'cylinder',
                'x': x, 'y': y, 'radius': dims[0],
            })
        else:
            models.append(_box_xml(name, x, y, h / 2.0, dims[0], dims[1], h, yaw, rgba))
            gt_obs.append({
                'name': name, 'category': 'foreign_object', 'shape': 'box',
                'x': x, 'y': y, 'sx': dims[0], 'sy': dims[1], 'yaw': yaw,
            })
        placed.append((x, y, footprint_r))


def generate_world(world_name: str, seed: int, out_dir: str = '/tmp/roomscout_worlds'):
    os.makedirs(out_dir, exist_ok=True)
    rng = random.Random(int(seed))
    width, height, spawn, obj_range, models, gt_obs, keepout = _build_layout(world_name)
    _spawn_seeded_objects(rng, width, height, spawn, obj_range, models, gt_obs, keepout)

    sdf_content = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{world_name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.88 0.88 0.88 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>25 25</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>25 25</size></plane></geometry>
          <material><ambient>0.86 0.84 0.80 1</ambient><diffuse>0.86 0.84 0.80 1</diffuse></material>
        </visual>
      </link>
    </model>

{os.linesep.join(models)}
  </world>
</sdf>
"""

    sdf_path = os.path.join(out_dir, f'{world_name}_seed{seed}.sdf')
    gt_path = os.path.join(out_dir, f'{world_name}_seed{seed}_gt.json')

    with open(sdf_path, 'w', encoding='utf-8') as f:
        f.write(sdf_content)

    manifest = {
        'world': world_name,
        'seed': int(seed),
        'room_width': width,
        'room_height': height,
        'spawn': {'x': spawn[0], 'y': spawn[1], 'yaw': spawn[2]},
        'obstacles': gt_obs,
    }
    with open(gt_path, 'w', encoding='utf-8') as f:
        json.dump(manifest, f, indent=2)

    return sdf_path, gt_path, spawn