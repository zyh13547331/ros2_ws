#!/usr/bin/env python3
"""Task 3: 公寓世界生成物、布局存在性、门洞/净空/连通性断言（纯标准库）。"""
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, '..'))
SCRIPTS = os.path.join(SIM_ROOT, 'scripts')
WORLD = os.path.join(SIM_ROOT, 'world', 'cerberus_sim_apartment.world')
sys.path.insert(0, SCRIPTS)

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name
          + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def parse_pose(el):
    p = el.find('pose') if el is not None else None
    if p is None or not (p.text or '').strip():
        return [0.0] * 6
    vals = [float(x) for x in p.text.split()]
    while len(vals) < 6:
        vals.append(0.0)
    return vals


def parse_world(path):
    root = ET.parse(path).getroot()
    world = root.find('world')
    models = {}
    colliders = []
    for model in world.findall('model'):
        mname = model.get('name', '')
        mp = parse_pose(model)
        models[mname] = model
        for link in model.findall('link'):
            lp = parse_pose(link)
            yaw = mp[5] + lp[5]
            c, s = math.cos(mp[5]), math.sin(mp[5])
            lx = mp[0] + c * lp[0] - s * lp[1]
            ly = mp[1] + s * lp[0] + c * lp[1]
            lz = mp[2] + lp[2]
            for col in link.findall('collision'):
                geom = col.find('geometry')
                if geom is None:
                    continue
                box = geom.find('box')
                cyl = geom.find('cylinder')
                if box is not None:
                    sx, sy, sz = [float(v) for v in box.find('size').text.split()]
                    hx, hy = sx / 2.0, sy / 2.0
                    pts = []
                    for px, py in ((hx, hy), (hx, -hy), (-hx, hy), (-hx, -hy)):
                        pts.append((lx + math.cos(yaw) * px - math.sin(yaw) * py,
                                    ly + math.sin(yaw) * px + math.cos(yaw) * py))
                    minx = min(p[0] for p in pts)
                    maxx = max(p[0] for p in pts)
                    miny = min(p[1] for p in pts)
                    maxy = max(p[1] for p in pts)
                    minz, maxz = lz - sz / 2.0, lz + sz / 2.0
                elif cyl is not None:
                    r = float(cyl.find('radius').text)
                    h = float(cyl.find('length').text)
                    minx, maxx = lx - r, lx + r
                    miny, maxy = ly - r, ly + r
                    minz, maxz = lz - h / 2.0, lz + h / 2.0
                else:
                    continue
                aabb = {'model': mname, 'minx': minx, 'maxx': maxx,
                        'miny': miny, 'maxy': maxy, 'minz': minz, 'maxz': maxz}
                colliders.append(aabb)
    return models, colliders


def point_aabb_dist(x, y, a):
    dx = max(a['minx'] - x, 0.0, x - a['maxx'])
    dy = max(a['miny'] - y, 0.0, y - a['maxy'])
    return math.hypot(dx, dy)


def point_clearance(x, y, colliders):
    return min(point_aabb_dist(x, y, a) for a in colliders)


def rect_aabb_dist(rect, a):
    x0, x1, y0, y1 = rect
    dx = max(x0 - a['maxx'], a['minx'] - x1, 0.0)
    dy = max(y0 - a['maxy'], a['miny'] - y1, 0.0)
    return math.hypot(dx, dy)


def rect_clearance(rect, colliders):
    return min(rect_aabb_dist(rect, a) for a in colliders)


def inside(x, y, a, eps=1e-6):
    return (a['minx'] - eps <= x <= a['maxx'] + eps
            and a['miny'] - eps <= y <= a['maxy'] + eps)


def segment_clearance(p0, p1, colliders, step=0.1):
    length = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    n = max(1, int(math.ceil(length / step)))
    worst = 1e9
    worst_pt = None
    for i in range(n + 1):
        t = i / n
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        d = point_clearance(x, y, colliders)
        if d < worst:
            worst = d
            worst_pt = (round(x, 3), round(y, 3))
    return worst, worst_pt


def main():
    check('world_file_exists', os.path.isfile(WORLD), WORLD)
    if not os.path.isfile(WORLD):
        print('RESULT: FAIL ->', ', '.join(FAILS))
        return 1

    models, colliders = parse_world(WORLD)
    names = set(models)
    check('has_colliders', len(colliders) > 20, len(colliders))

    outer = ['wall_north', 'wall_south', 'wall_east', 'wall_west']
    inner = ['wall_living_kitchen_s', 'wall_living_kitchen_n',
             'wall_south_north_w', 'wall_south_north_m',
             'wall_south_north_e', 'wall_bed_bath']
    wall_names = outer + inner
    check('wall_models_exist', all(n in names for n in wall_names),
          [n for n in wall_names if n not in names])
    wall_cols = [a for a in colliders if a['model'] in wall_names]
    bad_h = []
    for n in wall_names:
        cs = [a for a in wall_cols if a['model'] == n]
        if not cs:
            bad_h.append((n, 'no_collision'))
            continue
        zmin = min(a['minz'] for a in cs)
        zmax = max(a['maxz'] for a in cs)
        if abs(zmin) > 1e-3 or abs((zmax - zmin) - 2.2) > 1e-3:
            bad_h.append((n, round(zmin, 3), round(zmax - zmin, 3)))
    check('wall_height_2_2', not bad_h, bad_h)

    floors = ['floor_living', 'floor_kitchen', 'floor_bedroom', 'floor_bath']
    check('floor_models_exist', all(n in names for n in floors),
          [n for n in floors if n not in names])
    check('floors_visual_only',
          all(not any(a['model'] == n for a in colliders) for n in floors))
    furniture = [
        'sofa', 'coffee_table', 'rug_living', 'tv_cabinet', 'tv',
        'bookshelf', 'floor_lamp', 'plant', 'kitchen_counter', 'fridge',
        'dining_table', 'chair_n1', 'chair_n2', 'chair_s1', 'chair_s2',
        'bed', 'nightstand', 'wardrobe', 'rug_bedroom', 'toilet_tank',
        'toilet_bowl', 'vanity', 'mirror', 'shower_tray', 'shower_glass_w',
        'shower_glass_s', 'washer',
    ]
    missing = [n for n in furniture if n not in names]
    check('furniture_models_exist', not missing, missing)
    check('rugs_visual_only',
          all(not any(a['model'] == n for a in colliders)
              for n in ('rug_living', 'rug_bedroom')))

    # 门洞宽度（由墙体 AABB 推出）
    lk = sorted(a['miny'] for a in wall_cols
                if a['model'] in ('wall_living_kitchen_s', 'wall_living_kitchen_n'))
    lk_maxs = sorted(a['maxy'] for a in wall_cols
                     if a['model'] in ('wall_living_kitchen_s', 'wall_living_kitchen_n'))
    # 下方墙 maxy=-0.6，上方墙 miny=0.6
    door_lk = None
    if len(lk) >= 2:
        segs = sorted((a['miny'], a['maxy']) for a in wall_cols
                      if a['model'] in ('wall_living_kitchen_s', 'wall_living_kitchen_n'))
        door_lk = segs[1][0] - segs[0][1]
    horiz = sorted((a['minx'], a['maxx']) for a in wall_cols
                   if a['model'] in ('wall_south_north_w', 'wall_south_north_m',
                                     'wall_south_north_e'))
    gaps = [round(horiz[i + 1][0] - horiz[i][1], 3) for i in range(len(horiz) - 1)] \
        if len(horiz) == 3 else []
    check('door_widths_ge_1m',
          door_lk is not None and abs(door_lk - 1.2) < 0.02
          and len(gaps) == 2 and all(g >= 0.999 for g in gaps)
          and abs(gaps[0] - 1.0) < 0.02 and abs(gaps[1] - 1.0) < 0.02,
          {'living_kitchen': None if door_lk is None else round(door_lk, 3),
           'bedroom_bath': gaps})

    # 出生点与测试路径净空
    origin_c = point_clearance(0.0, 0.0, colliders)
    check('origin_radius_0_7_clear', origin_c >= 0.70 - 1e-6, round(origin_c, 3))
    corridor = (0.12, 1.60, -0.30, 0.30)
    corridor_c = rect_clearance(corridor, colliders)
    check('plus_x_corridor_clear', corridor_c > 0.0, round(corridor_c, 3))
    person_c = point_clearance(1.5, 0.0, colliders)
    check('person_point_0_35_clear', person_c >= 0.35 - 1e-6, round(person_c, 3))

    # 各门洞 0.2m 宽中心通道无碰撞
    doors = {
        'living_kitchen': (0.8, 1.0, -0.5, 0.5),
        'bedroom': (-2.4, -1.6, 1.2, 1.4),
        'bathroom': (2.4, 3.2, 1.2, 1.4),
    }
    for k, rect in doors.items():
        c = rect_clearance(rect, colliders)
        check('door_channel_' + k, c > 0.05, round(c, 3))

    # 门洞两侧墙体确实存在
    wall_present = []
    for x, y in ((0.9, 1.0), (1.3, 1.3), (3.9, 1.3)):
        wall_present.append(any(inside(x, y, a) for a in wall_cols))
    check('walls_present_around_doors', all(wall_present), wall_present)

    # 三个导航目标点 + 连通折线
    goals = [(2.2, 0.3), (-1.6, -0.4), (-2.0, 2.3)]
    goal_clear = {}
    for g in goals:
        goal_clear[str(g)] = round(point_clearance(g[0], g[1], colliders), 3)
    check('nav_goals_0_45_clear',
          all(v >= 0.45 - 1e-6 for v in goal_clear.values()), goal_clear)

    polylines = [
        [(0.0, 0.0), (2.2, 0.3)],
        [(2.2, 0.3), (0.0, 0.0), (-1.6, -0.4)],
        [(-1.6, -0.4), (-2.0, 1.3), (-2.0, 2.3)],
    ]
    worst = 1e9
    worst_pt = None
    for pl in polylines:
        for p0, p1 in zip(pl, pl[1:]):
            d, pt = segment_clearance(p0, p1, colliders)
            if d < worst:
                worst, worst_pt = d, pt
    check('nav_goal_polylines_clear', worst > 0.05,
          {'min_clearance': round(worst, 3), 'at': worst_pt})

    # 生成脚本与磁盘文件同步
    try:
        import gen_apartment_world as gen
        generated = gen.build_world()
        disk = open(WORLD, encoding='utf-8').read()
        check('build_world_matches_file', generated == disk,
              {'gen_len': len(generated), 'disk_len': len(disk)})
    except Exception as exc:
        check('build_world_matches_file', False, repr(exc))

    # 三个 launch 默认指向新公寓；旧场仍保留
    launch_checks = {
        'robot.launch.py': r"world_default\s*=\s*os\.path\.join\([^\n]*cerberus_sim_apartment\.world",
        'sim.launch.py': r"world_default\s*=\s*os\.path\.join\([^\n]*cerberus_sim_apartment\.world",
        'full.launch.py': r"world\s*=\s*_s\(context, 'world'\)\s*or\s*os\.path\.join\([^\n]*cerberus_sim_apartment\.world",
    }
    for fname, pat in launch_checks.items():
        txt = open(os.path.join(SIM_ROOT, 'launch', fname), encoding='utf-8').read()
        check('launch_default_world_' + fname,
              re.search(pat, txt) is not None)
    check('old_room_world_kept',
          os.path.isfile(os.path.join(SIM_ROOT, 'world', 'cerberus_sim_room.world')))
    setup_txt = open(os.path.join(SIM_ROOT, 'setup.py'), encoding='utf-8').read()
    check('setup_installs_apartment_world',
          'world/cerberus_sim_apartment.world' in setup_txt)

    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS), flush=True)
        return 1
    print('RESULT: PASS', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
