#!/usr/bin/env python3
"""生成 sim/world/cerberus_sim_apartment.world（10m×7m 一室一厅一厨一卫）。

用法：
  /usr/bin/python3 sim/scripts/gen_apartment_world.py
  （或由 test_apartment_world.py import build_world() 校验磁盘文件是否同步）

布局（单位 m，map 坐标 = 世界坐标）：
  外框 x∈[-5,5], y∈[-3.5,3.5]，外墙厚 0.12 高 2.2，不封顶；
  客厅（西南）、厨房/餐厅（东南）、卧室（西北）、卫生间（东北）；
  客厅↔厨房门洞 x=0.9, y∈[-0.6,0.6]；卧室门 y=1.3, x∈[-2.5,-1.5]；
  卫生间门 y=1.3, x∈[2.3,3.3]；卧室/卫生间隔墙 x=0.5。
"""
import os

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_OUT = os.path.join(SIM_ROOT, 'world', 'cerberus_sim_apartment.world')

# 颜色 (r, g, b)
C = {
    'wall_outer': (0.88, 0.86, 0.82),
    'wall_inner': (0.83, 0.81, 0.77),
    'floor_wood': (0.55, 0.38, 0.24),
    'floor_tile': (0.78, 0.79, 0.80),
    'floor_bath': (0.75, 0.82, 0.85),
    'wood': (0.52, 0.36, 0.23),
    'dark_wood': (0.33, 0.23, 0.15),
    'sofa': (0.42, 0.34, 0.30),
    'rug_living': (0.42, 0.11, 0.11),
    'rug_bedroom': (0.24, 0.31, 0.44),
    'black': (0.05, 0.05, 0.05),
    'white': (0.92, 0.92, 0.90),
    'steel': (0.80, 0.82, 0.84),
    'cabinet': (0.60, 0.52, 0.42),
    'countertop': (0.82, 0.80, 0.74),
    'sink': (0.35, 0.37, 0.40),
    'chair': (0.46, 0.33, 0.22),
    'bed_frame': (0.36, 0.26, 0.18),
    'mattress': (0.90, 0.88, 0.82),
    'wardrobe': (0.50, 0.38, 0.26),
    'toilet': (0.92, 0.93, 0.94),
    'vanity': (0.72, 0.62, 0.50),
    'mirror': (0.70, 0.82, 0.90),
    'tray': (0.85, 0.88, 0.90),
    'glass': (0.55, 0.75, 0.85),
    'washer': (0.88, 0.88, 0.90),
    'lamp_shade': (0.95, 0.85, 0.55),
    'lamp_pole': (0.25, 0.25, 0.25),
    'plant_pot': (0.55, 0.30, 0.20),
    'plant_leaf': (0.18, 0.45, 0.18),
    'bookshelf': (0.42, 0.30, 0.18),
}


def _fmt(v):
    if abs(float(v)) < 1e-9:
        return '0'
    return f'{float(v):.4f}'.rstrip('0').rstrip('.')


def box(name, center, size, color, visual_only=False, transparency=0.0):
    return {'name': name, 'kind': 'box', 'center': tuple(center),
            'size': tuple(size), 'color': color, 'visual_only': visual_only,
            'transparency': transparency}


def cyl(name, center, radius, length, color, visual_only=False):
    return {'name': name, 'kind': 'cylinder', 'center': tuple(center),
            'radius': float(radius), 'length': float(length),
            'color': color, 'visual_only': visual_only, 'transparency': 0.0}


def _geom_lines(part, indent):
    if part['kind'] == 'box':
        sx, sy, sz = part['size']
        return [
            f'{indent}<box>',
            f'{indent}  <size>{_fmt(sx)} {_fmt(sy)} {_fmt(sz)}</size>',
            f'{indent}</box>',
        ]
    return [
        f'{indent}<cylinder>',
        f'{indent}  <radius>{_fmt(part["radius"])}</radius>',
        f'{indent}  <length>{_fmt(part["length"])}</length>',
        f'{indent}</cylinder>',
    ]


def model(name, parts):
    """一个 static model；首个 part 的中心作为 model pose，其余 link 写相对位姿。"""
    ax, ay, az = parts[0]['center']
    lines = [
        f'    <model name="{name}">',
        '      <static>true</static>',
        f'      <pose>{_fmt(ax)} {_fmt(ay)} {_fmt(az)} 0 0 0</pose>',
    ]
    for part in parts:
        lx = part['center'][0] - ax
        ly = part['center'][1] - ay
        lz = part['center'][2] - az
        lines.append(f'      <link name="{part["name"]}">')
        if abs(lx) > 1e-9 or abs(ly) > 1e-9 or abs(lz) > 1e-9:
            lines.append(
                f'        <pose>{_fmt(lx)} {_fmt(ly)} {_fmt(lz)} 0 0 0</pose>')
        if not part['visual_only']:
            lines.append('        <collision name="collision">')
            lines.append('          <geometry>')
            lines.extend(_geom_lines(part, '            '))
            lines.append('          </geometry>')
            lines.append('        </collision>')
        r, g, b = part['color']
        lines.append('        <visual name="visual">')
        lines.append('          <geometry>')
        lines.extend(_geom_lines(part, '            '))
        lines.append('          </geometry>')
        if part.get('transparency', 0.0) > 0.0:
            lines.append(
                f'          <transparency>{_fmt(part["transparency"])}</transparency>')
        lines.append('          <material>')
        lines.append(
            f'            <ambient>{_fmt(r)} {_fmt(g)} {_fmt(b)} 1</ambient>')
        lines.append(
            f'            <diffuse>{_fmt(r)} {_fmt(g)} {_fmt(b)} 1</diffuse>')
        lines.append('            <specular>0.05 0.05 0.05 1</specular>')
        lines.append('          </material>')
        lines.append('        </visual>')
        lines.append('      </link>')
    lines.append('    </model>')
    return lines


def build_world():
    L = []
    L.extend([
        '<?xml version="1.0" ?>',
        '<!--',
        '  cerberus_sim_apartment.world —— 10m × 7m 一室一厅一厨一卫公寓场景',
        '',
        '  本文件由 sim/scripts/gen_apartment_world.py 生成，不要手改；',
        '  改布局后重跑生成脚本，并跑 sim/scripts/test_apartment_world.py 校验净空。',
        '  坐标：x 前、y 左、z 上，原点在客厅/厨房门洞中心，车出生点 (0,0) 朝 +x。',
        '  外墙厚 0.12 高 2.2 不封顶；所有家具 static，地板/地毯仅 visual。',
        '-->',
        '<sdf version="1.6">',
        '  <world name="cerberus_sim_apartment">',
        '',
        '    <gravity>0 0 -9.8</gravity>',
        '    <physics name="default_physics" default="true" type="ode">',
        '      <max_step_size>0.004</max_step_size>',
        '      <real_time_factor>1</real_time_factor>',
        '      <real_time_update_rate>250</real_time_update_rate>',
        '    </physics>',
        '',
        '    <scene>',
        '      <ambient>0.55 0.55 0.55 1</ambient>',
        '      <background>0.72 0.78 0.85 1</background>',
        '      <shadows>true</shadows>',
        '    </scene>',
        '',
        '    <!-- 光照 -->',
        '    <include><uri>model://sun</uri></include>',
        '    <include><uri>model://ground_plane</uri></include>',
        '',
        '    <!-- 室内点光源（无阴影，避免软件渲染太慢） -->',
        '    <light type="point" name="light_living">',
        '      <pose>-2 -1 2.0 0 0 0</pose>',
        '      <diffuse>1 0.95 0.85 1</diffuse>',
        '      <specular>0.1 0.1 0.1 1</specular>',
        '      <attenuation>',
        '        <range>8</range>',
        '        <constant>0.5</constant>',
        '        <linear>0.0</linear>',
        '        <quadratic>0.0</quadratic>',
        '      </attenuation>',
        '      <cast_shadows>false</cast_shadows>',
        '    </light>',
        '    <light type="point" name="light_kitchen">',
        '      <pose>2.8 -1.2 2.0 0 0 0</pose>',
        '      <diffuse>1 0.95 0.85 1</diffuse>',
        '      <specular>0.1 0.1 0.1 1</specular>',
        '      <attenuation>',
        '        <range>8</range>',
        '        <constant>0.5</constant>',
        '        <linear>0.0</linear>',
        '        <quadratic>0.0</quadratic>',
        '      </attenuation>',
        '      <cast_shadows>false</cast_shadows>',
        '    </light>',
        '',
        '    <!-- ===== 地板（仅 visual，分色示意客卧木地板/厨卫瓷砖） ===== -->',
    ])

    def add_model(name, parts):
        L.extend(model(name, parts))
        L.append('')

    # 地板 + 地毯（visual-only）
    add_model('floor_living', [box(
        'visual_link', (-2.05, -1.1, 0.003), (5.9, 4.8, 0.006),
        C['floor_wood'], visual_only=True)])
    add_model('floor_kitchen', [box(
        'visual_link', (2.95, -1.1, 0.003), (4.1, 4.8, 0.006),
        C['floor_tile'], visual_only=True)])
    add_model('floor_bedroom', [box(
        'visual_link', (-2.25, 2.4, 0.003), (5.5, 2.2, 0.006),
        C['floor_wood'], visual_only=True)])
    add_model('floor_bath', [box(
        'visual_link', (2.75, 2.4, 0.003), (4.5, 2.2, 0.006),
        C['floor_bath'], visual_only=True)])

    # 外墙（厚 0.12，高 2.2，不封顶）
    L.append('    <!-- ===== 外墙 ===== -->')
    add_model('wall_north', [box(
        'link', (0, 3.5, 1.1), (10.24, 0.12, 2.2), C['wall_outer'])])
    add_model('wall_south', [box(
        'link', (0, -3.5, 1.1), (10.24, 0.12, 2.2), C['wall_outer'])])
    add_model('wall_west', [box(
        'link', (-5, 0, 1.1), (0.12, 7.12, 2.2), C['wall_outer'])])
    add_model('wall_east', [box(
        'link', (5, 0, 1.1), (0.12, 7.12, 2.2), C['wall_outer'])])

    L.append('    <!-- ===== 内墙与门洞 ===== -->')
    add_model('wall_living_kitchen_s', [box(
        'link', (0.9, -2.05, 1.1), (0.12, 2.9, 2.2), C['wall_inner'])])
    add_model('wall_living_kitchen_n', [box(
        'link', (0.9, 0.95, 1.1), (0.12, 0.7, 2.2), C['wall_inner'])])
    add_model('wall_south_north_w', [box(
        'link', (-3.75, 1.3, 1.1), (2.5, 0.12, 2.2), C['wall_inner'])])
    add_model('wall_south_north_m', [box(
        'link', (0.4, 1.3, 1.1), (3.8, 0.12, 2.2), C['wall_inner'])])
    add_model('wall_south_north_e', [box(
        'link', (4.15, 1.3, 1.1), (1.7, 0.12, 2.2), C['wall_inner'])])
    add_model('wall_bed_bath', [box(
        'link', (0.5, 2.4, 1.1), (0.12, 2.2, 2.2), C['wall_inner'])])

    # 客厅
    L.append('    <!-- ===== 客厅（西南） ===== -->')
    add_model('sofa', [
        box('base', (-4.45, -1.2, 0.2), (0.85, 2.0, 0.40), C['sofa']),
        box('backrest', (-4.83, -1.2, 0.6), (0.18, 2.0, 0.55), C['sofa']),
        box('arm_s', (-4.45, -2.11, 0.45), (0.85, 0.18, 0.5), C['sofa']),
        box('arm_n', (-4.45, -0.29, 0.45), (0.85, 0.18, 0.5), C['sofa']),
    ])
    add_model('coffee_table', [box(
        'link', (-3.1, -1.2, 0.22), (0.7, 1.0, 0.44), C['wood'])])
    add_model('rug_living', [box(
        'visual_link', (-3.0, -1.2, 0.008), (2.0, 2.6, 0.008),
        C['rug_living'], visual_only=True)])
    add_model('tv_cabinet', [box(
        'link', (-1.2, -3.2, 0.25), (1.6, 0.4, 0.5), C['dark_wood'])])
    add_model('tv', [box(
        'link', (-1.2, -3.45, 0.95), (1.2, 0.06, 0.7), C['black'])])
    add_model('bookshelf', [box(
        'link', (-4.7, 0.6, 0.6), (0.5, 0.9, 1.2), C['bookshelf'])])
    add_model('floor_lamp', [
        cyl('pole', (-4.5, -3.1, 0.75), 0.03, 1.5, C['lamp_pole']),
        cyl('shade', (-4.5, -3.1, 1.55), 0.18, 0.25, C['lamp_shade']),
    ])
    add_model('plant', [
        cyl('pot', (0.55, 1.0, 0.15), 0.14, 0.3, C['plant_pot']),
        cyl('leaves', (0.55, 1.0, 0.65), 0.20, 0.7, C['plant_leaf']),
    ])

    # 厨房 / 餐厅（东南）
    L.append('    <!-- ===== 厨房 / 餐厅（东南） ===== -->')
    add_model('kitchen_counter', [
        box('base', (4.64, -2.0, 0.45), (0.6, 2.8, 0.9), C['cabinet']),
        box('countertop', (4.64, -2.0, 0.92), (0.62, 2.84, 0.04), C['countertop']),
        box('sink', (4.64, -2.0, 0.945), (0.35, 0.5, 0.03), C['sink']),
        box('stove', (4.64, -3.0, 0.945), (0.4, 0.55, 0.03), C['black']),
        box('upper', (4.82, -2.0, 1.55), (0.22, 2.8, 0.55), C['cabinet']),
    ])
    add_model('fridge', [box(
        'link', (4.62, -0.05, 0.9), (0.62, 0.8, 1.8), C['steel'])])
    add_model('dining_table', [
        box('top', (2.7, -1.3, 0.74), (1.2, 0.8, 0.05), C['wood']),
        box('leg', (2.7, -1.3, 0.36), (0.15, 0.15, 0.72), C['wood']),
    ])
    for cname, cx, cy, back_y in (
            ('chair_n1', 2.35, -0.45, -0.66),
            ('chair_n2', 3.05, -0.45, -0.66),
            ('chair_s1', 2.35, -2.15, -1.94),
            ('chair_s2', 3.05, -2.15, -1.94)):
        add_model(cname, [
            box('seat', (cx, cy, 0.24), (0.4, 0.4, 0.48), C['chair']),
            box('backrest', (cx, back_y, 0.7), (0.4, 0.04, 0.5), C['chair']),
        ])

    # 卧室（西北）
    L.append('    <!-- ===== 卧室（西北） ===== -->')
    add_model('bed', [
        box('frame', (-4.0, 2.45, 0.25), (2.0, 1.5, 0.5), C['bed_frame']),
        box('mattress', (-4.0, 2.45, 0.6), (1.9, 1.4, 0.2), C['mattress']),
        box('pillow_s', (-4.72, 2.1, 0.78), (0.3, 0.45, 0.12), C['white']),
        box('pillow_n', (-4.72, 2.8, 0.78), (0.3, 0.45, 0.12), C['white']),
    ])
    add_model('nightstand', [
        box('cabinet', (-2.9, 3.22, 0.25), (0.4, 0.38, 0.5), C['wood']),
        cyl('lamp', (-2.9, 3.22, 0.75), 0.08, 0.25, C['lamp_shade']),
    ])
    add_model('wardrobe', [box(
        'link', (-0.55, 3.2, 0.9), (1.7, 0.45, 1.8), C['wardrobe'])])
    add_model('rug_bedroom', [box(
        'visual_link', (-2.0, 2.3, 0.008), (1.6, 1.4, 0.008),
        C['rug_bedroom'], visual_only=True)])

    # 卫生间（东北）
    L.append('    <!-- ===== 卫生间（东北） ===== -->')
    add_model('toilet_tank', [box(
        'link', (0.65, 2.0, 0.5), (0.2, 0.45, 0.7), C['toilet'])])
    add_model('toilet_bowl', [cyl(
        'bowl', (1.05, 2.0, 0.2), 0.22, 0.4, C['toilet'])])
    add_model('vanity', [box(
        'link', (1.8, 3.15, 0.45), (1.1, 0.5, 0.9), C['vanity'])])
    add_model('mirror', [box(
        'link', (1.8, 3.43, 1.5), (0.9, 0.03, 0.8),
        C['mirror'], visual_only=True)])
    add_model('shower_tray', [box(
        'link', (4.3, 2.55, 0.06), (1.3, 1.6, 0.12), C['tray'])])
    add_model('shower_glass_w', [box(
        'link', (3.68, 2.55, 1.0), (0.04, 1.6, 1.9),
        C['glass'], transparency=0.45)])
    add_model('shower_glass_s', [box(
        'link', (4.3, 1.78, 1.0), (1.3, 0.04, 1.9),
        C['glass'], transparency=0.45)])
    add_model('washer', [box(
        'link', (0.95, 3.0, 0.45), (0.6, 0.55, 0.9), C['washer'])])

    L.extend([
        '    <!-- 供 sim_target_driver / 测试调用：/get_entity_state /set_entity_state -->',
        '    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">',
        '      <ros>',
        '        <namespace>/</namespace>',
        '      </ros>',
        '      <update_rate>30.0</update_rate>',
        '    </plugin>',
        '  </world>',
        '</sdf>',
        '',
    ])
    return '\n'.join(L)


def main():
    text = build_world()
    os.makedirs(os.path.dirname(DEFAULT_OUT), exist_ok=True)
    with open(DEFAULT_OUT, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    print(f'wrote {DEFAULT_OUT} ({len(text)} bytes)')


if __name__ == '__main__':
    main()
