#!/usr/bin/env python3
"""Task 5: 仿真车外观装饰（纯 visual、fixed 挂 base_link、不改碰撞/惯性）。"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

SIM_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.abspath(os.path.join(SIM_ROOT, '..'))
URDF_DIR = os.path.join(SIM_ROOT, 'urdf')
MAIN_XACRO = os.path.join(URDF_DIR, 'cerberus_sim.xacro')
PLUGINS_XACRO = os.path.join(URDF_DIR, 'cerberus_sim_plugins.xacro')
APP_XACRO = os.path.join(URDF_DIR, 'cerberus_sim_appearance.xacro')

FAILS = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name
          + ((' | ' + str(detail)) if detail != '' else ''), flush=True)
    if not ok:
        FAILS.append(name)


def local_tag(tag):
    return tag.rsplit('}', 1)[-1]


def link_names_with(elem_name):
    """展开后 URDF 中带某子元素的 link 名集合。"""
    root = ET.fromstring(URDF_TEXT_FULL)
    out = set()
    for link in root.findall('link'):
        if any(local_tag(ch.tag) == elem_name for ch in link):
            out.add(link.get('name'))
    return out


def xacro_exe():
    for cand in (shutil.which('xacro'), '/opt/ros/humble/bin/xacro'):
        if cand and os.path.exists(cand):
            return cand
    return 'xacro'


URDF_TEXT_FULL = ''


def main():
    global URDF_TEXT_FULL
    check('appearance_xacro_exists', os.path.isfile(APP_XACRO), APP_XACRO)
    main_txt = open(MAIN_XACRO, encoding='utf-8').read()
    check('main_includes_appearance',
          re.search(r'<xacro:include\s+filename="cerberus_sim_appearance\.xacro"\s*/>',
                    main_txt) is not None)

    # 静态解析 appearance 片段：只允许 link(visual) + fixed joint；无 collision
    try:
        app_root = ET.parse(APP_XACRO).getroot()
    except Exception as exc:
        check('appearance_xacro_parse', False, repr(exc))
        app_root = None
    if app_root is not None:
        check('appearance_xacro_parse', True)
        app_links = [el for el in app_root.iter() if local_tag(el.tag) == 'link']
        app_joints = [el for el in app_root.iter() if local_tag(el.tag) == 'joint']
        check('appearance_links_exist', len(app_links) >= 4, len(app_links))
        bad_links = []
        for link in app_links:
            name = link.get('name', '')
            visuals = [ch for ch in link if local_tag(ch.tag) == 'visual']
            collisions = [ch for ch in link if local_tag(ch.tag) == 'collision']
            inertials = [ch for ch in link if local_tag(ch.tag) == 'inertial']
            if not name.startswith('appearance_') or not visuals \
                    or collisions or inertials:
                bad_links.append((name, len(visuals), len(collisions),
                                  len(inertials)))
        check('appearance_links_visual_only', not bad_links, bad_links)
        bad_joints = []
        for joint in app_joints:
            jtype = joint.get('type')
            parent = joint.find('parent')
            child = joint.find('child')
            pname = parent.get('link') if parent is not None else ''
            cname = child.get('link') if child is not None else ''
            if jtype != 'fixed' or pname != 'base_link' \
                    or not cname.startswith('appearance_'):
                bad_joints.append((joint.get('name'), jtype, pname, cname))
        check('appearance_joints_fixed_to_base_link', not bad_joints, bad_joints)
        check('appearance_joint_count_matches_links',
              len(app_joints) == len(app_links),
              (len(app_joints), len(app_links)))

    # xacro 展开：有装饰 link、无 collision；与去掉 appearance include 的基线相比，
    # 带 collision 的 link 集合完全一致
    try:
        exe = xacro_exe()
        full = subprocess.run([exe, MAIN_XACRO], capture_output=True, text=True,
                              timeout=30)
        check('xacro_expand_full_ok', full.returncode == 0,
              full.stderr[-400:] if full.returncode else '')
        if full.returncode != 0:
            raise RuntimeError('xacro full failed')
        URDF_TEXT_FULL = full.stdout
        root = ET.fromstring(URDF_TEXT_FULL)
        links = {l.get('name'): l for l in root.findall('link')}
        app_names = sorted(n for n in links if n and n.startswith('appearance_'))
        check('expanded_has_appearance_links', len(app_names) >= 4, app_names)
        app_bad = []
        for n in app_names:
            link = links[n]
            has_vis = any(local_tag(c.tag) == 'visual' for c in link)
            has_col = any(local_tag(c.tag) == 'collision' for c in link)
            if not has_vis or has_col:
                app_bad.append((n, has_vis, has_col))
        check('expanded_appearance_no_collision', not app_bad, app_bad)

        # 基线：去掉 appearance include 的临时 xacro
        base_src = re.sub(
            r'\s*<xacro:include\s+filename="cerberus_sim_appearance\.xacro"\s*/>',
            '', main_txt)
        base_src = base_src.replace(
            'filename="cerberus_sim_plugins.xacro"',
            f'filename="{PLUGINS_XACRO}"')
        tmpdir = tempfile.mkdtemp(prefix='appearance_base_')
        try:
            base_path = os.path.join(tmpdir, 'base.xacro')
            with open(base_path, 'w', encoding='utf-8') as f:
                f.write(base_src)
            base = subprocess.run([exe, base_path], capture_output=True, text=True,
                                  timeout=30)
            check('xacro_expand_base_ok', base.returncode == 0,
                  base.stderr[-400:] if base.returncode else '')
            if base.returncode == 0:
                base_root = ET.fromstring(base.stdout)
                base_links = {l.get('name'): l for l in base_root.findall('link')}
                base_cols = {n for n, l in base_links.items()
                             if any(local_tag(c.tag) == 'collision' for c in l)}
                full_cols = {n for n, l in links.items()
                             if any(local_tag(c.tag) == 'collision' for c in l)}
                check('collision_links_unchanged', full_cols == base_cols,
                      {'added': sorted(full_cols - base_cols),
                       'removed': sorted(base_cols - full_cols)})
                extra = set(base_links) - set(links)
                check('no_base_links_removed', not extra, sorted(extra))
        finally:
            shutil.rmtree(tmpdir, ignore_errors=True)
    except Exception as exc:
        check('xacro_checks_completed', False, repr(exc))

    setup_txt = open(os.path.join(SIM_ROOT, 'setup.py'), encoding='utf-8').read()
    check('setup_installs_appearance',
          'urdf/cerberus_sim_appearance.xacro' in setup_txt)

    if FAILS:
        print('RESULT: FAIL ->', ', '.join(FAILS), flush=True)
        return 1
    print('RESULT: PASS', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
