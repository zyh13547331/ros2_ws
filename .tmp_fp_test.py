import importlib.machinery
import importlib.util
import types

SRC = '/home/HwHiAiUser/ros2_ws/src/cerberus_vision/scripts/semantic_projection_node.py'

spec = importlib.util.spec_from_loader(
    'spn', importlib.machinery.SourceFileLoader('spn', SRC))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

Cls = module.SemanticProjectionNode
node = types.SimpleNamespace(
    point_spacing=0.10,
    _ellipse_cache={},
    _disc_cache={},
    _track_motion={},
    velocity_alpha=0.45,
    velocity_clip=2.0,
    ellipse_enabled=True,
    ellipse_horizon=0.9,
    ellipse_max_major=1.40,
    ellipse_min_speed=0.15,
    ellipse_classes={'person', 'bicycle'},
    disc_height=0.10,
    margin_person=0.5,
    margin_bicycle=0.7,
    margin_car=0.7,
    margin_default=0.5,
    margin_static=0.18,
)
for name in ('_ellipse_points', '_velocity_for', '_footprint_block',
             '_disc_points', '_margin_for', '_ellipse_allowed',
             '_footprint_radius'):
    setattr(node, name, types.MethodType(getattr(Cls, name), node))

print('白名单内 person:', node._ellipse_allowed('person'),
      ' chair:', node._ellipse_allowed('chair'))
print('半径 person=%.2f chair=%.2f'
      % (node._footprint_radius(types.SimpleNamespace(class_name='person')),
         node._footprint_radius(types.SimpleNamespace(class_name='chair'))))


def run(class_name, track_id, speeds):
    node._track_motion.clear()
    out = []
    for i, (stamp, x) in enumerate(speeds):
        det = types.SimpleNamespace(class_name=class_name, track_id=track_id)
        block = node._footprint_block(det, (x, 0.0), stamp)
        out.append(block.shape[0])
    print('%-8s 点数 %s' % (class_name, out))


# 1 m/s 沿 +x，4Hz
moving = [(100.0 + 0.25 * i, 2.0 + 0.25 * i) for i in range(6)]
run('person', 1, moving)
run('chair', 2, moving)      # 静态类即使有 track_id 也不该拉长条
run('chair', 0, moving[:1])
