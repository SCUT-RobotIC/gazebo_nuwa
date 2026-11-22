#!/usr/bin/env python3
"""在已有比赛 SDF 外追加体育馆；只使用 Python 标准库，不改原始场地。"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent


def child(parent, tag, text=None, **attrs):
    element = ET.SubElement(parent, tag, attrs)
    if text is not None:
        element.text = str(text)
    return element


def box(model, name, xyz, size, color):
    """一个静态部件：位置 + 碰撞体 + 外观，单位均为米。"""
    link = child(model, 'link', name=name)
    child(link, 'pose', ' '.join(map(str, (*xyz, 0, 0, 0))))
    for kind in ('collision', 'visual'):
        shape = child(link, kind, name=name + '_' + kind)
        geometry = child(shape, 'geometry')
        child(child(geometry, 'box'), 'size', ' '.join(map(str, size)))
        if kind == 'visual':
            material = child(shape, 'material')
            child(material, 'ambient', color)
            child(material, 'diffuse', color)
    return link


def validate(config):
    for key in ('length', 'width', 'height', 'wall_thickness', 'stand_inner',
                'stand_step_depth', 'stand_step_height'):
        value = config[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(key + ' 必须是正数')
    steps = config['stand_steps']
    if type(steps) is not int or steps < 1:
        raise ValueError('stand_steps 必须是正整数')
    outer = config['stand_inner'] + steps * config['stand_step_depth']
    if config['stand_inner'] <= 5.5:
        raise ValueError('看台内沿必须在 11×11 米比赛区域之外')
    if outer + 1.0 >= min(config['length'], config['width']) / 2:
        raise ValueError('看台与墙之间必须留出至少 1 米通道')
    floor = config['floor_top']
    if not isinstance(floor, (int, float)) or not math.isfinite(floor) or floor > -0.06:
        raise ValueError('floor_top 必须不高于 -0.06，避免覆盖现有地板')
    if steps * config['stand_step_height'] >= config['height']:
        raise ValueError('看台高度必须低于屋顶')
    for key in ('wall_color', 'stand_color', 'floor_color'):
        channels = [float(x) for x in config[key].split()]
        if len(channels) != 4 or not all(0 <= x <= 1 for x in channels):
            raise ValueError(key + ' 必须是四个 0～1 的 RGBA 数值')


def shell(config, roof):
    model = ET.Element('model', name='stadium')
    child(model, 'static', 'true')
    length, width, height = (config[k] for k in ('length', 'width', 'height'))
    t, floor = config['wall_thickness'], config['floor_top']
    # 新地板顶面比现有地板低 1 cm，避免共面闪烁；支持外围墙、看台。
    box(model, 'floor', (0, 0, floor - 0.1), (length + 2*t, width + 2*t, 0.2), config['floor_color'])
    for sign, side in ((-1, 'south'), (1, 'north')):
        box(model, 'wall_' + side, (0, sign*(width/2+t/2), floor+height/2),
            (length+2*t, t, height), config['wall_color'])
    for sign, side in ((-1, 'west'), (1, 'east')):
        box(model, 'wall_' + side, (sign*(length/2+t/2), 0, floor+height/2),
            (t, width, height), config['wall_color'])

    # 每级由四块构成矩形环，外侧逐级抬高，角落不重复堆叠。
    depth = config['stand_step_depth']
    for step in range(config['stand_steps']):
        inner = config['stand_inner'] + step*depth
        outer, h = inner+depth, (step+1)*config['stand_step_height']
        for sign, side in ((-1, 'south'), (1, 'north')):
            box(model, f'stand_{step}_{side}', (0, sign*(inner+depth/2), floor+h/2),
                (2*outer, depth, h), config['stand_color'])
        for sign, side in ((-1, 'west'), (1, 'east')):
            box(model, f'stand_{step}_{side}', (sign*(inner+depth/2), 0, floor+h/2),
                (depth, 2*inner, h), config['stand_color'])

    # 不对称的实体柱/设备箱提供几何差异。颜色本身不能帮助纯激光定位。
    for index, (x, y, sx, sy, h) in enumerate((
            (-13, -8, 0.6, 0.6, 6), (-13, 5, 0.6, 0.6, 6),
            (13, -5, 0.6, 0.6, 6), (13, 8, 0.6, 0.6, 6),
            (-12.5, 0, 1.0, 2.4, 2.2))):
        # 比例随馆尺寸变化；不会进入看台内侧。
        x = x/16*(length/2)
        y = y/14*(width/2)
        box(model, f'landmark_{index}', (x, y, floor+min(h, height)/2),
            (sx, sy, min(h, height)), '0.65 0.43 0.20 1')
    if roof:
        box(model, 'roof', (0, 0, floor+height+0.1),
            (length+2*t, width+2*t, 0.2), '0.78 0.80 0.83 1')
    # 顶部横梁两版都保留。
    for index, x in enumerate((-length/4, 0, length/4)):
        box(model, f'beam_{index}', (x, 0, floor+height-0.25),
            (0.25, width, 0.3), '0.30 0.33 0.38 1')
    return model


def lighting(config):
    lights = []
    for index, (x, y) in enumerate(((-6, -5), (-6, 5), (6, -5), (6, 5))):
        light = ET.Element('light', name=f'stadium_light_{index}', type='point')
        child(light, 'pose', f'{x} {y} {config["floor_top"]+config["height"]-0.6} 0 0 0')
        child(light, 'diffuse', '0.35 0.35 0.32 1')
        child(light, 'specular', '0.05 0.05 0.05 1')
        child(light, 'cast_shadows', 'false')
        attenuation = child(light, 'attenuation')
        for name, value in (('range', 40), ('constant', 1), ('linear', 0.03), ('quadratic', 0.003)):
            child(attenuation, name, value)
        lights.append(light)
    return lights


def generate(source, config, roof):
    world = ET.fromstring(source).find('world')
    if world is None:
        raise ValueError('输入文件必须包含 world')
    if any(m.get('name') in ('stadium', 'room', 'gymnasium') for m in world.findall('model')):
        raise ValueError('输入已有场馆外壳，请选择原始 nuwa_field.sdf / nuwa_field_props.sdf')
    extra = [shell(config, roof), *lighting(config)]
    if world.find('gui') is None:
        gui = ET.Element('gui')
        plugin = child(gui, 'plugin', filename='MinimalScene', name='3D View')
        properties = child(plugin, 'gz-gui')
        child(properties, 'title', '3D View')
        child(properties, 'property', 'false', type='bool', key='showTitleBar')
        child(properties, 'property', 'docked', type='string', key='state')
        child(plugin, 'engine', 'ogre2')
        child(plugin, 'scene', 'scene')
        child(plugin, 'ambient_light', '0.55 0.55 0.55')
        child(plugin, 'background_color', '0.35 0.40 0.45')
        # 开顶版从上方观察全馆，封顶版从馆内观察，避免屋顶挡住比赛区。
        child(plugin, 'camera_pose', '7 -11 6 0 0.40 2.14' if roof
              else '18 -22 24 0 0.70 2.26')
        for filename in ('GzSceneManager', 'InteractiveViewControl', 'SelectEntities'):
            control = child(gui, 'plugin', filename=filename, name=filename)
            properties = child(control, 'gz-gui')
            for key, kind, value in (('state', 'string', 'floating'), ('width', 'double', '5'),
                                     ('height', 'double', '5'), ('showTitleBar', 'bool', 'false')):
                child(properties, 'property', value, type=kind, key=key)
        for filename in ('WorldControl', 'WorldStats'):
            control = child(gui, 'plugin', filename=filename, name=filename)
            properties = child(control, 'gz-gui')
            for key, kind, value in (('state', 'string', 'floating'), ('width', 'double', '270'),
                                     ('height', 'double', '110'), ('showTitleBar', 'bool', 'false')):
                child(properties, 'property', value, type=kind, key=key)
            anchors = child(properties, 'anchors', target='3D View')
            edge = 'left' if filename == 'WorldControl' else 'right'
            child(anchors, 'line', own=edge, target=edge)
            child(anchors, 'line', own='bottom', target='bottom')
            for tag in (('play_pause', 'step', 'use_event') if filename == 'WorldControl'
                        else ('sim_time', 'real_time_factor', 'iterations')):
                child(control, tag, 'true')
        extra.append(gui)
    for element in extra:
        ET.indent(element, space='  ', level=2)
    fragment = '\n'.join('    '+ET.tostring(e, encoding='unicode') for e in extra)
    if source.count('</world>') != 1:
        raise ValueError('输入必须恰好有一个 </world>')
    result = source.replace('</world>', '<!-- stadium:begin -->\n' + fragment + '\n<!-- stadium:end -->\n  </world>')
    # 原始文件逐字保留，仅在 world 末尾插入新增元素。
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=HERE/'stadium_config.json')
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    validate(config)
    for props in (False, True):
        source_path = HERE/'worlds'/('nuwa_field_props.sdf' if props else 'nuwa_field.sdf')
        source = source_path.read_text()
        for roof in (False, True):
            name = 'nuwa_stadium' + ('_props' if props else '') + ('_roof' if roof else '') + '.sdf'
            output = HERE/'worlds'/name
            output.write_text(generate(source, config, roof))
            print(output)


if __name__ == '__main__':
    main()
