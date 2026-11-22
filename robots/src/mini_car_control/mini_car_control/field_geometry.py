"""比赛 SDF 的几何投影和二维坐标对齐，不依赖 ROS。"""
import math
import xml.etree.ElementTree as ET


def pose_matrix(text):
    x, y, z, r, p, a = map(float, text.split())
    cr, sr, cp, sp, ca, sa = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(a), math.sin(a)
    return [[ca*cp, ca*sp*sr-sa*cr, ca*sp*cr+sa*sr, x],
            [sa*cp, sa*sp*sr+ca*cr, sa*sp*cr-ca*sr, y],
            [-sp, cp*sr, cp*cr, z], [0, 0, 0, 1]]


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transform(matrix, point):
    return tuple(sum(matrix[i][k]*point[k] for k in range(3))+matrix[i][3] for i in range(3))


def hull(points):
    """凸包：斜坡也使用真实三维顶点投影，避免将倾斜盒子误画成水平盒子。"""
    points = sorted(set(points))
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    def half(sequence):
        result = []
        for point in sequence:
            while len(result) >= 2 and cross(result[-2], result[-1], point) <= 0:
                result.pop()
            result.append(point)
        return result
    return half(points)[:-1]+half(reversed(points))[:-1]


def load_shapes(path):
    world = ET.parse(path).find('world')
    if world is None:
        raise ValueError('场地文件缺少 world')
    shapes = []
    for model in world.findall('model'):
        # 仅显示比赛区域；体育馆的屋顶、围墙会遮住俯视图。
        if model.get('name') in ('stadium', 'room', 'gymnasium'):
            continue
        model_tf = pose_matrix(model.findtext('pose', '0 0 0 0 0 0'))
        for link in model.findall('link'):
            link_tf = multiply(model_tf, pose_matrix(link.findtext('pose', '0 0 0 0 0 0')))
            for visual in link.findall('visual'):
                for element in (model, link, visual):
                    pose = element.find('pose')
                    if pose is not None and pose.get('relative_to'):
                        raise ValueError('俯视图暂不支持 relative_to，请先展开 SDF 坐标')
                tf = multiply(link_tf, pose_matrix(visual.findtext('pose', '0 0 0 0 0 0')))
                geometry = visual.find('geometry')
                vertices = []
                if geometry.find('box') is not None:
                    sx, sy, sz = map(float, geometry.findtext('box/size').split())
                    vertices = [(x*sx/2, y*sy/2, z*sz/2)
                                for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
                elif geometry.find('cylinder') is not None:
                    radius = float(geometry.findtext('cylinder/radius'))
                    length = float(geometry.findtext('cylinder/length'))
                    vertices = [(radius*math.cos(i*math.tau/32), radius*math.sin(i*math.tau/32), z*length/2)
                                for i in range(32) for z in (-1, 1)]
                else:
                    raise ValueError('俯视图不支持该几何类型：'+visual.get('name', ''))
                vertices = [transform(tf, point) for point in vertices]
                polygon = hull([(x, y) for x, y, _ in vertices])
                # 排除原场地的 24×24 米大地板，保留 11×11 米比赛区。
                if max(x for x, _ in polygon)-min(x for x, _ in polygon) > 12:
                    continue
                color = list(map(float, visual.findtext('material/diffuse', '0.65 0.65 0.65 1').split()))
                shapes.append((max(z for _, _, z in vertices), polygon, color))
    return sorted(shapes, key=lambda item: item[0])


def alignment(world_pose, map_pose):
    """计算 map = R(angle) * world + translation。仅用于仿真场地图形对齐。"""
    wx, wy, wa = world_pose
    mx, my, ma = map_pose
    angle = math.atan2(math.sin(ma-wa), math.cos(ma-wa))
    c, s = math.cos(angle), math.sin(angle)
    return mx-c*wx+s*wy, my-s*wx-c*wy, angle


def apply_alignment(point, offset):
    x, y = point
    tx, ty, a = offset
    return tx+math.cos(a)*x-math.sin(a)*y, ty+math.sin(a)*x+math.cos(a)*y
