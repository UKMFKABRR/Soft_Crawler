"""Self-contained Gazebo Classic bench. CAD dimensions here are millimetres."""
from math import pi
from xml.etree import ElementTree as ET

HALF_PI = pi / 2
DARK = '172332'
EDGE = '35536A'
ALLOY = '9AADB7'
IVORY = 'E2E6DE'
RUBBER = '101B24'
TEAL = '12BDB0'
GOLD = 'FFAE3B'
BLUE = '2378AE'


def child(parent, tag, value=None, **attributes):
    node = ET.SubElement(parent, tag, **attributes)
    if value is not None:
        node.text = str(value)
    return node


def numbers(values):
    return ' '.join(f'{v:.10g}' for v in values)


def metres(values):
    return [v * 0.001 for v in values]


def pose(parent, xyz, rpy=(0, 0, 0)):
    child(parent, 'pose', numbers(metres(xyz) + list(rpy)))


def shape(link, name, xyz, size, color=None, rpy=(0, 0, 0), mu=0.6):
    """A box (x,y,z) or cylinder (radius,length). No colour means collision."""
    part = child(link, 'visual' if color else 'collision', name=name)
    pose(part, xyz, rpy)
    geo = child(part, 'geometry')
    if len(size) == 2:
        cyl = child(geo, 'cylinder')
        child(cyl, 'radius', size[0] / 1000)
        child(cyl, 'length', size[1] / 1000)
    else:
        child(child(geo, 'box'), 'size', numbers(metres(size)))
    if color:
        material = child(part, 'material')
        rgb = [int(color[i:i+2], 16) / 255 for i in (0, 2, 4)]
        child(material, 'ambient', numbers(rgb + [1]))
        child(material, 'diffuse', numbers(rgb + [1]))
        child(material, 'specular', '0.12 0.14 0.16 1')
    else:
        surface = child(part, 'surface')
        ode = child(child(surface, 'friction'), 'ode')
        child(ode, 'mu', mu)
        child(ode, 'mu2', mu)
        contact = child(child(surface, 'contact'), 'ode')
        child(contact, 'kp', 150000)
        child(contact, 'kd', 60)
        child(contact, 'max_vel', 0.05)
        child(contact, 'min_depth', 0.00001)
    return part


def rigid(model, name, x, mass, dims, com_x=0):
    link = child(model, 'link', name=name)
    pose(link, (x, 0, 36))
    inertial = child(link, 'inertial')
    pose(inertial, (com_x, 0, -5))
    child(inertial, 'mass', mass)
    inertia = child(inertial, 'inertia')
    dx, dy, dz = metres(dims)
    for key, a, b in [('ixx', dy, dz), ('iyy', dx, dz), ('izz', dx, dy)]:
        child(inertia, key, mass * (a*a + b*b) / 12)
    return link


def joint(model, name, parent, daughter, slide):
    j = child(model, 'joint', name=name, type='prismatic' if slide else 'revolute')
    child(j, 'parent', parent)
    child(j, 'child', daughter)
    # SDF 1.6 expresses joint poses in the child link's frame.
    pose(j, (0 if slide else -25, 0, 0))
    axis = child(j, 'axis')
    child(axis, 'xyz', '1 0 0' if slide else '0 0 1')
    limit = child(axis, 'limit')
    child(limit, 'lower', -0.0005 if slide else -0.38)
    child(limit, 'upper', 0.021 if slide else 0.38)
    child(limit, 'effort', 20 if slide else 0.45)


def plate_parts(link, i):
    # C3 at the tail through C0 at the instrumented nose.
    end = i in (0, 3)
    sign = -1 if i == 0 else 1
    x_pad = sign * 7 if end else 0
    shape(link, 'pad', (x_pad, 0, -32), (29 if end else 20, 88, 8), mu=0.095)
    shape(link, 'skid', (x_pad, 0, -29), (29 if end else 20, 88, 4), DARK)
    shape(link, 'bulkhead', (0, 0, -1), (6, 98, 53))
    shape(link, 'plate', (0, 0, -1), (6, 98, 53), DARK)
    shape(link, 'stripe', (0, 0, 26), (6.3, 84, 1.7), TEAL if end else EDGE)
    for j in range(3):
        shape(link, f'scale_{j}', (x_pad + 6*(j-1), 0, -33.4), (3, 84, 5),
              RUBBER, (0, -0.35, 0))
    for side, y in [('left', 1), ('right', -1)]:
        shape(link, side + '_stud', (0, y*42, 26.5), (2.3, 3), ALLOY)
        shape(link, side + '_cap', (0, y*49, 12), (2.2, 2), ALLOY, (HALF_PI, 0, 0))
        if end:
            shape(link, side + '_rail', (sign*7, y*46.7, -5), (14, 11, 9), EDGE)
            for j in range(5):
                shape(link, f'{side}_grip_{j}', (sign*(16.7 + 8*j), y*46.7, -5),
                      (8, 12, 7), [ALLOY, IVORY, ALLOY, IVORY, TEAL][j])
        if i < 3:
            # Alternating ridges and overlapping, narrower inner sleeves.
            for j in range(13):
                ridge = j % 2 == 0
                shape(link, f'{side}_fold_{j}', (4 + 3*(j+1), y*27, 0),
                      (19, 4.6) if ridge else (15, 12.4), IVORY if ridge else '788D99',
                      (0, HALF_PI, 0))
    if i in (1, 2):
        shape(link, 'sensor_clip', (0, 0, 27), (6.5, 13, 6), EDGE)
    if i == 1:
        for j in range(7):
            shape(link, f'strain_{j}', (50*(j+0.5)/7, 0, 27), (10, 6, 2), GOLD)


def head(link):
    shape(link, 'nose_collision', (62, 0, -10), (120, 76, 35))
    shape(link, 'lidar_collision', (71, 0, 23), (21, 30.3))
    shape(link, 'base', (57, 0, -12), (111, 73, 25), DARK)
    shape(link, 'cover', (54, 0, 4), (105, 76, 9), EDGE)
    shape(link, 'bezel', (112, 0, -9), (10, 65, 28), DARK)
    shape(link, 'lens_mount', (117, 0, -4), (9, 6), ALLOY, (0, HALF_PI, 0))
    shape(link, 'lens_rim', (120, 0, -4), (7.5, 4), RUBBER, (0, HALF_PI, 0))
    shape(link, 'glass', (122, 0, -4), (5.8, 2), BLUE, (0, HALF_PI, 0))
    for sign in [-1, 1]:
        shape(link, f'lamp{sign}', (118, sign*23, -4), (3.2, 3), GOLD, (0, HALF_PI, 0))
        shape(link, f'trim{sign}', (71, sign*37, -5), (70, 2, 4), TEAL)
        shape(link, f'bolt{sign}', (16, sign*27, 9), (2.5, 2), ALLOY)
    for label, z, r, h, color in [('socket', 15, 23, 13, DARK), ('rim', 22, 22, 3, TEAL),
                                  ('scan', 28.5, 19.5, 10, RUBBER), ('lid', 35.9, 21, 4.8, EDGE)]:
        shape(link, label, (71, 0, z), (r, h), color)

def sensor(link, name, kind, xyz, rate, rpy=(0, 0, 0)):
    s = child(link, 'sensor', name=name, type=kind)
    pose(s, xyz, rpy)
    child(s, 'always_on', 'true')
    child(s, 'update_rate', rate)
    child(s, 'visualize', 'false')
    return s


def ros_sensor(s, driver, frame, topic=None):
    plugin = child(s, 'plugin', name=s.get('name') + '_driver',
                   filename='libgazebo_ros_' + driver + '.so')
    ros = child(plugin, 'ros')
    child(ros, 'namespace', '/crawler')
    if topic:
        child(ros, 'remapping', '~/out:=' + topic)
    child(plugin, 'frame_name', frame)
    return plugin


def camera(link, overview=False):
    if overview:
        name, frame, resolution = 'overview', 'overview_optical_frame', (960, 540)
        s = sensor(link, name, 'camera', CAMERA_XYZ, 15, CAMERA_RPY)
    else:
        name, frame, resolution = 'camera', 'camera_optical_frame', (480, 270)
        s = sensor(link, name, 'camera', (123, 0, -4), 10)
    cam = child(s, 'camera')
    child(cam, 'horizontal_fov', 1.03 if overview else 1.18)
    image = child(cam, 'image')
    child(image, 'width', resolution[0])
    child(image, 'height', resolution[1])
    child(image, 'format', 'R8G8B8')
    clip = child(cam, 'clip')
    child(clip, 'near', 0.008)
    child(clip, 'far', 8)
    child(ros_sensor(s, 'camera', frame), 'camera_name', name)


def instruments(link, rgb):
    imu = sensor(link, 'head_imu', 'imu', (55, 0, 0), 100)
    definition = child(imu, 'imu')
    for measurement, stddev in [('angular_velocity', 0.0002), ('linear_acceleration', 0.002)]:
        fields = child(definition, measurement)
        for axis in 'xyz':
            noise = child(child(fields, axis), 'noise', type='gaussian')
            child(noise, 'mean', 0)
            child(noise, 'stddev', stddev)
    child(ros_sensor(imu, 'imu_sensor', 'imu_link', 'imu'), 'initial_orientation_as_reference', 'false')
    laser = sensor(link, 'head_laser', 'ray', (71, 0, 31), 10)
    ray = child(laser, 'ray')
    scan = child(child(ray, 'scan'), 'horizontal')
    child(scan, 'samples', 360)
    child(scan, 'resolution', 1)
    child(scan, 'min_angle', -pi)
    child(scan, 'max_angle', pi - pi/180)
    limits = child(ray, 'range')
    child(limits, 'min', 0.04)
    child(limits, 'max', 6.0)
    child(limits, 'resolution', 0.001)
    child(ros_sensor(laser, 'ray_sensor', 'laser', 'scan'), 'output_type', 'sensor_msgs/LaserScan')
    if rgb:
        camera(link)


def crawler(world, options):
    model = child(world, 'model', name='hdu_crawler')
    pose(model, (0, 0, 0.3))
    child(model, 'allow_auto_disable', 'false')
    for i in range(4):
        x = 50*i - 75
        mass = [0.165, 0.08, 0.08, 0.205][i]
        name = f'c{3-i}'
        link = rigid(model, name, x, mass, (115 if i == 3 else 37, 94, 52),
                     18 if i == 3 else 0)
        plate_parts(link, i)
        if i == 3:
            head(link)
            if options['sensors']:
                instruments(link, options['camera'])
            continue
        bridge = f'bridge_{i+1}'
        slider = rigid(model, bridge, x+25, 0.05, (42, 90, 38))
        # A compact core gives the inflated body a collision envelope.
        shape(slider, 'core', (0, 0, 0), (40, 90, 36))
        joint(model, f'slide_{i+1}', name, bridge, True)
        joint(model, f'bend_{i+1}', bridge, f'c{2-i}', False)
    plugin = child(model, 'plugin', name='pneumatics', filename='libhdu_pneumatics.so')
    child(child(plugin, 'ros'), 'namespace', '/crawler')
    for key in ('period', 'cycles', 'pressure_kpa', 'grip_kpa', 'delay', 'speed', 'turn', 'animate'):
        child(plugin, key, str(options[key]).lower())


# Both Gazebo's GUI and the optional independent recording camera use this view.
CAMERA_XYZ = (355, -545, 395)
CAMERA_RPY = (0, 0.56, 1.955)


def bench(world, course, overview):
    table = child(world, 'model', name='test_bench')
    child(table, 'static', 'true')
    deck = child(table, 'link', name='mat')
    shape(deck, 'ground', (0, 0, -25), (5000, 4000, 50), mu=4)
    shape(deck, 'mat', (0, 0, -25), (5000, 4000, 50), '314451')
    # A 50 mm cutting-mat grid, centreline and two 200 mm travel markers.
    for i in range(-12, 18):
        shape(deck, f'x{i}', (50*i, 0, 0.05), (0.65, 860, 0.08), '425968')
    for j in range(-8, 9):
        shape(deck, f'y{j}', (125, 50*j, 0.1), (1450, 0.65, 0.08), '425968')
    shape(deck, 'ruler', (120, -109, 0.2), (740, 1.2, 0.1), ALLOY)
    for j in range(-15, 56):
        length = 15 if j % 5 == 0 else 6
        shape(deck, f'tick{j}', (10*j-75, -109-length/2, 0.25), (1.2, length, 0.1), ALLOY)
    for label, x, color in [('start', -75, GOLD), ('target', 125, TEAL)]:
        shape(deck, label, (x, 0, 0.35), (2, 255, 0.16), color)
        shape(deck, label + '_tab', (x, -125, 0.4), (11, 6, 0.15), color)
    if overview:
        camera(deck, True)
    # Physical low rails give the LiDAR targets even on the open bench.
    for sign in [-1, 1]:
        for axis, xyz, dims in [('x', (130+sign*760, 0, 56), (20, 930, 112)),
                                ('y', (130, sign*455, 56), (1500, 20, 112))]:
            label = f'rail_{axis}_{sign}'
            shape(deck, label, xyz, dims, EDGE)
            shape(deck, label, xyz, dims)
    if course == 'rubble':
        debris = [
            (230, 141, 107, 98, 85, -0.21), (350, -142, 156, 126, 110, 0.10),
            (409, 142, 145, 132, 68, 0.13), (522, 12, 88, 83, 122, -0.34),
            (-164, 168, 119, 74, 70, 0.52), (-48, 241, 178, 97, 88, -0.43),
            (266, -246, 93, 77, 72, -0.25), (500, 202, 111, 90, 109, 0.7)]
        for i, (x, y, dx, dy, dz, yaw) in enumerate(debris):
            for color in [None, ['989894', 'AA7E63', '777F87'][i % 3]]:
                shape(deck, f'block{i}', (x, y, dz/2), (dx, dy, dz), color, (0, 0, yaw))


def make_world(*, course='bench', gait='forward', cycles=4, period=4.0, pressure_kpa=21.0,
               grip_kpa=40.0, delay=0.0, sensors=True, camera=False, overview=False,
               animate=True, fast=False):
    from math import isfinite
    if not all(map(isfinite, [period, pressure_kpa, grip_kpa, delay])) or not (
            2.0 <= period <= 60 and 0 <= pressure_kpa <= 25 and 0 <= grip_kpa <= 40
            and 0 <= delay <= 120 and 0 <= cycles <= 100000):
        raise ValueError('Use period 2..60 s, supply 0..25 kPa, grip 0..40 kPa, '
                         'delay 0..120 s and 0..100000 cycles.')
    if course not in ('bench', 'rubble'):
        raise ValueError('Unknown course')
    if camera and not sensors:
        raise ValueError('camera:=true requires sensors:=true')
    speed, turn = {'idle': (0, 0), 'forward': (1, 0), 'reverse': (-1, 0),
                   'left': (1, 0.38), 'right': (1, -0.38)}[gait]
    root = ET.Element('sdf', version='1.6')
    world = child(root, 'world', name='hdu')
    child(world, 'gravity', '0 0 -9.81')
    physics = child(world, 'physics', name='bench_ode', type='ode')
    child(physics, 'max_step_size', 0.001)
    child(physics, 'real_time_update_rate', 0 if fast else 1000)
    ode = child(physics, 'ode')
    solver = child(ode, 'solver')
    child(solver, 'type', 'quick')
    child(solver, 'iters', 100)
    child(solver, 'sor', 1.0)
    constraints = child(ode, 'constraints')
    child(constraints, 'cfm', 1e-7)
    child(constraints, 'erp', 0.2)
    scene = child(world, 'scene')
    child(scene, 'ambient', '0.55 0.60 0.65 1')
    child(scene, 'background', '0.78 0.85 0.89 1')
    child(scene, 'grid', 'false')
    child(scene, 'shadows', 'true')
    light = child(world, 'light', name='lab', type='directional')
    pose(light, (0, 0, 1800))
    child(light, 'cast_shadows', 'true')
    child(light, 'diffuse', '0.78 0.76 0.72 1')
    child(light, 'specular', '0.16 0.18 0.2 1')
    child(light, 'direction', '-0.35 0.5 -0.85')
    user = child(child(world, 'gui'), 'camera', name='user_camera')
    pose(user, CAMERA_XYZ, CAMERA_RPY)
    child(user, 'view_controller', 'orbit')
    bench(world, course, overview)
    crawler(world, locals())
    ET.indent(root)
    return ET.tostring(root, encoding='unicode')
