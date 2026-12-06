"""Render recorded AEB diagnostic geometry using equal axes in meters."""
from __future__ import annotations

from math import ceil, floor, isfinite

from .errors import AnalysisError, INTERNAL_ERROR


STYLES = {
    'imu_path': ('#2464ad', 'IMU path'),
    'imu_polygon': ('#719fce', 'IMU swept outlines'),
    'imu_objects': ('#218263', 'AEB objects'),
    'mpc_path': ('#235348', 'MPC path'),
    'mpc_polygon': ('#79a893', 'MPC swept outlines'),
    'mpc_objects': ('#218263', 'MPC objects'),
    'hulls': ('#ae6424', 'Recorded obstacle hulls'),
    'predicted_box': ('#743e9c', 'Selected prediction box'),
    'collision_point': ('#c32142', 'Recorded collision point'),
}


def render(scene, output):
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError as exc:
        raise AnalysisError(INTERNAL_ERROR, 'AEB plot requires Pillow. Omit --plot for JSON geometry.') from exc
    image = Image.new('RGB', (1200, 800), '#f5f7fa')
    draw = ImageDraw.Draw(image)
    title = ImageFont.load_default(size=28)
    normal = ImageFont.load_default(size=17)
    small = ImageFont.load_default(size=14)
    ink = '#17273c'
    draw.text((42, 28), 'AEB collision evidence', fill=ink, font=title)
    draw.text((43, 70), scene['marker']['log_time'], fill='#465a72', font=normal)
    draw.text((43, 98), 'Top view in base_link | X forward, Y left', fill='#465a72', font=small)
    layers = scene['layers']
    points = [(0, 0)] + [(x, y) for layer in layers for x, y, _ in layer['points_m']]
    min_x, max_x = min(x for x, _ in points), max(x for x, _ in points)
    min_y, max_y = min(y for _, y in points), max(y for _, y in points)
    left, top, right, bottom = 74, 150, 797, 716
    center_x = (min_x + max_x) / 2
    center_y = (min_y + max_y) / 2
    scale = min((bottom-top) / (max_x-min_x+2), (right-left) / (max_y-min_y+2))
    if not isfinite(scale) or scale <= 0:
        raise AnalysisError(INTERNAL_ERROR, 'AEB plot geometry is outside the supported coordinate range')

    def screen(x, y):
        return ((left+right)/2 - (y-center_y)*scale, (top+bottom)/2 - (x-center_x)*scale)

    draw.rectangle((left, top, right, bottom), outline='#aab8c9', fill='#ffffff')
    step = max(1, ceil(50 / scale))
    for x in range(ceil((center_x-(bottom-top)/2/scale)/step)*step,
                   floor((center_x+(bottom-top)/2/scale)/step)*step+1, step):
        _, py = screen(x, center_y)
        draw.line((left, py, right, py), fill='#d9e2ed' if x else '#9baec2')
        draw.text((left-6, py), str(x), fill=ink, font=small, anchor='rm')
    for y in range(ceil((center_y-(right-left)/2/scale)/step)*step,
                   floor((center_y+(right-left)/2/scale)/step)*step+1, step):
        px, _ = screen(center_x, y)
        draw.line((px, top, px, bottom), fill='#d9e2ed' if y else '#9baec2')
        draw.text((px, bottom+7), str(y), fill=ink, font=small, anchor='mt')
    draw.text((left, top-25), 'Forward (m)', fill=ink, font=small)
    draw.text(((left+right)/2, 757), 'Lateral (m), positive left', fill=ink, font=normal, anchor='mt')

    draw.rounded_rectangle((825, top, 1158, bottom), radius=12, fill='#e8eef6')
    draw.text((849, 173), 'Recorded layers', fill=ink, font=normal)
    legend = {}
    for namespace, style in STYLES.items():
        color, label = style
        for layer in layers:
            if layer['namespace'] != namespace:
                continue
            pixels = [screen(x, y) for x, y, _ in layer['points_m']]
            legend[namespace] = (color, label)
            if layer['kind'] == 'line_strip' and len(pixels) > 1:
                draw.line(pixels, fill=color, width=3)
            elif layer['kind'] == 'line_list':
                for first, second in zip(pixels[::2], pixels[1::2]):
                    draw.line((first, second), fill=color, width=1 if namespace.endswith('_polygon') else 2)
            else:
                radius = 6 if layer['kind'] == 'point' else 3
                for x, y in pixels:
                    draw.ellipse((x-radius, y-radius, x+radius, y+radius), fill=color,
                                 outline='#ffffff' if radius == 6 else None)
    ego_x, ego_y = screen(0, 0)
    draw.polygon([(ego_x, ego_y-8), (ego_x-7, ego_y+6), (ego_x+7, ego_y+6)], fill=ink)
    legend['ego'] = (ink, 'Ego reference point')
    for index, (color, label) in enumerate(legend.values()):
        y = 220 + 28*index
        draw.line((849, y+8, 876, y+8), fill=color, width=4)
        draw.text((887, y), label, fill=ink, font=small)

    speed = scene['obstacle_speed']
    if speed:
        text_y = 236 + 28*len(legend)
        draw.text((849, text_y), 'AEB obstacle speed (m/s)', fill=ink, font=normal)
        for index, (key, label) in enumerate((('closest_object_velocity_mps', 'Used by AEB'),
                                               ('closest_pointcloud_velocity_mps', 'Point cloud'),
                                               ('closest_predicted_velocity_mps', 'Prediction'))):
            speed_value = speed['data'].get(key)
            value = f'{speed_value:.2f}' if speed_value is not None else 'Unavailable'
            draw.text((849, text_y+36+27*index), label, fill=ink, font=small)
            draw.text((1130, text_y+36+27*index), value, fill=ink, font=small, anchor='rt')
    image.save(output, format='PNG')
