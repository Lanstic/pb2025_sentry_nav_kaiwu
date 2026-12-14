"""Render measured Gazebo traces, no ROS or Gazebo required during playback."""
import argparse
from functools import lru_cache
import json
from math import atan2, cos, hypot, pi, sin
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SCENES = {'inner': '内角左转', 'outer': '外角右转', 'parallel': '沿墙直行'}
BG, PANEL, LINE = '#091421', '#101f30', '#263b50'
TEXT, MUTED, GOLD, BLUE = '#f2f6ff', '#a5bbd0', '#ffc86b', '#70aaff'
COLORS = ['#ff9475', '#44e1bf']
W, H = 1280, 800


@lru_cache(None)
def font(size, bold):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-'
                              + ('Bold' if bold else 'Regular')+'.ttc', size, index=2)


def label(d, x, y, text, size=18, color=TEXT, bold=False, anchor='lm'):
    d.text((x, y), text, fill=color, font=font(size, bold), anchor=anchor)


def dot(d, x, y, r, color, edge=None):
    d.ellipse((x-r, y-r, x+r, y+r), fill=color, outline=edge, width=2)


def arrow(d, x, y, angle, length, color):
    u, v = cos(angle), -sin(angle)
    a, b = x+u*length, y+v*length
    d.line((x, y, a, b), color, 4)
    d.polygon([(a, b), (a-11*u+6*v, b-11*v-6*u), (a-11*u-6*v, b-11*v+6*u)], color)


def view(src, scene, joint=False):
    tags = ('live', 'livef') if joint else ('base', 'smooth')
    titles = (['A    逐步更新关节角', 'B    逐步更新关节角 + 平滑'] if joint else
              ['A    未补偿', 'B    离散相位补偿 + 平滑'])
    folders = [src/(tag+'_'+scene) for tag in tags]
    data = [np.genfromtxt(p/'trace.csv', delimiter=',', names=True) for p in folders]
    meta = [json.loads((p/'summary.json').read_text()) for p in folders]
    world = json.loads((folders[0]/'scene.json').read_text())
    path = np.array(world['path'])
    duration = max(t['t'][-1] for t in data)
    mid = (path.min(0)+path.max(0))/2
    scale = min(552/(np.ptp(path[:, 0])+1.8), 388/(np.ptp(path[:, 1])+1.7))

    def xy(x, y):
        return round(305+(x-mid[0])*scale), round(196-(y-mid[1])*scale)

    sheet = Image.new('RGB', (W, H), BG)
    d = ImageDraw.Draw(sheet)
    label(d, 28, 35, '自转导航   /   '+SCENES[scene], 27, bold=True)
    label(d, 400, 36, 'Gazebo Fortress    ·    Nav2 MPPI    /    5 rad/s    /    位姿延迟 40 ms', 18, MUTED)
    for x, title, c in [(30, '参考路径', MUTED), (194, '底盘 +X', GOLD), (346, '云台 +Y', BLUE),
                        (495, '实际速度方向', TEXT), (713, '基线轨迹', COLORS[0]), (893, '修正轨迹', COLORS[1])]:
        d.line((x, 86, x+26, 86), c, 4)
        label(d, x+36, 85, title, 17, c)
    floor = Image.new('RGB', (610, 392), PANEL)
    f = ImageDraw.Draw(floor)
    for i in np.arange(-6., 7., .5):
        f.line([xy(i, -8), xy(i, 8)], LINE)
        f.line([xy(-8, i), xy(8, i)], LINE)
    for a, b, c, e in world['walls']:
        f.rectangle([xy(a, e), xy(c, b)], fill='#42566a', outline='#627b90')
    for a, b in zip(path[::6], path[3::6]):
        f.line([xy(*a), xy(*b)], MUTED, 3)
    dot(f, *xy(*path[0]), 5, MUTED)
    dot(f, *xy(*path[-1]), 10, PANEL, TEXT)
    dot(f, *xy(*path[-1]), 3, TEXT)
    f.line((24, 360, 24+scale*.5, 360), TEXT, 2)
    label(f, 24, 342, '0.5 m', 14)
    label(d, 28, 646, '实际速度方向相对指令的误差绝对值    /    速度低于 0.10 m/s 时留空', 17, MUTED)
    for v in (0, 10, 20):
        y = 765-v*3.5
        d.line((75, y, 1245, y), LINE)
        label(d, 29, y, f'{v}°', 15, MUTED)
    for k, t in enumerate(data):
        x, color = 20+630*k, COLORS[k]
        label(d, x+8, 135, titles[k], 21, color, True)
        label(d, x+594, 135, f"方向误差 P95   {meta[k]['velocity95_deg']:.2f}°", 19, color, True, 'rm')
        for j, title in enumerate(['线速度  m/s', '自转  rad/s', '方向误差', '车身间隙  m']):
            label(d, x+10+j*151, 571, title, 15, MUTED)
        prev = None
        for tm, err in zip(t['t'], t['velocity_error']):
            if np.isfinite(err):
                point = (75+1170*tm/duration, 765-3.5*min(27, abs(err)))
                if prev:
                    d.line([prev, point], color, 2)
                prev = point
            else:
                prev = None

    def frame(i):
        im = sheet.copy()
        d = ImageDraw.Draw(im)
        tm = min((i+1)/20, duration)
        label(d, 1242, 35, f'{tm:05.2f} s', 23, TEXT, True, 'rm')
        x = 75+1170*tm/duration
        d.line((x, 665, x, 774), TEXT, 2)
        for k, t in enumerate(data):
            x, color = 20+630*k, COLORS[k]
            j = min(i, len(t)-1)
            a = t[j]
            layer = floor.copy()
            g = ImageDraw.Draw(layer)
            track = [xy(*z) for z in zip(t['x'][:j+1], t['y'][:j+1])]
            if j:
                g.line(track, color, 4)
            u, v = track[-1]
            r = scale*.4
            dot(g, u, v, r, BG, color)
            arrow(g, u, v, a['yaw'], r*.95, GOLD)
            speed = hypot(a['vx'], a['vy'])
            if speed > .025:
                arrow(g, u, v, atan2(a['vy'], a['vx']), r*1.75, TEXT)
            arrow(g, u, v, a["yaw"]+a["q"]+pi/2, r*1.22, BLUE)
            dot(g, u, v, 4, color)
            im.paste(layer, (x, 156))
            err = a['velocity_error']
            for m, value in enumerate([f'{speed:.3f}', f"{a['wz']:.3f}",
                                       f'{abs(err):.1f}°' if np.isfinite(err) else '—',
                                       f"{a['clearance']:.3f}"]):
                label(d, x+10+151*m, 601, value, 23, color, True)
            if i >= len(t):
                label(d, x+12, 181, '回放结束 · 末帧', 16, color)
        return im
    return frame, max(map(len, data))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('src', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--preview', action='store_true')
    ap.add_argument('--joint', action='store_true')
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.preview:
        view(args.src, 'inner', args.joint)[0](192).save(args.out/'preview.png')
    else:
        with subprocess.Popen(['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo', '-pix_fmt',
                               'rgb24', '-s', f'{W}x{H}', '-framerate', '20', '-i', '-',
                               '-vcodec', 'libx264', '-preset', 'fast', '-crf', '17', '-pix_fmt',
                               'yuv420p', '-movflags', '+faststart', str(args.out/'spin.mp4')],
                              stdin=subprocess.PIPE) as ff:
            for scene in SCENES:
                make, count = view(args.src, scene, args.joint)
                for i in range(count):
                    ff.stdin.write(make(i).tobytes())
            ff.stdin.close()
            if ff.wait():
                raise SystemExit('video encoding failed')
