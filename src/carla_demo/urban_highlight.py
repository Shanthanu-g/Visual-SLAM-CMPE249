"""Make a short annotated excerpt from the recorded urban live pair."""
import argparse
from bisect import bisect_right
import csv
import json
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont


def font(size):
    return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', size)


def render(root):
    manifest = json.loads((root / 'manifest.json').read_text())
    route = np.array(manifest['route']['points'])[:, :2]
    arms = []
    for key, label, color in [('ground_truth', 'Ground truth', '#60caff'), ('orb_slam3', 'ORB-SLAM3', '#ffb05d')]:
        folder = root / key
        with (folder / 'telemetry.csv').open() as handle:
            rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(handle)]
        arms.append(dict(folder=folder, label=label, color=color, rows=rows, times=[r['time_s'] for r in rows],
                         images=sorted((folder / 'frames').glob('*.jpg')),
                         result=json.loads((folder / 'summary.json').read_text())))
    end = max(a['times'][-1] for a in arms)
    event = arms[1]['times'][-1]
    onset = json.loads((arms[1]['folder'] / 'storm.json').read_text())['requested_at_sim_s']
    # Equal video times in both panels. Timestamp jumps are displayed on screen.
    times = sorted(set([i / 5 for first, last in [(onset-3, onset+3), (event-5, event+6), (end-2, end)]
                        for i in range(max(0, int(5*first)), min(int(5*end), int(5*last))+1)]))
    times += [end]*12
    bounds = np.min(route, axis=0), np.ptp(route, axis=0)
    scale = min(290/max(bounds[1][0], 1), 198/max(bounds[1][1], 1))
    fonts = {n: font(n) for n in (16, 19, 22, 26)}
    destination = root / 'urban_highlight.mp4'
    command = ['ffmpeg', '-loglevel','error','-y','-f','rawvideo','-pixel_format','rgb24',
               '-video_size','1280x660','-framerate','5','-i','-','-c:v','libx264','-crf','19',
               '-pix_fmt','yuv420p','-movflags','+faststart',str(destination)]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for t in times:
            canvas = Image.new('RGB', (1280,660), '#101922')
            draw = ImageDraw.Draw(canvas)
            scene = 'Night fog and heavy rain' if t >= onset else 'Daylight'
            draw.text((18,10), f'Town02   |   {manifest["route"]["length_m"]:.0f} m urban route   |   {scene}', font=fonts[26])
            draw.text((1100,13), f't = {t:05.1f} s', font=fonts[22])
            for side, arm in enumerate(arms):
                x = 640 * side
                color = arm['color']
                rows = arm['rows']
                index = max(0, bisect_right(arm['times'], t)-1)
                row = rows[index]
                done = t >= arm['times'][-1]
                image_index = -1 if done else min(len(arm['images'])-1, int(t*5))
                with Image.open(arm['images'][image_index]) as im:
                    canvas.paste(im.crop((0,81,im.width,im.height-40)).resize((630,276)), (x+5,88))
                draw.text((x+17,53), arm['label'], fill=color, font=fonts[26])
                status = arm['result']['outcome'].replace('_',' ').upper() if done else 'Driving'
                draw.text((x+17,378), f'{status}   |   {row["completion"]:.1%} of route', font=fonts[22], fill=color)
                def pixel(xy):
                    u, v = (np.asarray(xy)-bounds[0])*scale
                    return (x+16+u, 430+v)
                draw.line([pixel(p) for p in route], fill='#627180', width=3)
                path = [pixel((r['gt_x'], r['gt_y'])) for r in rows[:index+1:8]]
                point = pixel((row['gt_x'],row['gt_y']))
                draw.line(path+[point], fill=color, width=4)
                u,v = point
                draw.ellipse((u-5,v-5,u+5,v+5), fill='white', outline=color,width=2)
                readings = [f'Path error  {row["cross_track_m"]:+.2f} m',
                            f'Speed  {row["speed_mps"]:.1f} m/s',
                            f'Brake command  {row["brake"]:.0%}']
                if row['localization_valid']:
                    readings.append(f'ORB pose error  {row["position_error_m"]:.2f} m')
                else:
                    readings.append('ORB pose unavailable')
                if done:
                    readings.append('Final observation held')
                for k, reading in enumerate(readings):
                    draw.text((x+320,435+k*33), reading, font=fonts[19])
            draw.text((18,633), 'Map lines show the planned route and actual vehicle travel. Panels share simulation time.', font=fonts[16])
            encoder.stdin.write(canvas.tobytes())
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError('Highlight encoding failed')
    print(destination)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('pair', type=Path)
    render(parser.parse_args().pair)
