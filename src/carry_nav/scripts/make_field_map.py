#!/usr/bin/python3
"""由原始场地图生成导航用地图：把场地内侧的边框清空，在场地外围加一圈障碍。

原图的边框画在 2.4m 场地以内（占了 0~2cm），车放在角落启停区中心时
离边框只有 13mm，A* 判定起点在致命区。生成后：场地 0~2.4m 全部按原图，
边框挪到场地外（-pad ~ 0, 2.4 ~ 2.4+pad），原点相应平移。

用法：
  make_field_map.py <in.yaml> <out_dir> [--border-px 2] [--pad 0.05] [--name field]
"""

import argparse
import os

import numpy as np
import yaml


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, idx = [], 0
    while len(tokens) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b'#':
            while data[idx:idx + 1] not in (b'\n', b''):
                idx += 1
            continue
        start = idx
        while not data[idx:idx + 1].isspace():
            idx += 1
        tokens.append(data[start:idx])
    if tokens[0] != b'P5':
        raise ValueError(f'{path} 不是二进制 PGM (P5)')
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError('只支持 8 位 PGM')
    idx += 1
    return np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w).copy()


def write_pgm(path, img):
    h, w = img.shape
    with open(path, 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('in_yaml')
    ap.add_argument('out_dir')
    ap.add_argument('--border-px', type=int, default=2, help='原图内侧边框宽度（像素）')
    ap.add_argument('--pad', type=float, default=0.05, help='场地外障碍圈宽度 m')
    ap.add_argument('--name', default='field')
    args = ap.parse_args()

    with open(args.in_yaml) as f:
        meta = yaml.safe_load(f)
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(args.in_yaml)), img_path)
    img = read_pgm(img_path)
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])

    free = 254
    occ = 0
    b = args.border_px
    if b > 0:
        img[:b, :] = free
        img[-b:, :] = free
        img[:, :b] = free
        img[:, -b:] = free

    p = int(round(args.pad / res))
    out = np.full((img.shape[0] + 2 * p, img.shape[1] + 2 * p), occ, dtype=np.uint8)
    out[p:p + img.shape[0], p:p + img.shape[1]] = img

    os.makedirs(args.out_dir, exist_ok=True)
    pgm_name = f'{args.name}.pgm'
    write_pgm(os.path.join(args.out_dir, pgm_name), out)
    out_meta = dict(meta)
    out_meta['image'] = pgm_name
    out_meta['origin'] = [ox - p * res, oy - p * res, float(meta['origin'][2])]
    with open(os.path.join(args.out_dir, f'{args.name}.yaml'), 'w') as f:
        yaml.safe_dump(out_meta, f, default_flow_style=None, sort_keys=False)

    print(f'{img.shape[1]}x{img.shape[0]} -> {out.shape[1]}x{out.shape[0]}, '
          f'origin {out_meta["origin"]}, 清除内侧边框 {b}px, 外加 {p}px')


if __name__ == '__main__':
    main()
