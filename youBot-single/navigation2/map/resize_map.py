#!/usr/bin/env python3
"""
地图分辨率缩放脚本

将 ROS 导航地图 (PGM + YAML) 进行分辨率缩放，支持提升或降低分辨率。
原则：有占用点，就填充为占用点。

  - 提升分辨率 (upscale):   0.01 → 0.005 (图像变大, 更精细)
  - 降低分辨率 (downscale): 0.01 → 0.02  (图像变小, 更粗糙)

用法：
  # 放大 2 倍 (提升分辨率)
  python3 resize_map.py --scale 2

  # 缩小 2 倍 (降低分辨率)
  python3 resize_map.py --scale 0.5

  # 通过指定目标分辨率（米/像素）
  python3 resize_map.py --resolution 0.005

  # 指定输入输出目录
  python3 resize_map.py --map-dir . --output-dir ./resized --scale 4
"""

import os
import sys
import numpy as np
from PIL import Image


def parse_yaml(filepath):
    """手动解析 YAML 文件，保留原始格式"""
    meta = {}
    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            if ':' in line:
                key, _, value = line.partition(':')
                key = key.strip()
                value = value.strip()
                # 尝试转换为数字
                try:
                    if '.' in value:
                        value = float(value)
                    else:
                        value = int(value)
                except ValueError:
                    pass
                # 处理列表: [a, b, c]
                if isinstance(value, str) and value.startswith('[') and value.endswith(']'):
                    parts = value.strip('[]').split(',')
                    parsed = []
                    for p in parts:
                        p = p.strip()
                        try:
                            if '.' in p:
                                parsed.append(float(p))
                            else:
                                parsed.append(int(p))
                        except ValueError:
                            parsed.append(p)
                    value = parsed
                meta[key] = value
    return meta


def write_yaml(filepath, meta, comments=None):
    """将元数据写为 YAML 格式"""
    lines = []
    if comments:
        for c in comments:
            lines.append(f'# {c}')
    
    for key, value in meta.items():
        if isinstance(value, list):
            value_str = '[' + ', '.join(str(v) for v in value) + ']'
        elif isinstance(value, float):
            value_str = f'{value}'
        elif isinstance(value, bool):
            value_str = 'true' if value else 'false'
        else:
            value_str = str(value)
        lines.append(f'{key}: {value_str}')
    
    with open(filepath, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def resize_map(image_data, scale_factor):
    """缩放地图分辨率
    
    支持向上采样 (scale_factor > 1) 和向下采样 (scale_factor < 1)。
    
    向上采样：最近邻插值，每个像素扩展为 scale × scale 块。
    向下采样：将图像分块，每块取最小值（0=占用 < 205=空闲 < 254=未知），
             即只要块内有一个占用点，输出就是占用点。
    有占用点，就填充为占用点。
    """
    if scale_factor == 1:
        return image_data.copy()
    
    if scale_factor > 1:
        # 向上采样：最近邻插值
        sf = int(scale_factor)
        return np.repeat(np.repeat(image_data, sf, axis=0), sf, axis=1)
    else:
        # 向下采样：块状最小值池化
        sf = int(round(1.0 / scale_factor))
        h, w = image_data.shape
        # 裁剪到能被 sf 整除
        h_crop = h - (h % sf)
        w_crop = w - (w % sf)
        cropped = image_data[:h_crop, :w_crop]
        # 重塑为 (h_crop//sf, sf, w_crop//sf, sf) 然后取每个块的最小值
        # 0=占用 < 205=空闲 < 254=未知，取最小值即保留占用
        reshaped = cropped.reshape(h_crop // sf, sf, w_crop // sf, sf)
        return reshaped.min(axis=(1, 3)).astype(np.uint8)


def main():
    import argparse

    parser = argparse.ArgumentParser(description='地图分辨率增强工具')
    parser.add_argument('--map-dir', type=str,
                        default=os.path.dirname(os.path.abspath(__file__)),
                        help='地图文件夹路径 (包含 map.pgm 和 map.yaml, 默认: 脚本所在目录)')
    parser.add_argument('--output-dir', type=str, default=None,
                        help='输出文件夹路径 (默认: map_dir)')
    parser.add_argument('--scale', type=float, default=None,
                        help='缩放倍数, >1 提升分辨率 (如 2), <1 降低分辨率 (如 0.5)')
    parser.add_argument('--resolution', type=float, default=None,
                        help='目标分辨率 (米/像素), 小于当前值则提升分辨率, 大于则降低')
    parser.add_argument('--output-name', type=str, default='map_high_res',
                        help='输出文件名前缀 (默认: map_high_res)')
    parser.add_argument('--dry-run', action='store_true',
                        help='仅预览, 不实际生成文件')

    args = parser.parse_args()

    map_dir = args.map_dir
    output_dir = args.output_dir or map_dir

    pgm_path = os.path.join(map_dir, 'map.pgm')
    yaml_path = os.path.join(map_dir, 'map.yaml')

    if not os.path.exists(pgm_path):
        print(f"错误: 找不到地图文件 {pgm_path}")
        sys.exit(1)
    if not os.path.exists(yaml_path):
        print(f"错误: 找不到地图描述文件 {yaml_path}")
        sys.exit(1)

    # 读取 YAML
    print(f"读取地图描述: {yaml_path}")
    map_meta = parse_yaml(yaml_path)
    
    current_resolution = map_meta['resolution']
    mode = map_meta.get('mode', 'trinary')
    negate = map_meta.get('negate', 0)

    print(f"  当前分辨率: {current_resolution} m/像素")
    print(f"  模式: {mode}")
    print(f"  negate: {negate}")

    # 确定缩放倍数
    if args.scale is not None:
        scale_factor = args.scale
        if scale_factor <= 0:
            print(f"错误: 缩放倍数必须 > 0, 当前: {scale_factor}")
            sys.exit(1)
        actual_resolution = current_resolution / scale_factor
        direction = "提升" if scale_factor > 1 else "降低"
        print(f"  缩放倍数: {scale_factor}x ({direction}分辨率)")
        print(f"  新分辨率: {actual_resolution} m/像素")
    elif args.resolution is not None:
        target_resolution = args.resolution
        if target_resolution <= 0:
            print(f"错误: 目标分辨率必须 > 0")
            sys.exit(1)
        scale_factor = current_resolution / target_resolution
        direction = "提升" if scale_factor > 1 else "降低"
        print(f"  目标分辨率: {target_resolution} m/像素 ({direction}分辨率)")
        # 只支持整数倍缩放，取最接近的整数倍
        if scale_factor >= 1:
            scale_factor = round(scale_factor)
            if scale_factor < 1:
                scale_factor = 1
        else:
            scale_factor = 1.0 / round(1.0 / scale_factor)
            if scale_factor > 1:
                scale_factor = 1.0
        actual_resolution = current_resolution / scale_factor
        print(f"  实际分辨率: {actual_resolution} m/像素 ({scale_factor}x, "
              f"误差: {abs(target_resolution - actual_resolution) / target_resolution * 100:.2f}%)")
        if scale_factor == 1:
            print("  警告: 目标分辨率与当前分辨率差异太小, 实际倍数为 1")
    else:
        parser.error("请指定 --scale (缩放倍数) 或 --resolution (目标分辨率)")

    if args.dry_run:
        print("\n预览模式, 跳过文件生成")
        return

    # 读取 PGM
    print(f"\n读取地图: {pgm_path}")
    img = Image.open(pgm_path)
    map_data = np.array(img, dtype=np.uint8)
    print(f"  原始尺寸: {img.width} x {img.height} 像素")

    # 统计像素分布
    n_occupied = int(np.sum(map_data == 0))
    n_free = int(np.sum(map_data == 205))
    n_unknown = int(np.sum(map_data == 254))
    n_other = int(map_data.size - n_occupied - n_free - n_unknown)
    print(f"  像素统计:")
    print(f"    占用 (0):   {n_occupied:>8} ({n_occupied/map_data.size*100:5.2f}%)")
    print(f"    空闲 (205): {n_free:>8} ({n_free/map_data.size*100:5.2f}%)")
    print(f"    未知 (254): {n_unknown:>8} ({n_unknown/map_data.size*100:5.2f}%)")
    if n_other > 0:
        print(f"    其他:      {n_other:>8} ({n_other/map_data.size*100:5.2f}%)")

    # 缩放
    direction = "提升" if scale_factor > 1 else "降低" if scale_factor < 1 else "不变"
    print(f"\n正在{direction}分辨率, 缩放 {scale_factor}x ...")
    new_map = resize_map(map_data, scale_factor)
    new_height, new_width = new_map.shape
    print(f"  新尺寸: {new_width} x {new_height} 像素")
    
    # 预估文件大小
    estimated_size_mb = new_map.nbytes / (1024 * 1024)
    print(f"  预估 PGM 文件大小: {estimated_size_mb:.1f} MB")

    # 更新 YAML 元数据
    new_resolution = current_resolution / scale_factor
    map_meta['resolution'] = new_resolution
    map_meta['image'] = f'{args.output_name}.pgm'
    # 注意: origin 保持不变 (地图坐标系原点不变)

    # 保存新地图
    os.makedirs(output_dir, exist_ok=True)
    output_pgm = os.path.join(output_dir, f'{args.output_name}.pgm')
    output_yaml = os.path.join(output_dir, f'{args.output_name}.yaml')

    print(f"\n保存 PGM: {output_pgm}")
    new_img = Image.fromarray(new_map, mode='L')
    new_img.save(output_pgm)

    print(f"保存 YAML: {output_yaml}")
    write_yaml(output_yaml, map_meta)

    print(f"\n{'='*50}")
    print(f"  完成!")
    print(f"  原始: 分辨率={current_resolution} m/像素, 尺寸={img.width}x{img.height}")
    print(f"  新图: 分辨率={new_resolution} m/像素, 尺寸={new_width}x{new_height}")
    print(f"  缩放倍数: {scale_factor}x ({direction})")
    print(f"{'='*50}")


if __name__ == '__main__':
    main()
