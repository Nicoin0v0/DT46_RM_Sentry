from pathlib import Path
import math

import yaml
from PIL import Image, ImageDraw


def main():
    # 根据脚本位置找到导航包目录
    package_dir = Path(__file__).resolve().parents[1]
    map_yaml = package_dir / "maps" / "room_19floor.yaml"
    region_yaml = package_dir / "config" / "hole_keepout.yaml"

    # 读取原地图配置和独立的禁行范围
    with map_yaml.open(encoding="utf-8") as file:
        map_config = yaml.safe_load(file)

    with region_yaml.open(encoding="utf-8") as file:
        region = yaml.safe_load(file)

    resolution = float(map_config["resolution"])
    origin = [float(value) for value in map_config["origin"]]
    origin_x, origin_y, origin_yaw = origin

    # 当前工具使用未旋转的地图坐标
    if not all(math.isfinite(value) for value in origin):
        raise ValueError("地图原点参数无效")
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("地图分辨率必须大于零")
    if abs(origin_yaw) > 1e-9:
        raise ValueError("当前生成工具要求地图 origin 的角度为零")

    x_min = float(region["x_min"])
    x_max = float(region["x_max"])
    y_min = float(region["y_min"])
    y_max = float(region["y_max"])

    # 检查禁行矩形是否有效
    bounds = (x_min, x_max, y_min, y_max)
    if not all(math.isfinite(value) for value in bounds):
        raise ValueError("禁行范围必须是有效数字")
    if x_min >= x_max or y_min >= y_max:
        raise ValueError("禁行范围的最小值必须小于最大值")

    # 使用原地图的图片尺寸，使 Mask 和原地图对齐
    image_path = map_yaml.parent / map_config["image"]
    with Image.open(image_path) as original:
        width, height = original.size

    # 将地图坐标转换为栅格位置，边界向外取整
    left = math.floor((x_min - origin_x) / resolution)
    right = math.ceil((x_max - origin_x) / resolution)

    # 图片向下是行号增大，地图向上是 y 坐标增大
    top = height - math.ceil((y_max - origin_y) / resolution)
    bottom = height - math.floor((y_min - origin_y) / resolution)

    if not (0 <= left < right <= width and 0 <= top < bottom <= height):
        raise ValueError("禁行矩形超出了地图范围")

    # 分别生成封洞和开放两组文件
    for state in ("closed", "open"):
        mask = Image.new("L", (width, height), color=255)

        # 白色表示无虚拟禁行，黑色表示禁止通行
        if state == "closed":
            drawing = ImageDraw.Draw(mask)
            drawing.rectangle(
                (left, top, right - 1, bottom - 1),
                fill=0,
            )

        file_stem = f"{map_yaml.stem}_keepout_{state}"
        mask_path = map_yaml.parent / f"{file_stem}.pgm"
        config_path = map_yaml.parent / f"{file_stem}.yaml"

        mask.save(mask_path)

        # 保存 Nav2 Map Server 读取图片所需的地图配置
        mask_config = {
            "image": mask_path.name,
            "mode": "trinary",
            "resolution": resolution,
            "origin": origin,
            "negate": 0,
            "occupied_thresh": 0.65,
            "free_thresh": 0.25,
        }

        with config_path.open("w", encoding="utf-8") as file:
            yaml.safe_dump(mask_config, file, sort_keys=False)

        print(f"已生成 {mask_path}")
        print(f"已生成 {config_path}")


if __name__ == "__main__":
    main()