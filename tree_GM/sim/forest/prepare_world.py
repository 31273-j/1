"""为本轮 Gazebo Classic 仿真准备 CTU MRS 的原版 500 棵树场景。

来源 https://github.com/ctu-mrs/mrs_gazebo_common_resources/blob/master/worlds/forest.world
上游 world 的 Git blob 为 70ed7e5e8a703a3e652bb8a7e7938d4d79fbdbc1，授权见同目录 LICENSE。
"""
import copy
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import NamedTemporaryFile


def densify_corridor(world, center_x=0.4, y_from=-4.0, y_to=50.0):
    """沿前飞走廊补树：正前方放“挡路树”，两侧按远近分三带填密。

    正前方那几棵必须绕开，用来验证 EGO 是否真的在规划；
    两侧的树保证任意时刻画面里都有近处纹理，避免大空地导致定位漂移。
    """
    trees = [m for m in world.findall("model")
             if (m.get("name") or "").startswith("tree_simple")]
    if not trees:
        return 0
    template = copy.deepcopy(trees[-1])
    rng = random.Random(20261130)
    plan = []
    # 1) 正前方挡路树：单棵卡在航线中心，每 10 米一棵。
    # 不能左右成对摆，否则两棵树加膨胀会连成一堵墙，规划器无路可走。
    y = y_from + 6.0
    while y <= y_to:
        plan.append((center_x + rng.uniform(-0.3, 0.3), y))
        y += 13.0
    # 2) 近带、中带、远带（2026-11-30 降密度：25 厘米净距过不去，树少一半）
    for inner, outer, spacing, skip in ((1.2, 4.0, 3.6, 0.15),
                                        (4.5, 9.0, 6.0, 0.30),
                                        (9.0, 16.0, 9.0, 0.40)):
        y = y_from
        while y <= y_to:
            for side in (-1, 1):
                if rng.random() < skip:
                    continue
                plan.append((center_x + side * rng.uniform(inner, outer),
                             y + rng.uniform(-1.0, 1.0)))
            y += spacing
    for index, (x, y) in enumerate(plan):
        node = copy.deepcopy(template)
        node.set("name", "tree_simple_corridor%d" % index)
        pose = node.find("pose")
        if pose is None:
            pose = ET.SubElement(node, "pose")
        pose.text = "%f %f 0 0 -0 0" % (x, y)
        world.append(node)
    return len(plan)


def prepare_world(destination, forest_passage=False):
    assets = Path(__file__).resolve().parent
    document = ET.parse(assets / "forest.world")
    world = document.getroot().find("world")
    # 上游两个插件服务于 MRS 自己的 TF 和 RViz。机体在本项目的 launch 中单独加载。
    for plugin in world.findall("plugin"):
        if plugin.get("name") in ("mrs_gazebo_static_transform_republisher_plugin",
                                  "mrs_gazebo_rviz_cam_synchronizer"):
            world.remove(plugin)

    # 沿用同一架虚拟飞机的物理步长、重力和机旁视角，树的位置、纹理和碰撞体来自上游。
    bench = ET.parse(assets.parent / "two_poles.world").getroot().find("world")
    for tag in ("gravity", "physics", "gui"):
        previous = world.find(tag)
        if previous is not None:
            world.remove(previous)
        world.append(bench.find(tag))
    if forest_passage:
        # 观察相机从机后左侧同时看见起飞点和树间开口，仅影响 Gazebo 桌面画面。
        world.find("gui/camera/pose").text = "-0.35 7.35 2.2 0 0.29 1.09"

    # 容器与本机的资源目录不同，展开为运行端的绝对路径，避免在线查询模型库。
    resources = {
        "model://tree_simple/scripts": (assets / "scripts").as_uri(),
        "model://tree_simple/materials/textures": (assets / "textures").as_uri(),
        "file://media/materials/scripts/Gazebo.material": "file://media/materials/scripts/gazebo.material",
    }
    for uri in world.iter("uri"):
        if uri.text in resources:
            uri.text = resources[uri.text]

    added = densify_corridor(world)
    print("corridor trees added:", added, flush=True)

    with NamedTemporaryFile(dir=destination.parent, delete=False) as tmp:
        output = Path(tmp.name)
        try:
            document.write(tmp, encoding="utf-8", xml_declaration=True)
        except BaseException:
            output.unlink()
            raise
    output.replace(destination)


if __name__ == "__main__":
    prepare_world(Path(sys.argv[1]), "--forest-passage" in sys.argv[2:])
