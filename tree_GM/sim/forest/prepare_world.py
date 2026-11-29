"""为本轮 Gazebo Classic 仿真准备 CTU MRS 的原版 500 棵树场景。

来源 https://github.com/ctu-mrs/mrs_gazebo_common_resources/blob/master/worlds/forest.world
上游 world 的 Git blob 为 70ed7e5e8a703a3e652bb8a7e7938d4d79fbdbc1，授权见同目录 LICENSE。
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import NamedTemporaryFile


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
