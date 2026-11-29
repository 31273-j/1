#!/usr/bin/env python3
"""为仿真镜像准备固定提交及其递归子模块，可在没有 Docker 的情况下单独运行。"""
import fcntl
import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[1]
CONTAINER = ROOT / "sim/container"
ORIGIN = "https://github.com/ArduPilot/ardupilot.git"
BATCH = 128


def git(repo, *args):
    return os.fsdecode(subprocess.check_output(["git", *args], cwd=repo))


def config(repo, key):
    result = subprocess.run(["git", "config", "--local", "--get", key],
                            cwd=repo, stdout=subprocess.PIPE)
    if result.returncode == 1:
        return None
    result.check_returncode()
    return os.fsdecode(result.stdout).rstrip("\n")


def fetch(repo, *args):
    subprocess.run(["bash", str(CONTAINER / "fetch-git.sh"), "fetch",
                    "--no-tags", "--no-recurse-submodules", *args], cwd=repo, check=True)


def missing_blobs(repo, revision):
    listing = git(repo, "rev-list", "--objects", "--missing=print", revision + "^{tree}")
    return [line[1:] for line in listing.splitlines() if re.fullmatch(r"\?[0-9a-f]{40}", line)]


def checkout(repo, url, revision, label):
    repo.mkdir(parents=True, exist_ok=True)
    if not (repo / ".git").exists():
        if any(repo.iterdir()):
            raise ValueError(f"{repo} 已有其他文件，无法作为新的源码缓存")
        git(repo, "init", "-q")
    origin = config(repo, "remote.origin.url")
    if origin is None:
        git(repo, "remote", "add", "origin", url)
    elif origin != url:
        raise ValueError(f"{repo} 的来源和指定来源不一致")

    head = subprocess.run(["git", "rev-parse", "--verify", "--quiet", "HEAD"],
                          cwd=repo, stdout=subprocess.PIPE)
    if head.returncode not in (0, 1):
        head.check_returncode()
    if head.returncode == 0 and head.stdout.decode().strip() != revision:
        raise ValueError(f"{repo} 已经检出其他版本，请保留现场核对")

    # 未完成时先不建立 HEAD 或分支。Git 2.25 才不会把部分提交通告成已拥有完整内容。
    # 先取提交和目录树，之后每个成功的对象批次都保存在此仓库的 .git/objects 下。
    if head.returncode and config(repo, "treegm.metadata") != revision:
        print(f"{label}  下载提交和目录树 {revision[:12]}", flush=True)
        git(repo, "config", "remote.origin.promisor", "true")
        git(repo, "config", "remote.origin.partialclonefilter", "blob:none")
        fetch(repo, "--depth=1", "--filter=blob:none", "--progress", "origin", revision)
        if git(repo, "rev-parse", "--verify", "FETCH_HEAD^{commit}").strip() != revision:
            raise ValueError(f"{label} 返回的提交号与预期不符")
        git(repo, "config", "treegm.metadata", revision)

    missing = missing_blobs(repo, revision)
    for start in range(0, len(missing), BATCH):
        batch = missing[start:start + BATCH]
        print(f"{label}  本轮需补 {len(missing)} 个文件对象，"
              f"正在获取 {start + 1}–{start + len(batch)}", flush=True)
        fetch(repo, "--quiet", "origin", *batch)
    if missing and missing_blobs(repo, revision):
        raise ValueError(f"{label} 仍有文件对象缺失")
    if head.returncode:
        git(repo, "checkout", "--quiet", "--no-recurse-submodules", "--detach", revision)
    if git(repo, "rev-parse", "HEAD").strip() != revision:
        raise ValueError(f"{label} 工作树提交号不符")
    if git(repo, "status", "--porcelain", "--ignore-submodules=all", "--untracked-files=normal"):
        raise ValueError(f"{label} 缓存存在本地修改，请先核对 {repo}")
    print(f"{label}  已核对 {revision[:12]}", flush=True)


def prepare(repo, url, revision, label):
    checkout(repo, url, revision, label)
    # 递归读取父提交中的 gitlink；依赖版本由上游提交决定。submodule init 负责解析相对 URL。
    links = {}
    for record in git(repo, "ls-tree", "-rz", revision).split("\0"):
        if record.startswith("160000 commit "):
            meta, path = record.split("\t", 1)
            links[path] = meta.split()[2]
    if not links:
        return
    git(repo, "submodule", "init", "--", *links)
    settings = git(repo, "config", "-z", "-f", ".gitmodules", "--get-regexp", r"^submodule\..*\.path$")
    names = {}
    for setting in settings.rstrip("\0").split("\0"):
        key, path = setting.split("\n", 1)
        names[path] = key[:-len(".path")] + ".url"
    for path, commit in links.items():
        child_url = config(repo, names[path]) if path in names else None
        if not child_url:
            raise ValueError(f"{label}/{path} 缺少子模块地址")
        prepare(repo / path, child_url, commit, f"{label}/{path}")


def prepare_sim_dialect(repo, sim):
    # 从本轮已校验的飞控源码生成协议编解码器，输出在 Docker 构建上下文之外。
    mavlink = repo / "modules/mavlink"
    with TemporaryDirectory(dir=sim) as tmp:
        generated = Path(tmp) / "sitl_mav.py"
        subprocess.run([sys.executable, "-B", str(mavlink / "pymavlink/tools/mavgen.py"),
                        "--lang=Python3", "--wire-protocol=2.0", "--no-validate", "-o", str(generated),
                        str(mavlink / "message_definitions/v1.0/ardupilotmega.xml")], check=True,
                       stdout=subprocess.DEVNULL)
        dest = sim / "protocol"
        dest.mkdir(exist_ok=True)
        generated.replace(dest / generated.name)


def main():
    revision = re.search(r"^ARG COPTER_REV=([0-9a-f]{40})$", (CONTAINER / "Dockerfile").read_text(), re.M)[1]
    sim = ROOT / "output/simulation"
    sim.mkdir(parents=True, exist_ok=True)
    # 单独准备源码与桌面启动共用一把源码锁，避免同时写同一个 Git 对象库。
    with (sim / "source.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        repo = sim / "build-context" / ("ardupilot-" + revision)
        prepare(repo, ORIGIN, revision, "ArduPilot")
        status = git(repo, "submodule", "status", "--recursive")
        if any(not line.startswith(" ") for line in status.splitlines()):
            raise ValueError("子模块缺失或提交号不匹配")
        prepare_sim_dialect(repo, sim)
        print(f"源码准备完成，已核对主仓库和 {len(status.splitlines())} 个子模块：{repo}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        sys.exit(f"源码准备中止，已有对象已保留。{exc}")
