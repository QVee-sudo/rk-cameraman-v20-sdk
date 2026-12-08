"""为当前工作站环境准备固定版本的 SparseTrack 运行时。"""
import argparse
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory


REVISION = "499844f32c5bb2332f9811f26cd70cf4e517d4e7"
UPSTREAM = "https://github.com/hustvl/SparseTrack.git"
FILES = ("LICENSE", "tracker/basetrack.py", "tracker/kalman_filter.py",
         "tracker/matching.py", "tracker/sparse_tracker.py")


def read_sources(source):
    files = {}
    for name in FILES:
        code = subprocess.check_output(["git", "-C", str(source), "show", f"{REVISION}:{name}"], text=True)
        if name.endswith(".py"):
            code = re.sub(r"np\.(float|int)\b", r"\1", code)
        if name == "tracker/sparse_tracker.py":
            # 使用 NumPy 检测输入。保持已验收原型的无 GMC 版本。
            code = code.replace("import torch\n", "").replace("import torch.nn.functional as F\n", "")
            code = code.replace("from tracker import pbcvt", "")
            code = code.replace("def update(self, output_results, curr_img = None):",
                                "def update(self, bboxes, scores):")
            code = re.sub(r"^        (bboxes|scores) = output_results\..*\n", "", code, flags=re.M)
            code = re.sub(r"^        if self\.pre_img is not None:\n.*?^        STrack\.multi_gmc\(unconfirmed, warp\[:2, :\]\)\n",
                          "", code, flags=re.M | re.S)
            code = code.replace("        self.pre_img = curr_img\n", "")
            if "def update(self, bboxes, scores):" not in code or "output_results." in code or "pbcvt" in code:
                raise ValueError("SparseTrack 适配失败")
        files[name] = code
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="新建仓库外的依赖目录")
    parser.add_argument("--source", type=Path, help="包含固定提交的现有 SparseTrack Git 仓库")
    args = parser.parse_args()
    output = args.output.expanduser().resolve()
    if output.exists():
        parser.error("请使用新的依赖目录或复用已有运行时")
    with TemporaryDirectory() as temporary:
        source = args.source
        if source is None:
            source = Path(temporary)
            subprocess.run(["git", "init", "--quiet", str(source)], check=True)
            subprocess.run(["git", "-C", str(source), "fetch", "--depth", "1", UPSTREAM, REVISION], check=True)
        files = read_sources(source)
    output.mkdir(parents=True)
    subprocess.run([sys.executable, "-m", "pip", "install", "--no-deps", "--target",
                    str(output/"sparsetrack-deps"), "lap==0.5.12", "cython_bbox==0.1.5"], check=True)
    runtime = output/"sparsetrack-runtime"
    for name, content in files.items():
        path = runtime/name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8")
    (runtime/"REVISION").write_text(REVISION+"\n", encoding="ascii")
    print(f"SparseTrack 运行时已准备好，可传入 --tracker-root {output}")


if __name__ == "__main__":
    main()
