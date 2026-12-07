"""导出板端工作进程及其共享控制源码。"""
import argparse
import io
from pathlib import Path
import tarfile

from rk_cameraman_sim.hil import wire


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="输出的 .tar.gz 文件")
    output = parser.parse_args().output
    output.parent.mkdir(parents=True, exist_ok=True)
    root = Path(wire.__file__).resolve().parents[1]
    requirements = Path(__file__).with_name("requirements.txt")
    signature = wire.fingerprint()
    with output.open("xb") as stream:
        with tarfile.open(fileobj=stream, mode="w:gz") as archive:
            for name in wire.worker_files():
                archive.add(root/name, arcname=f"src/rk_cameraman_sim/{name}", recursive=False)
            archive.add(requirements, arcname="requirements.txt", recursive=False)
            content = f"{signature}\n".encode("ascii")
            entry = tarfile.TarInfo("fingerprint.txt")
            entry.size = len(content)
            archive.addfile(entry, io.BytesIO(content))
    print(f"HIL 数据包已写入 {output}，协议版本 {wire.VERSION}")
    print(f"控制指纹 {signature}")


if __name__ == "__main__":
    main()
