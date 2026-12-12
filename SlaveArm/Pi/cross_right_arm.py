"""Cross-build the Pi planner using the target's CMake commands and libraries."""

import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shlex
import subprocess


def digest(path):
    with path.open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def ninja_path(path):
    return str(path).replace("$", "$$").replace(" ", "$ ").replace(":", "$:")


def build(workspace, abi, toolchain, output, jobs, cxx="aarch64-linux-gnu-g++-13"):
    metadata = json.loads((abi / "recipe.json").read_text())
    release = PurePosixPath(metadata["release"])
    for name, expected in metadata["cmake_inputs"].items():
        if digest(workspace / name) != expected:
            raise ValueError(f"{name} differs from the Pi CMake recipe. Refresh the recipe before building.")

    def remap(path):
        absolute = PurePosixPath(os.path.normpath(path))
        if not absolute.is_absolute():
            return absolute
        if absolute.is_relative_to(release):
            relative = absolute.relative_to(release)
            if relative.parts[:1] in (("src",), ("planner",), ("dependencies",)):
                return workspace / relative
        return abi / absolute.relative_to("/")

    def remap_argument(arg):
        if arg.startswith("/"):
            return str(remap(arg))
        if arg.startswith("-I/"):
            return "-I" + str(remap(arg[2:]))
        return arg

    bin_dir = toolchain / "usr/bin"
    compiler = bin_dir / cxx
    archiver = bin_dir / "aarch64-linux-gnu-ar"
    for executable in (compiler, archiver):
        if not executable.is_file():
            raise FileNotFoundError(executable)
    env = os.environ.copy()
    env["PATH"] = str(bin_dir) + os.pathsep + env["PATH"]
    env["LD_LIBRARY_PATH"] = str(toolchain / "usr/lib/x86_64-linux-gnu") + os.pathsep + env.get("LD_LIBRARY_PATH", "")
    output.mkdir(parents=True, exist_ok=True)
    lines = [
        "rule cxx",
        "  command = $cmd",
        "  description = CXX $out",
        "  depfile = $out.d",
        "  deps = gcc",
        "rule link",
        "  command = $cmd",
        "  description = BUILD $out",
    ]

    def edge(target, rule, inputs, args):
        lines.append(f"build {ninja_path(target)}: {rule} " + " ".join(map(ninja_path, inputs)))
        lines.append("  cmd = " + shlex.join(list(map(str, args))).replace("$", "$$"))

    native_objects = {}
    archive_inputs = []
    for entry in metadata["compile_commands"]:
        args = shlex.split(entry["command"])
        index = args.index("-o")
        native = PurePosixPath(args[index + 1])
        if native.parts[1] not in ("right_arm.dir", "right_arm_planner.dir"):
            continue
        output_path = str(Path("obj", native.parts[1], native.name))
        if native.as_posix() in native_objects or output_path in native_objects.values():
            raise ValueError(f"Duplicate CMake object: {native}")
        (output / output_path).parent.mkdir(parents=True, exist_ok=True)
        native_objects[native.as_posix()] = output_path
        if native.parts[1] == "right_arm_planner.dir":
            archive_inputs.append(output_path)
        args[index + 1] = output_path
        edge(output_path, "cxx", [remap(entry["file"])],
             [compiler, f"--sysroot={abi}", *map(remap_argument, args[1:]),
              "-MD", "-MF", output_path + ".d"])

    if not archive_inputs:
        raise ValueError("The Pi CMake recipe lacks right_arm_planner objects")
    archive = "libright_arm_planner.a"
    # Remove an interrupted temporary archive. Replace the final archive only on success.
    lines += [
        "rule archive",
        "  command = rm -f $out.next && $ar rcs $out.next $in && mv -f $out.next $out",
        "  description = AR $out",
        f"build {archive}: archive " + " ".join(map(ninja_path, archive_inputs)),
        f"  ar = {shlex.quote(str(archiver)).replace('$', '$$')}",
    ]

    link = []
    link_inputs = []
    for arg in shlex.split(metadata["link"])[1:]:
        if arg.startswith(("-Wl,-rpath,", "-Wl,-rpath-link,")):
            # Target library lookup at runtime comes from the ROS service environment.
            continue
        if arg.endswith(".o"):
            arg = native_objects[arg]
            link_inputs.append(arg)
        elif arg == "standalone_core/libright_arm_planner.a":
            arg = archive
            link_inputs.append(arg)
        elif arg.startswith("/"):
            arg = remap(arg)
            link_inputs.append(arg)
        link.append(arg)
    if archive not in link_inputs:
        raise ValueError("The target link recipe does not include right_arm_planner")
    library_dirs = [
        remap("/usr/lib/aarch64-linux-gnu"), remap("/opt/ros/jazzy/lib"),
        remap("/opt/ros/jazzy/lib/aarch64-linux-gnu"),
        remap(str(release / "install/right_arm/arm_v2_cat_interfaces/lib")),
    ]
    edge("right_arm", "link", link_inputs,
         [compiler, f"--sysroot={abi}", *[f"-L{path}" for path in library_dirs],
          "-Wl,-rpath-link," + ":".join(map(str, library_dirs)), *link])
    lines.append("default right_arm")
    (output / "build.ninja").write_text("\n".join(lines) + "\n")
    subprocess.run(["ninja", "-C", str(output), "-j", str(jobs)], env=env, check=True)
    return output / "right_arm"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True, help="Linux right-arm source workspace")
    parser.add_argument("--abi", type=Path, required=True, help="Pi ABI snapshot prepared by pi_release.py")
    parser.add_argument("--toolchain", type=Path, required=True, help="Directory containing usr/bin/aarch64-linux-gnu-g++-13")
    parser.add_argument("--output", type=Path, required=True, help="Persistent WSL Ninja build directory")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    print(build(args.workspace.resolve(), args.abi.resolve(), args.toolchain.resolve(),
                args.output.resolve(), args.jobs))


if __name__ == "__main__":
    main()
