# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Build the `usd-brep` wheel from an existing build tree.

The wheel ships only our own libraries. Its OpenUSD and oneTBB runtime comes from the
`usd-exchange` wheel it depends on (pinned in tools/pyproject/pyproject.toml), which is built
from the same OpenUSD packages this repo compiles against (deps/target-deps-usd-26.08.packman.xml). A
process that imports usd_brep beside usd-exchange, or anything built on it, therefore loads
one OpenUSD runtime: two builds of the same OpenUSD version in one process interpose each
other's symbols on Linux and share DLLs by name on Windows, and either breaks.
"""

import argparse
import glob
import json
import os
import re
import shutil
import subprocess
from typing import Callable, Dict, List, Set

import omni.repo.man
from omni.repo.man.deps import get_uv

from wheel_version import wheel_version


# Supplied by the interpreter and the VC++ redistributable. Vendoring python312
# would give the process a second interpreter; the CRT must match the host.
_EXCLUDED_LIBS = {
    "python312.dll",
    "libpython3.12.so.1.0",
    "msvcp140.dll",
    "vcruntime140.dll",
    "vcruntime140_1.dll",
    "ucrtbase.dll",
}


# OpenUSD's package carries the license texts for its whole build. The wheel ships none of
# its libraries (usd-exchange installs them), so it keeps only the texts for the code ours
# compile in.
_LICENSE_TEXTS = ("openusd-LICENSE.txt", "onetbb-LICENSE.txt", "pybind11-LICENSE")


def _dependency_closure(start: str, search_dirs: List[str], excluded: Set[str]) -> List[str]:
    """Every shared library `start` needs, restricted to what we ship.

    Read from the binaries themselves rather than from the premake link lists,
    which cover direct links only.
    """
    available: Dict[str, str] = {}
    for directory in search_dirs:
        if not os.path.isdir(directory):
            continue
        for name in os.listdir(directory):
            if _is_shared_lib(name) and name.lower() not in available:
                available[name.lower()] = os.path.join(directory, name)

    found: List[str] = []
    seen = set()
    queue = [start]
    while queue:
        for name in _referenced_libs(queue.pop()):
            key = name.lower()
            if key in seen or key not in available or key in _EXCLUDED_LIBS or key in excluded:
                continue
            seen.add(key)
            found.append(available[key])
            queue.append(available[key])
    return found


def _is_shared_lib(name: str) -> bool:
    return name.lower().endswith(".dll") if omni.repo.man.is_windows() else ".so" in name


def _referenced_libs(path: str) -> List[str]:
    if omni.repo.man.is_windows():
        with open(path, "rb") as handle:
            return [m.decode() for m in re.findall(rb"[A-Za-z0-9_.\-]+\.[Dd][Ll][Ll]", handle.read())]
    out = subprocess.run(["objdump", "-p", path], capture_output=True, text=True, check=True).stdout
    return re.findall(r"NEEDED\s+(\S+)", out)


def _lib_stem(name: str) -> str:
    """`libusd_tf-983356b2.so` and `libusd_tf.so` -> `libusd_tf`; `libtbb.so.12` -> `libtbb`."""
    return re.sub(r"(-[0-9a-f]{8})?\.so(\..*)?$", "", name)


def _usd_exchange_libs(uv: str, python: str, version: str, venv: str) -> str:
    """Install usd-exchange into a throwaway venv and return its `usd_exchange.libs` directory.

    The wheel links against these exact files, so the build checks them rather than assuming them.
    """
    shutil.rmtree(venv, ignore_errors=True)
    subprocess.run([uv, "venv", "--quiet", "--python", python, venv], check=True)
    if omni.repo.man.is_windows():
        venv_python = os.path.join(venv, "Scripts", "python.exe")
    else:
        venv_python = os.path.join(venv, "bin", "python")
    subprocess.run([uv, "pip", "install", "--quiet", "--python", venv_python, f"usd-exchange=={version}"], check=True)
    site = subprocess.run(
        [venv_python, "-c", "import sysconfig; print(sysconfig.get_paths()['purelib'])"],
        capture_output=True,
        text=True,
        check=True,
    ).stdout.strip()
    libs = os.path.join(site, "usd_exchange.libs")
    if not os.path.isdir(libs):
        raise RuntimeError(f"usd-exchange {version} installed no usd_exchange.libs directory in {site}")
    return libs


def _usd_exchange_key(name: str) -> str:
    """How a library is matched to usd-exchange's copy: by DLL name on Windows, by stem on Linux."""
    return name.lower() if omni.repo.man.is_windows() else _lib_stem(name)


def _usd_exchange_pin() -> str:
    template = omni.repo.man.resolve_tokens("$root/tools/pyproject/pyproject.toml")
    with open(template) as handle:
        match = re.search(r'"usd-exchange==([^"]+)"', handle.read())
    if match is None:
        raise RuntimeError(f"{template} must pin usd-exchange==<version>: the wheel links that build's libraries")
    return match.group(1)


def _patch_elf_binaries(libs: List[str], renames: Dict[str, str]):
    """Point every binary at usd-exchange's OpenUSD and drop the libpython link.

    `renames` maps each OpenUSD/oneTBB entry in DT_NEEDED to its file in usd-exchange's
    wheel, whose name can differ (before 3.0.1 it was auditwheel's content-hashed
    `libusd_tf-983356b2.so`), and the runpath adds `usd_exchange.libs`, which pip installs
    beside this package.

    OpenUSD is built with Python support, so our libraries carry libpython3.12 in
    DT_NEEDED. Vendoring that would give the process a second interpreter, and
    leaving it unresolved fails the import outright -- the symbols come from the
    running interpreter, so the dependency has to go.
    """
    for lib in libs:
        subprocess.run(["patchelf", "--set-rpath", "$ORIGIN:$ORIGIN/../usd_exchange.libs", lib], check=True)
        needed = subprocess.run(
            ["patchelf", "--print-needed", lib], capture_output=True, text=True, check=True
        ).stdout.split()
        for entry in needed:
            if entry.startswith("libpython"):
                subprocess.run(["patchelf", "--remove-needed", entry, lib], check=True)
            elif entry in renames:
                subprocess.run(["patchelf", "--replace-needed", entry, renames[entry], lib], check=True)


def setup_repo_tool(parser: argparse.ArgumentParser, config: Dict) -> Callable:
    tool_config = config.get("repo_py_package", {})
    if not tool_config.get("enabled", True):
        return None

    parser.description = "Build the wheel for the usd-brep Python bindings, on usd-exchange's OpenUSD."
    omni.repo.man.add_config_arg(parser)

    def run_repo_tool(options, config: Dict):
        tool_config = config["repo_py_package"]
        staging_dir = omni.repo.man.resolve_tokens(tool_config["staging_dir"])
        install_dir = omni.repo.man.resolve_tokens(tool_config["install_dir"])

        build_dir = omni.repo.man.resolve_tokens("$root/_build/$platform/$config")
        usd_dir = omni.repo.man.resolve_tokens("$root/_build/target-deps/usd/$config")
        tbb_dir = omni.repo.man.resolve_tokens("$root/_build/target-deps/onetbb/$config")
        schema_dir = omni.repo.man.resolve_tokens("$root/_build/schema/omniSolid")
        python_dir = omni.repo.man.resolve_tokens("$root/_build/target-deps/python")
        # usd-exchange's OpenUSD is 26.08, so a tree built against another (usd_ver) cannot be linked to it.
        with open(f"{usd_dir}/include/pxr/pxr.h") as header:
            pxr_version = re.search(r"#define PXR_VERSION (\d+)", header.read()).group(1)
        if pxr_version != "2608":
            raise RuntimeError(f"the wheel needs the OpenUSD 26.08 build; this tree has PXR_VERSION {pxr_version}")
        if omni.repo.man.is_windows():
            python = os.path.join(python_dir, "python.exe")
        else:
            python = os.path.join(python_dir, "bin", "python3")
        # Build runners have no uv on PATH; repo_man provisions its own.
        uv = str(get_uv())

        # Match the suffix exactly; the build tree also holds .exp/.lib/.pdb.
        suffix = "*.pyd" if omni.repo.man.is_windows() else "*.so"
        modules = glob.glob(f"{build_dir}/_omni_solid{suffix}")
        if len(modules) != 1:
            raise RuntimeError(f"expected exactly one _omni_solid{suffix} in {build_dir}, found {modules}")
        module = modules[0]

        package_dir = os.path.join(staging_dir, "usd_brep")
        if os.path.exists(staging_dir):
            shutil.rmtree(staging_dir)
        os.makedirs(package_dir)

        shutil.copy2(module, package_dir)
        # usd-exchange supplies everything the OpenUSD and oneTBB packages hold (the staged
        # oneTBB copies in build_dir included), so the wheel ships none of it.
        from_usd_exchange = {
            name.lower()
            for directory in (f"{usd_dir}/lib", f"{usd_dir}/bin", f"{tbb_dir}/lib", f"{tbb_dir}/bin")
            if os.path.isdir(directory)
            for name in os.listdir(directory)
            if _is_shared_lib(name)
        }
        libs = _dependency_closure(module, [build_dir], from_usd_exchange)
        if not libs:
            # Everything below still succeeds; the wheel just fails to import.
            raise RuntimeError(f"no dependent libraries resolved for {os.path.basename(module)}")
        for lib in libs:
            shutil.copy2(lib, package_dir)
        omni.repo.man.logger.info(f"shipping {len(libs)} shared libraries")

        # Every OpenUSD/oneTBB library ours link must be one usd-exchange installs.
        pin = _usd_exchange_pin()
        venv = os.path.join(os.path.dirname(staging_dir), "usd_exchange_venv")
        usd_exchange_libs = _usd_exchange_libs(uv, python, pin, venv)
        installed = {_usd_exchange_key(name): name for name in os.listdir(usd_exchange_libs)}
        renames: Dict[str, str] = {}
        for binary in [module] + libs:
            for name in _referenced_libs(binary):
                if name.lower() not in from_usd_exchange:
                    continue
                if _usd_exchange_key(name) not in installed:
                    raise RuntimeError(
                        f"{os.path.basename(binary)} needs {name}, which usd-exchange {pin} does not install"
                    )
                renames[name] = installed[_usd_exchange_key(name)]
        omni.repo.man.logger.info(f"linking {len(renames)} OpenUSD/oneTBB libraries from usd-exchange {pin}")

        shutil.copytree(schema_dir, os.path.join(package_dir, "omniSolid"))

        # Our libraries compile in OpenUSD and oneTBB headers, so the wheel keeps their full
        # license texts; THIRD_PARTY_NOTICES.md only summarizes them.
        usd_licenses = f"{usd_dir}/PACKAGE-LICENSES"
        licenses_dir = os.path.join(staging_dir, "PACKAGE-LICENSES")
        os.makedirs(licenses_dir)
        for name in _LICENSE_TEXTS:
            if not os.path.isfile(os.path.join(usd_licenses, name)):
                raise RuntimeError(f"OpenUSD package has no license text {name} in {usd_licenses}")
            shutil.copy2(os.path.join(usd_licenses, name), licenses_dir)

        source_dir = omni.repo.man.resolve_tokens("$root/source/SmPyLib")
        for module_source in glob.glob(f"{source_dir}/python/usd_brep/*.py"):
            shutil.copy2(module_source, package_dir)
        for stub in glob.glob(f"{source_dir}/stubs/usd_brep/*"):
            shutil.copy2(stub, package_dir)

        # Offline docs, operation guides, and consumer skill inside usd_brep/.
        agents = omni.repo.man.resolve_tokens("$root/.agents")
        shutil.copy2(omni.repo.man.resolve_tokens("$root/tools/pyproject/README.md"), f"{package_dir}/README.md")
        shutil.copytree(f"{agents}/docs", f"{package_dir}/docs", ignore=shutil.ignore_patterns("usd_brep_libraries.md"))
        shutil.copytree(f"{agents}/operations", f"{package_dir}/operations", ignore=shutil.ignore_patterns("dev_topology.md"))
        shutil.copytree(f"{agents}/skills/smlib-python-api-use", f"{package_dir}/skills/smlib-python-api-use")

        # The PrelimBrep schema rules, as a separate top-level package that the validator
        # imports without importing usd_brep.
        validator_dir = os.path.join(staging_dir, "brep_usdschema_validator")
        os.makedirs(validator_dir)
        for source in glob.glob(omni.repo.man.resolve_tokens("$root/tools/brep_usdschema_validator/*.py")):
            shutil.copy2(source, validator_dir)
        shutil.copy2(
            omni.repo.man.resolve_tokens("$root/tools/pyproject/brep_usdschema_validator.md"), os.path.join(validator_dir, "README.md")
        )

        # Windows needs no patching: usd-exchange keeps the DLL names, and usd_brep/__init__.py
        # adds usd_exchange.libs to the DLL search path.
        if not omni.repo.man.is_windows():
            _patch_elf_binaries([os.path.join(package_dir, os.path.basename(p)) for p in [module] + libs], renames)

        version_file = omni.repo.man.resolve_tokens(f"$root/{config['repo']['folders']['version_file']}")
        with open(version_file) as handle:
            version = wheel_version(handle.read())
        if version.internal:
            omni.repo.man.logger.warning(
                f"VERSION is marked internal; {version.version} must not be published externally"
            )
        _write_project_files(staging_dir, version.version)

        os.makedirs(install_dir, exist_ok=True)
        subprocess.run([uv, "build", "--wheel", "--out-dir", install_dir], cwd=staging_dir, check=True)

        wheel = max(glob.glob(f"{install_dir}/*.whl"), key=os.path.getmtime)
        if not omni.repo.man.is_windows():
            wheel = _retag_manylinux(uv, wheel, install_dir, usd_exchange_libs, sorted(set(renames.values())))
        _assert_publishable(wheel)
        omni.repo.man.logger.info(f"built {os.path.basename(wheel)}")

    return run_repo_tool


def _write_project_files(staging_dir: str, version: str):
    template = omni.repo.man.resolve_tokens("$root/tools/pyproject/pyproject.toml")
    with open(template) as handle:
        content = handle.read().replace('version = "0.0.0"', f'version = "{version}"')
    with open(os.path.join(staging_dir, "pyproject.toml"), "w") as handle:
        handle.write(content)
    shutil.copy2(omni.repo.man.resolve_tokens("$root/tools/pyproject/setup.py"), staging_dir)
    shutil.copy2(omni.repo.man.resolve_tokens("$root/LICENSE"), staging_dir)
    # The wheel's libraries compile in OpenUSD and oneTBB headers, so it carries the same
    # attribution the packman package puts in PACKAGE-LICENSES.
    shutil.copy2(omni.repo.man.resolve_tokens("$root/THIRD_PARTY_NOTICES.md"), staging_dir)
    # The repo README is a developer guide whose relative links do not resolve on
    # the package index, so the wheel carries its own.
    shutil.copy2(omni.repo.man.resolve_tokens("$root/tools/pyproject/README.md"), staging_dir)


def _retag_manylinux(
    uv: str, wheel: str, install_dir: str, usd_exchange_libs: str, from_usd_exchange: List[str]
) -> str:
    """Replace the bare `linux_*` tag setuptools emits with a manylinux one.

    auditwheel derives the glibc floor from the symbols actually referenced,
    which is stricter than assuming the repo's ABI token. It finds usd-exchange's
    libraries through LD_LIBRARY_PATH and, told to exclude them, grafts nothing:
    the wheel depends on usd-exchange for them instead.
    """
    env = dict(os.environ)
    env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, [usd_exchange_libs, env.get("LD_LIBRARY_PATH")]))
    exclude = [argument for name in from_usd_exchange for argument in ("--exclude", name)]
    # --with patchelf: the runners carry 0.14.3 and auditwheel requires >= 0.14.5.
    # Our own patching above is already done, and works with the system copy.
    subprocess.run(
        [uv, "tool", "run", "--with", "patchelf", "auditwheel", "repair", wheel, "-w", install_dir, *exclude],
        check=True,
        env=env,
    )
    os.remove(wheel)
    return max(glob.glob(f"{install_dir}/*.whl"), key=os.path.getmtime)


def _assert_publishable(wheel: str):
    """Fail here rather than at upload: PyPI rejects bare `linux_*` tags, and a
    missing platform tag means the extension would be served to every platform."""
    name = os.path.basename(wheel)
    if "cp312" not in name:
        raise RuntimeError(f"wheel is not tagged cp312: {name}")
    if omni.repo.man.is_windows():
        if "win_amd64" not in name:
            raise RuntimeError(f"wheel is missing the win_amd64 platform tag: {name}")
    elif "manylinux" not in name:
        raise RuntimeError(f"wheel has a non-manylinux tag; PyPI rejects bare linux_* tags: {name}")
