#!/usr/bin/env python3
"""Build & audit arm64e NativeAdrenoMetalV2.bundle (zero Vulkan / zero Turnip / zero m2v) for TB710FU.

Provenance:
- Userland Metal stack: breezeczz/UniXNU-caihong (drivers/PadNativeMetal)
- A7xx Mesa IR3 silicon errata: patches/mesa/opd2404-a7xx-ir3-quirks.patch (breezeczz/UniXNU-caihong@53670d21)
- Link & PAC contract: UniXNU/NativeMetal@e4f9257:scripts/build-native-metal-v2.py +
  scripts/rust-pac-rewrite.py (UniXNU/UniXNU@f383c9fa, arm64e jump-table PAC fix c5e49246)
- Compiler-only Mesa 85fda3b36405 archives: UniXNU/UniXNU@0c1bac3d:scripts/build-air-nir-ios.py
  (11 static NIR/IR3 compiler archives; zero src/vulkan/** or libvulkan_freedreno.dylib).
- Addon container: UniXNU/UniXNU@0c1bac3d:scripts/make-gpu-addon.py (NGPUADD2).
"""
from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import json
import os
import plistlib
import re
import shutil
import subprocess
import sys
from pathlib import Path

CAIHONG_COMMIT = "d6e55af82d1837190fa1b8ce22e22ba328f6c66d"
CAIHONG_DRIVER = "drivers/PadNativeMetal"
EXPECTED_MESA_COMMIT = "85fda3b36405bcaea8bffc64aa4f2651dc90770d"
TRIPLE = "arm64e-apple-macos27.0"
RUST_TRIPLE = "arm64e-apple-darwin"

MESA_COMPILER_PATCHES = (
    "patches/mesa/freedreno-tools-nir.patch",
    "patches/mesa/ir3-darwin-build-id.patch",
    "patches/mesa/ir3-portable-asm-roundtrip.patch",
    "patches/mesa/ir3-fragment-consts-leave-pipeline-space.patch",
)

DEVICE_NATIVE_METAL_PATCHES = (
    "patches/native-metal/0001-reflect-air-stage-input-attributes.patch",
    "patches/native-metal/0002-vfd-convert-int-vertex-attr-to-float-stage-in.patch",
    "patches/native-metal/0003-a750-use-late-z-for-fs-kill-draws.patch",
    "patches/native-metal/0004-universal-high-refresh-rate-displaylink-unlock.patch",
    "patches/native-metal/0006-a750-fix-fs-prefetch-ij-write-disable.patch",
    "patches/native-metal/0008-refresh-recycled-video-surfaces.patch",
    "patches/native-metal/0009-coreimage-msl-headers.patch",
    "patches/native-metal/0010-argument-encoder-buffer-binding.patch",
    "patches/native-metal/0011-weather-depth-and-arguments.patch",
    "patches/native-metal/0012-vertex-buffer-address-table.patch",
    "patches/native-metal/0013-a750-promote-fp16-near-subnormal-to-fp32.patch",
    "patches/native-metal/0018-a750-gmem-linear-composition.patch",
    "patches/native-metal/0019-a750-reuse-viewport.patch",
    "patches/native-metal/0020-tb710fu-ws-144hz-offload-and-pacing.patch",
)

DEVICE_MESA_COMPILER_PATCHES = (
    "patches/mesa/opd2404-a7xx-ir3-quirks.patch",
    "patches/mesa/a7xx-ir3-icache-unroll-and-tight-sy.patch",
)

# Strictly compiler-only Mesa static archives (zero Vulkan ICD / zero Turnip).
MESA_COMPILER_ARCHIVES = (
    "src/freedreno/ir3/libfreedreno_ir3.a",
    "src/freedreno/isa/libir3encode.a",
    "src/freedreno/isa/libir3decode.a",
    "src/freedreno/common/libfreedreno_common.a",
    "src/compiler/nir/libnir.a",
    "src/compiler/isaspec/libisaspec.a",
    "src/compiler/libcompiler.a",
    "src/util/libmesa_util.a",
    "src/c11/impl/libmesa_util_c11.a",
    "src/util/libmesa_util_simd.a",
    "src/util/blake3/libblake3.a",
)

PAC_RENAMES = {
    "_pthread_create": "_nmb_pac_pthread_create",
    "__tlv_atexit": "_nmb_pac_tlv_atexit",
    "_atexit": "_nmb_pac_atexit",
    "___cxa_atexit": "_nmb_pac_cxa_atexit",
    "__dyld_register_func_for_add_image": "_nmb_pac_dyld_register_func_for_add_image",
    "__Unwind_Backtrace": "_nmb_pac_Unwind_Backtrace",
    "_dlsym": "_nmb_pac_dlsym",
}

FORBIDDEN_DYLIB_PATTERNS = (
    "libvulkan",
    "metal2vulkan",
    "freedreno",
    "turnip",
    "m2v",
)

FORBIDDEN_SYMBOL_REGEXES = (
    re.compile(r"metal2vulkan_runtime", re.I),
    re.compile(r"^_?vk(Create|Destroy|Allocate|Free|Queue|Cmd|GetInstanceProcAddr|GetDeviceProcAddr|_icd)"),
    re.compile(r"^_?tu_(device|queue|cmd|cs|bo|image|pipeline|shader|vk)"),
)

PM4_SOURCES = (
    "descriptors_a740.cpp",
    "emitter.cpp",
    "gmem_a740.cpp",
    "ib_writer.cpp",
    "sysmem_3d.cpp",
    "ubwc_a740.cpp",
)

AIR_SOURCES = (
    "mtlb_parser.cpp",
    "bitcode_reader.cpp",
    "air_metadata.cpp",
    "air_to_nir.cpp",
    "ir3_pipeline.cpp",
    "air_to_nir_cabi.cpp",
    "air_cache.cpp",
)


def require(ok: bool, msg: str) -> None:
    if not ok:
        raise SystemExit(f"[ERROR] {msg}")


def capture(cmd: list[str | Path], env: dict[str, str] | None = None, cwd: Path | None = None) -> str:
    return subprocess.check_output([str(c) for c in cmd], text=True, env=env, cwd=cwd).strip()


def run(cmd: list[str | Path], env: dict[str, str] | None = None, cwd: Path | None = None) -> None:
    print("+", " ".join(map(str, cmd)), flush=True)
    subprocess.run([str(c) for c in cmd], check=True, env=env, cwd=cwd)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def find_tool(name: str, extra_paths: tuple[str, ...] = ()) -> str | None:
    for cand in (*extra_paths, shutil.which(name) or ""):
        if cand and Path(cand).is_file():
            return str(Path(cand))
    return None


def resolve_macos_tools(framework: Path) -> dict[str, str]:
    sdk = capture(["xcrun", "--sdk", "macosx", "--show-sdk-path"])
    clang = capture(["xcrun", "--sdk", "macosx", "--find", "clang"])
    clangxx = capture(["xcrun", "--sdk", "macosx", "--find", "clang++"])
    ar_tool = capture(["xcrun", "--sdk", "macosx", "--find", "ar"])
    strip_tool = capture(["xcrun", "--sdk", "macosx", "--find", "strip"])
    otool = capture(["xcrun", "--sdk", "macosx", "--find", "otool"])
    nm_tool = capture(["xcrun", "--sdk", "macosx", "--find", "nm"])
    lipo = capture(["xcrun", "--sdk", "macosx", "--find", "lipo"])
    iogpu = Path(sdk) / "System/Library/PrivateFrameworks/IOGPU.framework/IOGPU.tbd"
    require(iogpu.is_file(), f"Missing private IOGPU.tbd in macOS SDK: {iogpu}")

    cargo = find_tool("cargo", (str(Path.home() / ".cargo/bin/cargo"),))
    require(bool(cargo), "cargo not found")
    objcopy = find_tool(
        "llvm-objcopy",
        ("/opt/homebrew/opt/llvm/bin/llvm-objcopy", "/usr/local/opt/llvm/bin/llvm-objcopy"),
    )
    require(bool(objcopy), "llvm-objcopy not found (brew install llvm)")
    codesign = find_tool("codesign", ("/usr/bin/codesign",))
    require(bool(codesign), "codesign not found")
    pac_rewriter = Path(__file__).resolve().with_name("rust-pac-rewrite.py")
    require(pac_rewriter.is_file(), f"Missing {pac_rewriter}")

    return {
        "sdk": sdk,
        "clang": clang,
        "clang++": clangxx,
        "ar": ar_tool,
        "strip": strip_tool,
        "otool": otool,
        "nm": nm_tool,
        "lipo": lipo,
        "cargo": cargo,
        "llvm_objcopy": objcopy,
        "codesign": codesign,
        "rust_pac_rewrite": str(pac_rewriter),
    }


def prepare_mesa_compiler_archives(framework: Path, mesa_src: Path, mesa_build: Path, tools: dict[str, str]) -> None:
    """Sparse-checkout pinned Mesa 85fda3b36405 and build the 11 compiler-only arm64e static archives."""
    pins_path = framework / "scripts/data/adreno-compiler-inputs.json"
    require(pins_path.is_file(), f"Missing {pins_path}")
    pins = json.loads(pins_path.read_text(encoding="utf-8"))
    mesa_pin = pins["mesa"]
    commit = mesa_pin["commit"]
    require(commit == EXPECTED_MESA_COMMIT, f"Unexpected Mesa pin {commit} != {EXPECTED_MESA_COMMIT}")

    device_root = Path(__file__).resolve().parents[1]
    patch_paths = [framework / rel for rel in MESA_COMPILER_PATCHES] + [
        device_root / rel for rel in DEVICE_MESA_COMPILER_PATCHES
    ]
    for patch_path in patch_paths:
        require(patch_path.is_file(), f"Missing Mesa compiler patch: {patch_path}")

    # Check if all 11 arm64e archives + mesa_src are already cached, valid, and have all patches applied.
    archives_ready = mesa_src.is_dir() and all((mesa_build / rel).is_file() for rel in MESA_COMPILER_ARCHIVES)
    if archives_ready:
        try:
            head = capture(["git", "-C", mesa_src, "rev-parse", "HEAD"])
            patches_applied = all(
                subprocess.run(
                    ["git", "-C", str(mesa_src), "apply", "--reverse", "--check", str(p)],
                    capture_output=True,
                ).returncode == 0
                for p in patch_paths
            )
            if (
                head == commit
                and patches_applied
                and all("arm64e" in capture([tools["lipo"], "-info", mesa_build / rel]) for rel in MESA_COMPILER_ARCHIVES)
            ):
                print(f"[mesa] Reusing cached arm64e Mesa compiler archives ({commit[:12]})", flush=True)
                return
        except Exception:
            pass

    repo = mesa_pin["repository"]
    mirror = mesa_pin.get("mirror")
    sparse = mesa_pin.get("sparse_directories") or []

    need_clone = True
    if (mesa_src / ".git").exists():
        try:
            if capture(["git", "-C", mesa_src, "rev-parse", "HEAD"]) == commit:
                need_clone = False
        except Exception:
            pass

    if need_clone:
        if mesa_src.exists():
            shutil.rmtree(mesa_src)
        mesa_src.mkdir(parents=True, exist_ok=True)
        run(["git", "-C", mesa_src, "init", "--quiet"])
        run(["git", "-C", mesa_src, "remote", "add", "origin", repo])
        if mirror:
            run(["git", "-C", mesa_src, "remote", "add", "mirror", mirror])
        run(["git", "-C", mesa_src, "config", "core.sparseCheckout", "true"])
        run(["git", "-C", mesa_src, "config", "extensions.partialClone", "origin"])

        build_files = [
            "meson.build", "meson.options", "VERSION",
            "include/meson.build", "bin/meson.build", "src/meson.build",
        ]
        seen: set[str] = set()
        for d in sparse:
            parts = d.split("/")
            for i in range(1, len(parts)):
                parent = "/".join(parts[:i])
                if parent not in seen:
                    seen.add(parent)
                    build_files.append(parent + "/meson.build")
        sparse_lines = ["/" + d for d in sparse] + ["/" + f for f in dict.fromkeys(build_files)]
        (mesa_src / ".git/info/sparse-checkout").write_text("\n".join(sparse_lines) + "\n", encoding="utf-8")

        fetched = False
        for remote in ("origin", "mirror") if mirror else ("origin",):
            try:
                run(["git", "-C", mesa_src, "fetch", "--quiet", "--filter=blob:none", "--depth=1", remote, commit])
                fetched = True
                break
            except subprocess.CalledProcessError:
                print(f"[mesa] fetch from {remote} failed; trying fallback", flush=True)
        require(fetched, f"Failed to fetch pinned Mesa commit {commit}")
        run(["git", "-C", mesa_src, "checkout", "--quiet", "--detach", commit])
        run(["git", "-C", mesa_src, "read-tree", "-mu", "HEAD"])
        run(["git", "-C", mesa_src, "reset", "--quiet", "--hard", commit])

    # Apply ONLY the 4 official pure-compiler patches plus the A7xx IR3 compiler patches
    # (zero Turnip/Vulkan patches).
    for patch_path in patch_paths:
        already = subprocess.run(
            ["git", "-C", str(mesa_src), "apply", "--reverse", "--check", str(patch_path)],
            capture_output=True,
        )
        if already.returncode != 0:
            run(["git", "-C", mesa_src, "apply", "--whitespace=nowarn", patch_path])

    # Prepare cross-file for arm64e-apple-macos27.0
    mesa_build.mkdir(parents=True, exist_ok=True)
    flags = ["-target", TRIPLE, "-isysroot", tools["sdk"], "-fstack-protector-strong"]
    cross_file = mesa_build.parent / "mesa-compiler-macos27.cross"
    cross_file.write_text(
        "[binaries]\n"
        f"c = {tools['clang']!r}\n"
        f"cpp = {tools['clang++']!r}\n"
        f"objc = {tools['clang']!r}\n"
        f"ar = {tools['ar']!r}\n"
        f"strip = {tools['strip']!r}\n"
        "pkg-config = '/usr/bin/false'\n"
        "[host_machine]\n"
        "system = 'darwin'\n"
        "cpu_family = 'aarch64'\n"
        "cpu = 'arm64'\n"
        "endian = 'little'\n"
        "[properties]\n"
        "needs_exe_wrapper = true\n"
        "[built-in options]\n"
        + "".join(
            f"{k} = {flags!r}\n"
            for k in ("c_args", "cpp_args", "objc_args", "c_link_args", "cpp_link_args", "objc_link_args")
        ),
        encoding="utf-8",
    )

    env = {k: v for k, v in os.environ.items() if not k.startswith(("IR3_", "FD_MESA_", "NIR_", "MESA_SHADER_", "TU_"))}
    env.update(CC=tools["clang"], CXX=tools["clang++"], CFLAGS="", CXXFLAGS="", CPPFLAGS="", LDFLAGS="")

    meson = find_tool("meson")
    ninja = find_tool("ninja")
    require(bool(meson) and bool(ninja), f"meson ({meson}) and ninja ({ninja}) are required")

    options = [
        "-Dgallium-drivers=",
        "-Dvulkan-drivers=",
        "-Dplatforms=",
        "-Dglx=disabled",
        "-Degl=disabled",
        "-Dgbm=disabled",
        "-Dopengl=false",
        "-Dgles1=disabled",
        "-Dgles2=disabled",
        "-Dllvm=disabled",
        "-Dshared-glapi=disabled",
        "-Dxmlconfig=disabled",
        "-Dshader-cache=disabled",
        "-Dtools=freedreno",
        "-Dbuild-tests=false",
        "-Dvideo-codecs=",
        "-Dlibunwind=disabled",
        "-Dlmsensors=disabled",
        "-Dvalgrind=disabled",
        "-Dexpat=disabled",
        "-Dzstd=disabled",
        "-Dzlib=disabled",
        "-Dbuildtype=release",
        "-Db_ndebug=true",
    ]
    if not (mesa_build / "build.ninja").exists():
        run([meson, "setup", mesa_build, mesa_src, "--cross-file", cross_file, "--wrap-mode=nodownload", *options], env=env)
    else:
        run([meson, "configure", mesa_build, *options], env=env)

    jobs = str(min(6, os.cpu_count() or 4))
    run([ninja, "-C", mesa_build, f"-j{jobs}", *MESA_COMPILER_ARCHIVES], env=env)
    for rel in MESA_COMPILER_ARCHIVES:
        p = mesa_build / rel
        require(p.is_file(), f"Expected Mesa archive missing after ninja: {p}")
        info = capture([tools["lipo"], "-info", p])
        require("arm64e" in info, f"Mesa archive not arm64e: {p} ({info})")


def compile_parallel(jobs: list[tuple[list[str | Path], Path]]) -> None:
    def _one(job: tuple[list[str | Path], Path]) -> None:
        cmd, out_obj = job
        out_obj.parent.mkdir(parents=True, exist_ok=True)
        run(cmd)

    with concurrent.futures.ThreadPoolExecutor(max_workers=min(6, os.cpu_count() or 4)) as pool:
        futs = [pool.submit(_one, j) for j in jobs]
        for f in futs:
            f.result()


def audit_post_link_macho(exe: Path, tools: dict[str, str]) -> dict:
    """Strict zero-Vulkan / zero-Turnip / zero-m2v Mach-O audit."""
    header = exe.read_bytes()[:16]
    magic, cputype, subtype = (
        int.from_bytes(header[0:4], "little"),
        int.from_bytes(header[4:8], "little"),
        int.from_bytes(header[8:12], "little"),
    )
    require((magic, cputype, subtype & 0xFFFFFF) == (0xFEEDFACF, 0x100000C, 2), f"Not arm64e Mach-O: {exe}")

    deps = capture([tools["otool"], "-L", exe]).splitlines()[1:]
    bad_deps = []
    dylibs = []
    for line in deps:
        dep = line.strip().split(" ", 1)[0]
        if not dep:
            continue
        dylibs.append(dep)
        if any(tok in dep.lower() for tok in FORBIDDEN_DYLIB_PATTERNS):
            bad_deps.append(dep)
        elif not (dep.startswith("/System/Library/") or dep.startswith("/usr/lib/")):
            bad_deps.append(f"non-system dylib: {dep}")
    require(not bad_deps, f"Forbidden dylib linkage in NativeAdrenoMetalV2: {bad_deps}")

    undef_syms = capture([tools["nm"], "-u", exe]).splitlines()
    exported_syms = capture([tools["nm"], "-gU", exe]).splitlines()
    bad_syms = []
    for line in undef_syms + exported_syms:
        sym = line.strip().split()[-1] if line.strip() else ""
        if any(rx.search(sym) for rx in FORBIDDEN_SYMBOL_REGEXES):
            bad_syms.append(sym)
    require(not bad_syms, f"Forbidden Vulkan/Turnip/m2v symbols: {sorted(set(bad_syms))[:20]}")
    return {"dylibs": dylibs, "forbidden_symbols": 0}


def build_native_metal_v2(
    source: Path,
    framework: Path,
    mesa_src: Path,
    mesa_build: Path,
    out_dir: Path,
    work: Path,
    publish: bool,
    budget_bytes: int,
) -> dict:
    driver_rev = capture(["git", "-C", source, "rev-parse", "HEAD"])
    driver_subdir = capture(["git", "-C", source, "rev-parse", "--show-prefix"])
    require(driver_rev == CAIHONG_COMMIT and driver_subdir == CAIHONG_DRIVER + "/",
            f"Expected caihong {CAIHONG_COMMIT}:{CAIHONG_DRIVER}, got {driver_rev}:{driver_subdir}")
    dirty = capture(["git", "-C", source, "status", "--porcelain", "--untracked-files=all", "--", "."])
    require(not dirty, f"Caihong driver checkout has local changes:\n{dirty}")

    tools = resolve_macos_tools(framework)
    prepare_mesa_compiler_archives(framework, mesa_src, mesa_build, tools)

    work.mkdir(parents=True, exist_ok=True)

    device_root = Path(__file__).resolve().parents[1]
    patches = [device_root / rel for rel in DEVICE_NATIVE_METAL_PATCHES]
    for patch in patches:
        require(patch.is_file(), f"Missing NativeMetal patch: {patch}")
    source_view = work / "PadNativeMetal"
    if source_view.exists():
        shutil.rmtree(source_view)
    shutil.copytree(source, source_view)
    for patch in patches:
        run(["git", "apply", "--no-index", "--check", patch], cwd=source_view)
        run(["git", "apply", "--no-index", patch], cwd=source_view)
    source = source_view
    objc_dir = source / "objc/NativeAdrenoMetalV2"
    pm4_dir = source / "cpp/pm4-a740"
    air_dir = source / "cpp/air-to-nir"
    schema_inc = source / "schema/include"
    rust_manifest = source / "Cargo.toml"
    pac_c = objc_dir / "RustPacBoundary.c"
    mm_file = objc_dir / "NativeAdrenoMetalV2.mm"
    for req in (rust_manifest, schema_inc, pac_c, mm_file):
        require(req.exists(), f"Missing NativeMetal input: {req}")

    schema_test = work / "schema_layout_test"
    run([tools["clang++"], "-std=c++20", "-isysroot", tools["sdk"], "-I", schema_inc,
         source / "schema/tests/schema_layout_test.cpp", "-o", schema_test])
    run([schema_test])
    obj_dir = work / "objs"
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    obj_dir.mkdir(parents=True)

    # 1. Build Rust native-metal-v2-ffi staticlib for arm64e-apple-darwin
    cargo_env = dict(os.environ, RUSTC_BOOTSTRAP="1", MACOSX_DEPLOYMENT_TARGET="27.0")
    cargo_target = work / "cargo-target"
    run(
        [
            tools["cargo"], "+1.98.0", "build", "--locked", "--release",
            "-Z", "build-std=std,panic_unwind",
            "--target", RUST_TRIPLE,
            "--manifest-path", rust_manifest,
            "-p", "native-metal-v2-ffi",
            "--target-dir", cargo_target,
        ],
        env=cargo_env,
    )
    rust_lib = cargo_target / RUST_TRIPLE / "release/libnative_metal_v2_ffi.a"
    require(rust_lib.is_file(), f"Missing Rust staticlib: {rust_lib}")

    # 2. Rename C callback imports in Rust archive to PAC-signing wrappers
    rust_lib_pac = work / "libnative_metal_v2_ffi_pac.a"
    run(
        [
            tools["llvm_objcopy"],
            *[f"--redefine-sym={a}={b}" for a, b in PAC_RENAMES.items()],
            rust_lib,
            rust_lib_pac,
        ]
    )

    # 3. Compile RustPacBoundary.c, cpp/pm4-a740, cpp/air-to-nir, and NativeAdrenoMetalV2.mm
    common_flags = ["-target", TRIPLE, "-isysroot", tools["sdk"], "-O2", "-g", "-DNDEBUG=1", "-fstack-protector-strong"]
    pac_obj = obj_dir / "RustPacBoundary.o"
    jobs: list[tuple[list[str | Path], Path]] = [
        ([tools["clang"], *common_flags, "-std=c11", "-Wall", "-Wextra", "-Werror", "-c", pac_c, "-o", pac_obj], pac_obj)
    ]

    pm4_inc = [
        "-I", schema_inc,
        "-I", pm4_dir / "include",
        "-isystem", pm4_dir / "third_party/mesa-registers/generated",
        "-isystem", pm4_dir / "third_party/mesa-registers",
    ]
    pm4_objs = []
    for name in PM4_SOURCES:
        src = pm4_dir / "src" / name
        obj = obj_dir / f"pm4_{src.stem}.o"
        pm4_objs.append(obj)
        jobs.append(
            (
                [
                    tools["clang++"], *common_flags, "-O3", "-std=c++20",
                    "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-missing-field-initializers",
                    *pm4_inc, "-c", src, "-o", obj,
                ],
                obj,
            )
        )

    mesa_inc = [
        "-isystem", mesa_src / "include",
        "-isystem", mesa_src / "src",
        "-isystem", mesa_src / "src/compiler",
        "-isystem", mesa_src / "src/compiler/nir",
        "-isystem", mesa_src / "src/freedreno",
        "-isystem", mesa_src / "src/freedreno/common",
        "-isystem", mesa_src / "src/freedreno/ir3",
        "-isystem", mesa_build / "src",
        "-isystem", mesa_build / "src/compiler",
        "-isystem", mesa_build / "src/compiler/nir",
        "-isystem", mesa_build / "src/freedreno/ir3",
        "-isystem", mesa_build / "src/freedreno/isa",
    ]
    mesa_abi_defs = [
        "-DNM_AIR_HAS_MESA=1",
        "-DHAVE_FUNC_ATTRIBUTE_PACKED=1",
        "-DUTIL_ARCH_LITTLE_ENDIAN=1",
        "-DUTIL_ARCH_BIG_ENDIAN=0",
        "-DHAVE_PTHREAD=1",
        "-DHAVE_TIMESPEC_GET=1",
        "-DHAVE_STRUCT_TIMESPEC=1",
    ]
    air_objs = []
    for name in AIR_SOURCES:
        src = air_dir / "src" / name
        obj = obj_dir / f"air_{src.stem}.o"
        air_objs.append(obj)
        jobs.append(
            (
                [
                    tools["clang++"], *common_flags, "-std=c++20",
                    "-Wall", "-Wextra", "-Wno-deprecated-declarations",
                    "-Wno-c99-designator", "-Wno-nested-anon-types", "-Wno-gnu-anonymous-struct",
                    *mesa_abi_defs,
                    "-I", schema_inc, "-I", air_dir / "include", "-I", air_dir / "src",
                    *mesa_inc,
                    "-c", src, "-o", obj,
                ],
                obj,
            )
        )

    mm_text = mm_file.read_text(encoding="utf-8")
    for marker in (
        'sel_registerName("additionalCompilerArguments")',
        'static void nm_v2_install_high_fps_unlock_once(void)',
        'const BOOL videoPool =',
        'const BOOL wantsCiHeader =',
        '- (id<MTLArgumentEncoder>)newArgumentEncoderWithBufferBinding:',
        '- (id<MTLArgumentEncoder>)newIndirectArgumentEncoderWithLayout:',
    ):
        require(mm_text.count(marker) == 1, f"Expected one NativeMetal implementation of {marker}")
    require(
        mm_text.count('const BOOL skipPoolZero =') == 2,
        "Expected skipPoolZero only in TILED_6_3 depth and LINEAR fallback pools (never UBWC_4)",
    )

    objc_obj = obj_dir / "NativeAdrenoMetalV2.o"
    jobs.append(
        (
            [
                tools["clang++"], *common_flags, "-std=c++20",
                "-fno-exceptions", "-fno-objc-exceptions", "-fobjc-arc",
                "-DNM_V2_HAS_AIR_COMPILER=1", "-DNM_V2_HAS_AIR_CACHE=1",
                "-Wno-deprecated-declarations", "-Wno-unused-parameter", "-Wno-missing-field-initializers",
                "-I", schema_inc,
                "-I", pm4_dir / "include",
                "-I", air_dir / "include",
                "-I", objc_dir,
                "-x", "objective-c++",
                "-c", mm_file, "-o", objc_obj,
            ],
            objc_obj,
        )
    )

    compile_parallel(jobs)

    pm4_lib = work / "libpm4_a740.a"
    air_lib = work / "libair_to_nir.a"
    pm4_lib.unlink(missing_ok=True)
    air_lib.unlink(missing_ok=True)
    run([tools["ar"], "rcs", pm4_lib, *pm4_objs])
    run([tools["ar"], "rcs", air_lib, *air_objs])

    # 4. Link arm64e MH_BUNDLE
    out_dir.mkdir(parents=True, exist_ok=True)
    out_bundle = out_dir / "NativeAdrenoMetal.bundle"
    if out_bundle.exists():
        shutil.rmtree(out_bundle)
    code_dir = out_bundle / "Contents/MacOS"
    res_dir = out_bundle / "Contents/Resources"
    code_dir.mkdir(parents=True)
    res_dir.mkdir(parents=True)
    exe = code_dir / "NativeAdrenoMetal"
    link_map = work / "NativeAdrenoMetal.map"

    run(
        [
            tools["clang++"], *common_flags, "-std=c++20", "-bundle",
            objc_obj, pac_obj, rust_lib_pac, pm4_lib, air_lib,
            *[mesa_build / rel for rel in MESA_COMPILER_ARCHIVES],
            "-Wl,-dead_strip", f"-Wl,-map,{link_map}",
            "-lobjc", "-lc++", "-lz", "-lm",
            "-framework", "Foundation", "-framework", "CoreFoundation",
            "-framework", "Metal", "-framework", "IOSurface", "-framework", "IOKit",
            "-F", f"{tools['sdk']}/System/Library/PrivateFrameworks", "-framework", "IOGPU",
            "-o", exe,
        ]
    )

    # 5. Rewrite Rust indirect branches BEFORE strip & codesign
    run([sys.executable, tools["rust_pac_rewrite"], exe, link_map, rust_lib_pac.name])
    run([tools["strip"], "-x", exe])
    dsym = code_dir / "NativeAdrenoMetal.dSYM"
    if dsym.exists():
        dsym_dst = out_dir / "NativeAdrenoMetal.dSYM"
        shutil.rmtree(dsym_dst, ignore_errors=True)
        shutil.move(str(dsym), str(dsym_dst))

    # 6. Info.plist + gpu-build.json + post-link zero-Vulkan audit + 4 KiB-page codesign
    (out_bundle / "Contents/Info.plist").write_bytes(
        plistlib.dumps(
            {
                "CFBundleIdentifier": "org.blu-sharky.NativeAdrenoMetal",
                "CFBundleExecutable": "NativeAdrenoMetal",
                "CFBundlePackageType": "BNDL",
                "CFBundleVersion": "3",
                "CFBundleShortVersionString": "3",
                "LSMinimumSystemVersion": "27.0",
                "NSPrincipalClass": "NativeAdrenoMetalDevice",
            },
            fmt=plistlib.FMT_XML,
        )
    )

    hygiene = audit_post_link_macho(exe, tools)
    gpu_build = {
        "backend": "native_adreno750",
        "board": "tb710fu",
        "chip_id": "0x43051401",
        "driver": "NativeAdrenoMetalV2",
        "driver_repository": "https://github.com/breezeczz/UniXNU-caihong",
        "driver_subdir": CAIHONG_DRIVER,
        "driver_rev": driver_rev,
        "driver_patches": {rel: sha256_file(device_root / rel) for rel in DEVICE_NATIVE_METAL_PATCHES},
        "driver_patch_sha256": sha256_file(patches[0]),
        "target": "macos27",
        "mesa_compiler_commit": EXPECTED_MESA_COMMIT,
        "m2v_runtime": False,
        "turnip_runtime": False,
        "unsigned_executable_sha256": sha256_file(exe),
        "linked_dylibs": hygiene["dylibs"],
    }
    (res_dir / "gpu-build.json").write_text(json.dumps(gpu_build, indent=2) + "\n", encoding="utf-8")

    run([tools["codesign"], "--force", "--sign", "-", "--pagesize", "4096", "--identifier", "org.blu-sharky.NativeAdrenoMetal", out_bundle])
    run([tools["codesign"], "--verify", "--strict", out_bundle])
    sig = subprocess.run([tools["codesign"], "--display", "--verbose=4", str(out_bundle)], check=True, capture_output=True, text=True).stderr
    require(bool(re.search(r"^Page size=4096$", sig, re.M)), "Signature must use 4 KiB pages")
    cdhash_m = re.search(r"^CDHash=([0-9a-f]{40})$", sig, re.M)
    require(cdhash_m is not None, f"Could not extract CDHash from codesign output:\n{sig}")
    cdhash = cdhash_m.group(1)

    # 7. Pack NGPUADD2 container using official UniXNU/scripts/make-gpu-addon.py
    addon_bin = out_dir / "gpuaddon.bin"
    addon_bin.unlink(missing_ok=True)
    make_addon = framework / "scripts/make-gpu-addon.py"
    require(make_addon.is_file(), f"Missing {make_addon}")
    addon_cmd = [sys.executable, make_addon, "--prefix", "GPUBundles", "--no-daemon"]
    if publish:
        addon_cmd.append("--publish")
    addon_cmd.append(addon_bin)
    run(addon_cmd, env=dict(os.environ, ADRENO_PLUGIN_DIR=str(out_dir)))

    addon_bytes = addon_bin.stat().st_size
    if budget_bytes > 0:
        require(addon_bytes <= budget_bytes, f"gpuaddon.bin ({addon_bytes} B) exceeds budget ({budget_bytes} B)")

    receipt = {
        **gpu_build,
        "cdhash": cdhash,
        "executable_bytes": exe.stat().st_size,
        "signed_executable_sha256": sha256_file(exe),
        "publish": publish,
        "addon": addon_bin.name,
        "addon_bytes": addon_bytes,
        "addon_sha256": sha256_file(addon_bin),
        "budget_bytes": budget_bytes,
        "cdhashes": [cdhash],
    }
    (out_dir / "report.json").write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
    print(
        f"PASS: NativeAdrenoMetalV2 built & audited (exe={receipt['executable_bytes']} B, "
        f"addon={addon_bytes} B, CDHash={cdhash}, zero Vulkan/Turnip/m2v)",
        flush=True,
    )
    return receipt


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--source", type=Path, default=Path(".work/caihong") / CAIHONG_DRIVER, help="Pinned caihong PadNativeMetal source")
    ap.add_argument("--framework", type=Path, default=Path(".work/UniXNU"), help="Pinned UniXNU framework checkout")
    ap.add_argument("--mesa-src", type=Path, default=Path(".work/mesa-src"), help="Mesa 85fda3b36405 sparse checkout")
    ap.add_argument("--mesa-build", type=Path, default=Path(".work/mesa-compiler-macos27"), help="Mesa compiler-only arm64e build dir")
    ap.add_argument("--out", type=Path, default=Path("build/tb710fu-native-metal-v2"), help="Output directory")
    ap.add_argument("--work", type=Path, default=Path(".work/native-metal-v2-work"), help="Intermediate build dir")
    ap.add_argument("--publish", action="store_true", help="Include GPUBundles/NativeAdrenoMetal.publish marker")
    ap.add_argument("--budget-bytes", type=int, default=12 * 1024 * 1024, help="Max compressed NGPUADD2 size")
    args = ap.parse_args(argv)

    build_native_metal_v2(
        source=args.source.resolve(),
        framework=args.framework.resolve(),
        mesa_src=args.mesa_src.resolve(),
        mesa_build=args.mesa_build.resolve(),
        out_dir=args.out.resolve(),
        work=args.work.resolve(),
        publish=args.publish,
        budget_bytes=args.budget_bytes,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
