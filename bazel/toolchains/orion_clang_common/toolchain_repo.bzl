"""Shared implementation for ORION aarch64 Clang Bazel C++ toolchains.

Two variants share this file:

  cross  (@orion_clang_cross_aarch64)
         x86_64 host -> aarch64 target. Uses the host clang with
         --target=aarch64-linux-gnu --sysroot=$ORION_SYSROOT. Linker is
         lld when available, otherwise the aarch64-linux-gnu binutils.

  native (@orion_clang_native_aarch64)
         aarch64 host -> aarch64 target. Plain host clang, no sysroot.

When the required compiler/sysroot is absent the rule emits stub compilers so
the --extra_toolchains label always resolves; x86_64 builds never select the
toolchain and pay no cost. The failure surfaces only when --config=arm64 is
actually used on a host without a sysroot.
"""

def _resolve_tool(rctx, candidates, fallback):
    for candidate in candidates:
        result = rctx.execute(["/bin/sh", "-c", "command -v " + candidate + " 2>/dev/null"])
        if result.return_code == 0 and result.stdout.strip():
            return result.stdout.strip()
    return fallback

def _dedupe(dirs):
    seen = {}
    out = []
    for d in dirs:
        if d and d not in seen:
            seen[d] = True
            out.append(d)
    return out

def _under(root, path):
    if root == "/":
        return "/" + path.lstrip("/")
    return root + "/" + path.lstrip("/")

def _clang_include_dirs(rctx, cxx, sysroot, target_triple):
    """Resource dir + libstdc++/system headers for the selected sysroot."""
    dirs = []

    res = rctx.execute([cxx, "-print-resource-dir"])
    if res.return_code == 0 and res.stdout.strip():
        dirs.append(res.stdout.strip() + "/include")

    root = "/" if not sysroot or sysroot == "/" else sysroot.rstrip("/")

    # libstdc++ headers: <sysroot>/usr/include/c++/<version>.
    cpp_base = _under(root, "usr/include/c++")
    version_result = rctx.execute(["/bin/sh", "-c", "ls -d \"%s\"/[0-9]* 2>/dev/null | head -1" % cpp_base])
    cpp_version = version_result.stdout.strip()
    if version_result.return_code == 0 and cpp_version:
        dirs.append(cpp_version)
        dirs.append(cpp_version + "/" + target_triple)
        dirs.append(cpp_version + "/backward")

    for suffix in [
        "usr/include/" + target_triple,
        "usr/local/include",
        "usr/include",
        "opt/ros/jazzy/include",
    ]:
        dirs.append(_under(root, suffix))

    # Native libraries (Eigen/OpenCV/PCL/VTK) are not part of the ROS prefix;
    # add their conventional Ubuntu 24.04 include roots when present so Bazel's
    # include validation accepts -isystem and the sandbox can find them.
    for suffix in [
        "usr/include/eigen3",
        "usr/include/opencv4",
        "usr/include/pcl-1.14",
        "usr/include/vtk-9.1",
    ]:
        path = _under(root, suffix)
        if rctx.path(path).exists:
            dirs.append(path)

    return _dedupe(dirs)

def _gcc_runtime_dir(rctx, sysroot, target_triple):
    base = sysroot.rstrip("/") + "/usr/lib/gcc/" + target_triple
    result = rctx.execute(["/bin/sh", "-c", "ls -d \"%s\"/[0-9]* 2>/dev/null | head -1" % base])
    if result.return_code == 0 and result.stdout.strip():
        return result.stdout.strip()
    return ""

def _stub_script(message):
    return """#!/bin/sh
echo "%s" >&2
exit 1
""" % message

def _write_stub(rctx, cfg):
    message = (
        "%s is not configured. Set %s (or pass toolchain_root), then run: " +
        "bazel fetch @%s//..."
    ) % (cfg.repo_name, cfg.env_var, cfg.repo_name)
    script = _stub_script(message)
    rctx.file("bin/" + cfg.cc, content = script, executable = True)
    rctx.file("bin/" + cfg.cxx, content = script, executable = True)
    _write_build(rctx, cfg, [], [], [])

def _write_build(rctx, cfg, include_dirs, extra_compile_flags, link_flags):
    ar_path = _resolve_tool(rctx, cfg.ar_candidates, "/usr/bin/ar")
    strip_path = _resolve_tool(rctx, cfg.strip_candidates, "/usr/bin/strip")
    objcopy_path = _resolve_tool(rctx, cfg.objcopy_candidates, "/usr/bin/objcopy")
    objdump_path = _resolve_tool(rctx, cfg.objdump_candidates, "/usr/bin/objdump")
    nm_path = _resolve_tool(rctx, cfg.nm_candidates, "/usr/bin/nm")

    include_repr = ",\n        ".join(['"%s"' % d for d in include_dirs])
    compile_flags_repr = repr(extra_compile_flags)
    link_flags_repr = repr(link_flags)

    rctx.file(
        "BUILD.bazel",
        """load("@bazel_tools//tools/cpp:unix_cc_toolchain_config.bzl", "cc_toolchain_config")
load("@rules_cc//cc/toolchains:cc_toolchain.bzl", "cc_toolchain")

package(default_visibility = ["//visibility:public"])

cc_toolchain_config(
    name = "orion_cc_config",
    toolchain_identifier = "{repo_name}",
    host_system_name = "{host_system_name}",
    target_system_name = "{target_system_name}",
    cpu = "{cpu}",
    target_libc = "glibc",
    compiler = "clang",
    abi_version = "clang",
    abi_libc_version = "local",
    cxx_builtin_include_directories = [
        {include_repr}
    ],
    tool_paths = {{
        "gcc": "bin/{cc}",
        "g++": "bin/{cxx}",
        "ld": "bin/{cxx}",
        "cpp": "bin/{cxx}",
        "ar": "{ar_path}",
        "strip": "{strip_path}",
        "objcopy": "{objcopy_path}",
        "objdump": "{objdump_path}",
        "nm": "{nm_path}",
    }},
    compile_flags = {compile_flags_repr},
    cxx_flags = ["-std=c++17"],
    link_flags = {link_flags_repr},
    unfiltered_compile_flags = [],
    dbg_compile_flags = ["-g"],
    fastbuild_compile_flags = [],
    opt_compile_flags = [
        "-g0",
        "-O2",
        "-D_FORTIFY_SOURCE=1",
        "-DNDEBUG",
        "-ffunction-sections",
        "-fdata-sections",
    ],
    opt_link_flags = ["-Wl,--gc-sections"],
)

filegroup(name = "empty", srcs = [])

filegroup(
    name = "all_toolchain_files",
    srcs = glob(["bin/**"]),
)

cc_toolchain(
    name = "orion_cc_toolchain",
    all_files = ":all_toolchain_files",
    ar_files = ":all_toolchain_files",
    compiler_files = ":all_toolchain_files",
    dwp_files = ":empty",
    linker_files = ":all_toolchain_files",
    objcopy_files = ":all_toolchain_files",
    strip_files = ":all_toolchain_files",
    toolchain_config = ":orion_cc_config",
)

toolchain(
    name = "cc_toolchain",
    exec_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:{exec_cpu}",
    ],
    target_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:arm64",
    ],
    toolchain = ":orion_cc_toolchain",
    toolchain_type = "@bazel_tools//tools/cpp:toolchain_type",
)
""".format(
            repo_name = cfg.repo_name,
            host_system_name = cfg.host_system_name,
            target_system_name = cfg.target_system_name,
            cpu = cfg.cpu,
            include_repr = include_repr,
            cc = cfg.cc,
            cxx = cfg.cxx,
            ar_path = ar_path,
            strip_path = strip_path,
            objcopy_path = objcopy_path,
            objdump_path = objdump_path,
            nm_path = nm_path,
            compile_flags_repr = compile_flags_repr,
            link_flags_repr = link_flags_repr,
            exec_cpu = cfg.exec_cpu,
        ),
    )

def _write_wrapper(rctx, path, compiler, flags):
    args = " ".join(['"%s"' % f for f in flags])
    rctx.file(
        "bin/" + path,
        content = """#!/bin/sh
# Generated by ORION toolchain repository rule. Do not edit.
exec "{compiler}" {flags} "$@"
""".format(compiler = compiler, flags = args),
        executable = True,
    )

def _orion_clang_toolchain_impl(rctx):
    cfg = _CONFIGS[rctx.attr._variant]

    if cfg.variant == "cross":
        sysroot = rctx.attr.sysroot or rctx.os.environ.get(cfg.env_var, "") or cfg.default_sysroot
        if not rctx.path(sysroot).exists:
            _write_stub(rctx, cfg)
            return
    else:
        if rctx.os.arch not in ("aarch64", "arm64"):
            _write_stub(rctx, cfg)
            return
        sysroot = "/"

    clang_root = rctx.attr.toolchain_root or rctx.os.environ.get(cfg.clang_env_var, "")
    if clang_root:
        cxx = clang_root.rstrip("/") + "/bin/" + cfg.cxx
        cc = clang_root.rstrip("/") + "/bin/" + cfg.cc
    else:
        cxx = _resolve_tool(rctx, cfg.cxx_candidates, "")
        cc = _resolve_tool(rctx, cfg.cc_candidates, "")

    if not cxx or not rctx.path(cxx).exists:
        _write_stub(rctx, cfg)
        return

    include_dirs = _clang_include_dirs(rctx, cxx, sysroot, cfg.target_triple)
    flags = []
    link_flags = []
    if cfg.variant == "cross":
        flags = [
            "--target=" + cfg.target_triple,
            "--sysroot=" + sysroot,
            "--gcc-toolchain=" + sysroot.rstrip("/") + "/usr",
        ]

        # Prefer lld for cross links when the host has it; otherwise clang
        # falls back to aarch64-linux-gnu-ld from binutils.
        if _resolve_tool(rctx, ["ld.lld", "ld.lld-18", "ld.lld-17"], ""):
            flags.append("-fuse-ld=lld")
        link_flags = [
            "-L" + sysroot.rstrip("/") + "/usr/lib/" + cfg.target_triple,
            "-L" + sysroot.rstrip("/") + "/usr/lib",
            "-L" + sysroot.rstrip("/") + "/lib/" + cfg.target_triple,
            "-L" + sysroot.rstrip("/") + "/lib",
        ]
        gcc_runtime = _gcc_runtime_dir(rctx, sysroot, cfg.target_triple)
        if gcc_runtime:
            flags.append("-B" + gcc_runtime)
            link_flags.append("-L" + gcc_runtime)

    # Make the discovered sysroot headers explicit: clang's GCC autodetection
    # differs between native and cross sysroots, and Bazel only uses
    # cxx_builtin_include_directories for include checking, not search paths.
    for include_dir in include_dirs:
        flags.append("-isystem" + include_dir)

    _write_wrapper(rctx, cfg.cc, cc, flags)
    _write_wrapper(rctx, cfg.cxx, cxx, flags)
    _write_build(rctx, cfg, include_dirs, flags, link_flags)

def _make_repository_rule(variant):
    cfg = _CONFIGS[variant]
    return repository_rule(
        implementation = _orion_clang_toolchain_impl,
        attrs = {
            "toolchain_root": attr.string(
                doc = "Optional clang install root (bin/%s, bin/%s)." % (cfg.cc, cfg.cxx),
            ),
            "sysroot": attr.string(
                doc = "Target sysroot. Defaults to $%s." % cfg.env_var,
            ),
            "_variant": attr.string(default = variant),
        },
        environ = [cfg.env_var, cfg.clang_env_var],
        local = True,
    )

_CONFIGS = {
    "cross": struct(
        variant = "cross",
        repo_name = "orion_clang_cross_aarch64",
        env_var = "ORION_SYSROOT",
        clang_env_var = "ORION_CLANG_CROSS_ROOT",
        default_sysroot = "/opt/orion/sysroot/arm64",
        cc = "orion-aarch64-clang",
        cxx = "orion-aarch64-clang++",
        cc_candidates = ["clang", "clang-18", "clang-17"],
        cxx_candidates = ["clang++", "clang++-18", "clang++-17"],
        ar_candidates = ["aarch64-linux-gnu-ar", "llvm-ar-18", "llvm-ar", "ar"],
        strip_candidates = ["aarch64-linux-gnu-strip", "llvm-strip-18", "llvm-strip", "strip"],
        objcopy_candidates = ["aarch64-linux-gnu-objcopy", "llvm-objcopy-18", "llvm-objcopy", "objcopy"],
        objdump_candidates = ["aarch64-linux-gnu-objdump", "llvm-objdump-18", "llvm-objdump", "objdump"],
        nm_candidates = ["aarch64-linux-gnu-nm", "llvm-nm-18", "llvm-nm", "nm"],
        host_system_name = "x86_64-unknown-linux-gnu",
        target_system_name = "aarch64-unknown-linux-gnu",
        target_triple = "aarch64-linux-gnu",
        cpu = "aarch64",
        exec_cpu = "x86_64",
    ),
    "native": struct(
        variant = "native",
        repo_name = "orion_clang_native_aarch64",
        env_var = "ORION_SYSROOT",
        clang_env_var = "ORION_CLANG_NATIVE_ROOT",
        default_sysroot = "/",
        cc = "orion-aarch64-clang",
        cxx = "orion-aarch64-clang++",
        cc_candidates = ["clang", "clang-18", "clang-17"],
        cxx_candidates = ["clang++", "clang++-18", "clang++-17"],
        ar_candidates = ["llvm-ar-18", "llvm-ar", "ar"],
        strip_candidates = ["llvm-strip-18", "llvm-strip", "strip"],
        objcopy_candidates = ["llvm-objcopy-18", "llvm-objcopy", "objcopy"],
        objdump_candidates = ["llvm-objdump-18", "llvm-objdump", "objdump"],
        nm_candidates = ["llvm-nm-18", "llvm-nm", "nm"],
        host_system_name = "aarch64-unknown-linux-gnu",
        target_system_name = "aarch64-unknown-linux-gnu",
        target_triple = "aarch64-linux-gnu",
        cpu = "aarch64",
        exec_cpu = "arm64",
    ),
}

orion_clang_cross_aarch64_repository = _make_repository_rule("cross")
orion_clang_native_aarch64_repository = _make_repository_rule("native")
