"""Repository rule bridging the system ROS 2 Jazzy installation into Bazel.

Reads ORION_SYSROOT (set by --config=arm64) and, when non-empty and not "/",
uses <sysroot>/opt/ros/jazzy as the ROS prefix. ORION_ROS_ROOT overrides both
for unusual host layouts. Native x86_64/aarch64 builds use /opt/ros/jazzy.

The generated BUILD file links against the real prefix at build time but bakes
the runtime rpath /opt/ros/jazzy/lib, which is where the board release installs
ROS 2 (docs/bazel-refactor-plan.md §3.3, §6.4).
"""

def _first_existing(rctx, candidates):
    for candidate in candidates:
        if rctx.path(candidate).exists:
            return candidate
    return candidates[-1]

def _ros_jazzy_repo_impl(rctx):
    sysroot = rctx.os.environ.get("ORION_SYSROOT", "").strip()
    override = rctx.os.environ.get("ORION_ROS_ROOT", "").strip()

    if override:
        root = override
    elif sysroot and sysroot != "/":
        root = sysroot.rstrip("/") + "/opt/ros/jazzy"
    else:
        root = rctx.attr.default_root

    if not rctx.path(root).exists:
        fail(
            "ROS 2 Jazzy not found at %s. Install ros-jazzy-ros-base or point " +
            "ORION_SYSROOT at an exported aarch64 sysroot (see docker/sysroot/export.sh)." % root,
        )

    for directory in ("include", "lib", "share", "local"):
        source = root + "/" + directory
        if rctx.path(source).exists:
            rctx.symlink(source, directory)

    # Some aarch64 ROS installs put shared objects in lib/aarch64-linux-gnu.
    multiarch = _first_existing(rctx, [
        root + "/lib/aarch64-linux-gnu",
        root + "/lib",
    ])
    python_site = _first_existing(rctx, [
        root + "/lib/python3.12/site-packages",
        root + "/local/lib/python3.12/dist-packages",
    ])

    # ROS Jazzy uses two include layouts:
    #   include/<pkg>/<pkg>/...  -> export include/<pkg>
    #   include/<pkg>/...        -> the global include root is enough
    # Build the exact export list the way ament does instead of hardcoding it.
    listing = rctx.execute([
        "/bin/sh",
        "-c",
        "for d in \"%s/include\"/*; do [ -d \"$d\" ] || continue; b=$(basename \"$d\"); " % root +
        "[ -d \"$d/$b\" ] && printf '%s\\n' \"$b\"; done",
    ])
    include_roots = ["include"] + [
        "include/" + package
        for package in listing.stdout.splitlines()
        if package
    ]

    if rctx.path(python_site).exists:
        rctx.symlink(python_site, "python_site_packages")

    rctx.template(
        "BUILD.bazel",
        rctx.attr.build_tpl,
        substitutions = {
            "__ROS_ROOT__": root,
            "__ROS_LIB__": root + "/lib",
            "__ROS_MULTIARCH_LIB__": multiarch,
            "__ROS_RUNTIME_LIB__": "/opt/ros/jazzy/lib",
            "__ROS_PYTHON_SITE_PACKAGES__": python_site,
            "__ROS_INCLUDE_ROOTS__": repr(include_roots),
        },
    )

    # C++ and Python bridges live in one external package. Append the Python
    # part so @ros_jazzy//:rclpy / :rosidl_parser share the same repo mapping.
    if rctx.attr.py_build_tpl:
        rctx.file(
            "BUILD.bazel",
            rctx.read("BUILD.bazel") + "\n" + rctx.read(rctx.attr.py_build_tpl),
            executable = False,
        )

ros_jazzy_repository = repository_rule(
    implementation = _ros_jazzy_repo_impl,
    attrs = {
        "default_root": attr.string(
            default = "/opt/ros/jazzy",
            doc = "ROS prefix used when ORION_SYSROOT is unset or '/'.",
        ),
        "build_tpl": attr.label(
            default = "//third_party/ros:ros_cc.BUILD",
            doc = "BUILD template for the C++ bridge.",
        ),
        "py_build_tpl": attr.label(
            default = "//third_party/ros:ros_py.BUILD",
            doc = "BUILD template appended for the Python bridge.",
        ),
    },
    environ = ["ORION_SYSROOT", "ORION_ROS_ROOT"],
)
