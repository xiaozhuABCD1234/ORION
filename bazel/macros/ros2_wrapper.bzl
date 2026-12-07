"""ros2_wrapped_binary: wrap a ROS 2 node binary in a /bin/sh launcher.

A py_binary wrapper would pull the full hermetic CPython toolchain into every
node's runfiles, including pure-C++ nodes. The generated script only needs
/bin/sh on the target, bakes the inner binary's runfiles path at analysis time,
and precomputes the typesupport library directories that rmw dlopen()s by name.
"""

# ROS 2 Jazzy on Ubuntu 24.04 uses the system Python 3.12.
_PYTHONPATH_SETUP = """
# Python nodes: system ROS Jazzy site-packages first, then whatever the caller
# already set. Keep in sync with .bazelrc run --run_env.
_pp=""
for _d in \\
    /opt/ros/jazzy/lib/python3.12/site-packages \\
    /opt/ros/jazzy/local/lib/python3.12/dist-packages \\
    /usr/lib/python3/dist-packages \\
    /usr/local/lib/python3.12/dist-packages; do
    if [ -d "$_d" ]; then _pp="${_pp:+$_pp:}$_d"; fi
done
if [ -n "$_pp" ]; then
    PYTHONPATH="$_pp${PYTHONPATH:+:$PYTHONPATH}"
    export PYTHONPATH
fi
"""

def _runfiles_path(file):
    short_path = file.short_path
    if short_path.startswith("../"):
        return short_path[len("../"):]
    return "_main/" + short_path

def _is_rosidl_runtime_lib(basename):
    if not basename.startswith("lib") or ".so" not in basename:
        return False
    return "__rosidl_typesupport_" in basename or "__rosidl_generator_py" in basename

def _ros2_wrapped_binary_impl(ctx):
    inner_info = ctx.attr.binary[DefaultInfo]
    inner_exe = inner_info.files_to_run.executable
    inner_runfiles = inner_info.default_runfiles

    lib_dirs = []
    for file in inner_runfiles.files.to_list():
        if not _is_rosidl_runtime_lib(file.basename):
            continue
        lib_dir = _runfiles_path(file).rsplit("/", 1)[0]
        if lib_dir not in lib_dirs:
            lib_dirs.append(lib_dir)

    script = ctx.actions.declare_file(ctx.label.name)
    ctx.actions.expand_template(
        template = ctx.file._template,
        output = script,
        substitutions = {
            "%{INNER}%": _runfiles_path(inner_exe),
            "%{PYTHONPATH_SETUP}%": _PYTHONPATH_SETUP if ctx.attr.include_python_env else "",
            "%{TYPESUPPORT_DIRS}%": ":".join(["$RUNFILES_DIR/" + d for d in lib_dirs]),
        },
        is_executable = True,
    )
    runfiles = inner_runfiles.merge(ctx.runfiles(files = [inner_exe]))
    return [DefaultInfo(executable = script, runfiles = runfiles)]

ros2_wrapped_binary = rule(
    implementation = _ros2_wrapped_binary_impl,
    executable = True,
    doc = "Executable /bin/sh wrapper whose runfiles are exactly the wrapped binary's closure.",
    attrs = {
        "binary": attr.label(
            mandatory = True,
            executable = True,
            cfg = "target",
            doc = "The node binary to wrap (cc_binary or py_binary).",
        ),
        "include_python_env": attr.bool(
            default = False,
            doc = "Also export the ROS Jazzy PYTHONPATH roots (python nodes only).",
        ),
        "_template": attr.label(
            default = "//bazel/tools:ros2_node_wrapper.sh.tpl",
            allow_single_file = True,
        ),
    },
)
