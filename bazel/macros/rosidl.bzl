"""Bazel macros for ROS 2 interface (.msg) packages.

Only messages are supported, matching docs/bazel-refactor-plan.md §3.1. The
generated code follows the ament layout:

  _generated/rosidl_generator_c/<pkg>/msg/...
  _generated/rosidl_generator_cpp/<pkg>/msg/...
  ...

The macro builds the six per-package typesupport shared libraries that the
rosidl dispatch code dlopen()s by name, and links the four runtime ones as
DT_NEEDED via cc_import so their SONAMEs are already loaded when dispatch runs.
"""

load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_import", "cc_library")
load("@rules_python//python:py_library.bzl", "py_library")

def _basename(path):
    return path.rsplit("/", 1)[-1]

def _msg_type_name(msg):
    base = _basename(msg)
    if not base.endswith(".msg"):
        fail("Only .msg files are supported: {}".format(msg))
    return base[:-4]

def _is_upper(char):
    return char != char.lower()

def _is_lower_or_digit(char):
    return char == char.lower() and char != char.upper()

def _snake_case(name):
    out = []
    for index in range(len(name)):
        char = name[index]
        prev = name[index - 1] if index > 0 else ""
        next_char = name[index + 1] if index + 1 < len(name) else ""
        if (
            index > 0 and
            _is_upper(char) and
            (_is_lower_or_digit(prev) or (next_char and _is_lower_or_digit(next_char)))
        ):
            out.append("_")
        out.append(char.lower())
    return "".join(out)

# -- Generated file names ---------------------------------------------------
def _c_headers(package_name, snake_names):
    headers = [
        "_generated/rosidl_generator_c/{}/msg/rosidl_generator_c__visibility_control.h".format(package_name),
    ]
    for snake_name in snake_names:
        headers.extend([
            "_generated/rosidl_generator_c/{}/msg/{}.h".format(package_name, snake_name),
            "_generated/rosidl_generator_c/{}/msg/detail/{}__functions.h".format(package_name, snake_name),
            "_generated/rosidl_generator_c/{}/msg/detail/{}__struct.h".format(package_name, snake_name),
            "_generated/rosidl_generator_c/{}/msg/detail/{}__type_support.h".format(package_name, snake_name),
        ])
    return headers

def _c_generator_sources(package_name, snake_names):
    sources = []
    for snake_name in snake_names:
        sources.extend([
            "_generated/rosidl_generator_c/{}/msg/detail/{}__functions.c".format(package_name, snake_name),
            "_generated/rosidl_generator_c/{}/msg/detail/{}__type_support.c".format(package_name, snake_name),
            "_generated/rosidl_generator_c/{}/msg/detail/{}__description.c".format(package_name, snake_name),
        ])
    return sources

def _c_dispatch_sources(package_name, snake_names):
    return [
        "_generated/rosidl_generator_c/{}/msg/{}__type_support.cpp".format(package_name, snake_name)
        for snake_name in snake_names
    ]

def _cpp_headers(package_name, snake_names):
    headers = [
        "_generated/rosidl_generator_cpp/{}/msg/rosidl_generator_cpp__visibility_control.hpp".format(package_name),
    ]
    for snake_name in snake_names:
        headers.extend([
            "_generated/rosidl_generator_cpp/{}/msg/{}.hpp".format(package_name, snake_name),
            "_generated/rosidl_generator_cpp/{}/msg/detail/{}__builder.hpp".format(package_name, snake_name),
            "_generated/rosidl_generator_cpp/{}/msg/detail/{}__struct.hpp".format(package_name, snake_name),
            "_generated/rosidl_generator_cpp/{}/msg/detail/{}__traits.hpp".format(package_name, snake_name),
            "_generated/rosidl_generator_cpp/{}/msg/detail/{}__type_support.hpp".format(package_name, snake_name),
        ])
    return headers

def _cpp_dispatch_sources(package_name, snake_names):
    return [
        "_generated/rosidl_generator_cpp/{}/msg/{}__type_support.cpp".format(package_name, snake_name)
        for snake_name in snake_names
    ]

def _introspection_c_headers(package_name, snake_names):
    headers = [
        "_generated/rosidl_typesupport_introspection_c/{}/msg/rosidl_typesupport_introspection_c__visibility_control.h".format(package_name),
    ]
    for snake_name in snake_names:
        headers.append(
            "_generated/rosidl_typesupport_introspection_c/{}/msg/detail/{}__rosidl_typesupport_introspection_c.h".format(package_name, snake_name),
        )
    return headers

def _introspection_c_sources(package_name, snake_names):
    return [
        "_generated/rosidl_typesupport_introspection_c/{}/msg/detail/{}__type_support.c".format(package_name, snake_name)
        for snake_name in snake_names
    ]

def _introspection_cpp_headers(package_name, snake_names):
    return [
        "_generated/rosidl_typesupport_introspection_cpp/{}/msg/detail/{}__rosidl_typesupport_introspection_cpp.hpp".format(package_name, snake_name)
        for snake_name in snake_names
    ]

def _introspection_cpp_sources(package_name, snake_names):
    return [
        "_generated/rosidl_typesupport_introspection_cpp/{}/msg/detail/{}__type_support.cpp".format(package_name, snake_name)
        for snake_name in snake_names
    ]

def _fastrtps_c_headers(package_name, snake_names):
    headers = [
        "_generated/rosidl_typesupport_fastrtps_c/{}/msg/rosidl_typesupport_fastrtps_c__visibility_control.h".format(package_name),
    ]
    for snake_name in snake_names:
        headers.append(
            "_generated/rosidl_typesupport_fastrtps_c/{}/msg/detail/{}__rosidl_typesupport_fastrtps_c.h".format(package_name, snake_name),
        )
    return headers

def _fastrtps_c_sources(package_name, snake_names):
    return [
        "_generated/rosidl_typesupport_fastrtps_c/{}/msg/detail/{}__type_support_c.cpp".format(package_name, snake_name)
        for snake_name in snake_names
    ]

def _fastrtps_cpp_headers(package_name, snake_names):
    headers = [
        "_generated/rosidl_typesupport_fastrtps_cpp/{}/msg/rosidl_typesupport_fastrtps_cpp__visibility_control.h".format(package_name),
    ]
    for snake_name in snake_names:
        headers.append(
            "_generated/rosidl_typesupport_fastrtps_cpp/{}/msg/detail/{}__rosidl_typesupport_fastrtps_cpp.hpp".format(package_name, snake_name),
        )
    return headers

def _fastrtps_cpp_sources(package_name, snake_names):
    return [
        "_generated/rosidl_typesupport_fastrtps_cpp/{}/msg/detail/dds_fastrtps/{}__type_support.cpp".format(package_name, snake_name)
        for snake_name in snake_names
    ]

def _interface_includes():
    return [
        "_generated/rosidl_generator_c",
        "_generated/rosidl_generator_cpp",
        "_generated/rosidl_typesupport_introspection_c",
        "_generated/rosidl_typesupport_introspection_cpp",
        "_generated/rosidl_typesupport_fastrtps_c",
        "_generated/rosidl_typesupport_fastrtps_cpp",
    ]

def _runtime_typesupport_sos(package_name):
    return [
        "lib{}__rosidl_typesupport_fastrtps_c.so".format(package_name),
        "lib{}__rosidl_typesupport_fastrtps_cpp.so".format(package_name),
        "lib{}__rosidl_typesupport_introspection_c.so".format(package_name),
        "lib{}__rosidl_typesupport_introspection_cpp.so".format(package_name),
    ]

def _dispatch_typesupport_sos(package_name):
    return [
        "lib{}__rosidl_typesupport_c.so".format(package_name),
        "lib{}__rosidl_typesupport_cpp.so".format(package_name),
    ]

# -- Public helpers ---------------------------------------------------------
def rosidl_system_typesupport_linkopts(package_names):
    """Link flags for generated code that embeds system message types.

    The fastrtps/introspection generated sources call per-type conversion
    symbols from the dependency package's typesupport library. Those libraries
    are prebuilt in the ROS prefix; linking them also makes them DT_NEEDED so
    the typesupport dispatch resolves at run time.
    """
    opts = []
    for package_name in package_names:
        for suffix in ("fastrtps_c", "fastrtps_cpp", "introspection_c", "introspection_cpp"):
            opts.append("-l{}__rosidl_typesupport_{}".format(package_name, suffix))
    return opts

def ros2_interface_library(
        name,
        package_name,
        msgs,
        deps = [],
        linkopts = [],
        visibility = None,
        with_python = False):
    """Generate C/C++ (and optionally Python) bindings for .msg files.

    Creates <name>_cc; consumers include "<pkg>/msg/<snake>.hpp" and link it.
    """
    snake_names = [_snake_case(_msg_type_name(msg)) for msg in msgs]
    type_names = [_msg_type_name(msg) for msg in msgs]

    c_generator = _c_generator_sources(package_name, snake_names)
    c_dispatch = _c_dispatch_sources(package_name, snake_names)
    cpp_dispatch = _cpp_dispatch_sources(package_name, snake_names)
    introspection_c = _introspection_c_sources(package_name, snake_names)
    introspection_cpp = _introspection_cpp_sources(package_name, snake_names)
    fastrtps_c = _fastrtps_c_sources(package_name, snake_names)
    fastrtps_cpp = _fastrtps_cpp_sources(package_name, snake_names)
    headers = (
        _c_headers(package_name, snake_names) +
        _cpp_headers(package_name, snake_names) +
        _introspection_c_headers(package_name, snake_names) +
        _introspection_cpp_headers(package_name, snake_names) +
        _fastrtps_c_headers(package_name, snake_names) +
        _fastrtps_cpp_headers(package_name, snake_names)
    )

    python_sources = []
    python_py_sources = []
    if with_python:
        python_py_sources = [
            "_generated/rosidl_generator_py/{}/__init__.py".format(package_name),
            "_generated/rosidl_generator_py/{}/msg/__init__.py".format(package_name),
        ] + [
            "_generated/rosidl_generator_py/{}/msg/_{}.py".format(package_name, snake_name)
            for snake_name in snake_names
        ]
        python_sources = python_py_sources + [
            "_generated/rosidl_generator_py/{}/_{}_s.ep.rosidl_typesupport_c.c".format(package_name, package_name),
            "_generated/rosidl_generator_py/{}/_{}_s.ep.rosidl_typesupport_fastrtps_c.c".format(package_name, package_name),
            "_generated/rosidl_generator_py/{}/_{}_s.ep.rosidl_typesupport_introspection_c.c".format(package_name, package_name),
        ] + [
            "_generated/rosidl_generator_py/{}/msg/_{}_s.c".format(package_name, snake_name)
            for snake_name in snake_names
        ]

    generated = headers + c_generator + c_dispatch + cpp_dispatch + introspection_c + introspection_cpp + fastrtps_c + fastrtps_cpp + python_sources
    interface_args = [
        "{}:{}".format(native.package_name(), msg)
        for msg in msgs
    ]

    native.genrule(
        name = "_" + name + "_rosidl_generate",
        srcs = msgs,
        outs = generated,
        tools = ["//bazel/tools:generate_rosidl.py"],
        cmd = (
            "set -eo pipefail; set +u; " +
            ". /opt/ros/jazzy/setup.bash; " +
            "python3 $(location //bazel/tools:generate_rosidl.py) " +
            "--package {package_name} " +
            "--output-root $(RULEDIR)/_generated " +
            "{python_flag} " +
            "{interfaces}"
        ).format(
            package_name = package_name,
            python_flag = "--python" if with_python else "",
            interfaces = " ".join(interface_args),
        ),
    )

    base_deps = [
        "@ros_jazzy//:rclcpp",
    ] + deps
    base_linkopts = [
        "-lfastcdr",
        "-lfastrtps",
        "-lrosidl_typesupport_introspection_c",
        "-lrosidl_typesupport_introspection_cpp",
        "-lrosidl_typesupport_fastrtps_c",
        "-lrosidl_typesupport_fastrtps_cpp",
    ] + linkopts

    # Static dispatch core: C data/functions + the c/cpp dispatch translation
    # units. Consumers link this directly.
    cc_library(
        name = "_" + name + "_core",
        srcs = c_generator + c_dispatch + cpp_dispatch,
        hdrs = headers,
        includes = _interface_includes(),
        deps = base_deps,
        linkopts = base_linkopts,
        tags = ["manual"],
    )

    # Runtime typesupport libraries, loaded by name through the dispatch map.
    so_targets = {
        _runtime_typesupport_sos(package_name)[0]: c_generator + fastrtps_c,
        _runtime_typesupport_sos(package_name)[1]: fastrtps_cpp,
        _runtime_typesupport_sos(package_name)[2]: c_generator + introspection_c,
        _runtime_typesupport_sos(package_name)[3]: introspection_cpp,
    }
    for so_name, srcs in so_targets.items():
        impl_name = "_" + so_name[:-len(".so")] + "_impl"
        cc_library(
            name = impl_name,
            srcs = srcs,
            hdrs = headers,
            includes = _interface_includes(),
            deps = base_deps,
            linkopts = base_linkopts,
            alwayslink = True,
            tags = ["manual"],
        )
        cc_binary(
            name = so_name,
            deps = [":" + impl_name],
            linkopts = base_linkopts + ["-Wl,-soname," + so_name],
            linkshared = True,
            visibility = ["//visibility:private"],
            tags = ["manual"],
        )

    # Dispatch .so are data only: consumers get dispatch statically via core,
    # external ROS tools dlopen these from the ament overlay.
    dispatch_sos = _dispatch_typesupport_sos(package_name)
    for so_name, srcs in [
        (dispatch_sos[0], c_generator + c_dispatch),
        (dispatch_sos[1], cpp_dispatch),
    ]:
        impl_name = "_" + so_name[:-len(".so")] + "_impl"
        cc_library(
            name = impl_name,
            srcs = srcs,
            hdrs = headers,
            includes = _interface_includes(),
            deps = base_deps,
            linkopts = base_linkopts,
            alwayslink = True,
            tags = ["manual"],
        )
        cc_binary(
            name = so_name,
            deps = [":" + impl_name],
            linkopts = base_linkopts + ["-Wl,-soname," + so_name],
            linkshared = True,
            visibility = ["//visibility:private"],
            tags = ["manual"],
        )

    import_deps = []
    for so_name in _runtime_typesupport_sos(package_name):
        import_name = "_" + so_name[:-len(".so")] + "_import"
        cc_import(
            name = import_name,
            shared_library = ":" + so_name,
        )
        import_deps.append(":" + import_name)

    cc_library(
        name = name + "_cc",
        deps = [":_" + name + "_core"] + import_deps,
        data = _runtime_typesupport_sos(package_name) + dispatch_sos,
        visibility = visibility,
    )

    if with_python:
        py_library(
            name = name + "_py",
            srcs = python_py_sources,
            imports = ["_generated/rosidl_generator_py"],
            deps = ["@ros_jazzy//:rosidl_parser"],
            visibility = visibility,
        )
