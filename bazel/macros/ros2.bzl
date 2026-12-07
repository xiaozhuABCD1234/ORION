"""Macros for ROS 2 C++ nodes, shared libraries and Python nodes.

Every executable is wrapped by bazel/macros/ros2_wrapper.bzl for `bazel run`
and tests. Deployment rules use the raw `<name>_bin` alias (no runfiles
dependency), matching docs/bazel-refactor-plan.md §7.
"""

load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_library")
load("@rules_python//python:py_binary.bzl", "py_binary")
load("//bazel/macros:cc.bzl", "orion_cc_test")
load("//bazel/macros:ros2_wrapper.bzl", "ros2_wrapped_binary")

# Runtime library search path for cc_test targets that link rclcpp. A rule-level
# `env` replaces the LD_LIBRARY_PATH from .bazelrc instead of extending it, so
# tests that need extra directories must prepend them to this value.
ROS2_TEST_LD_LIBRARY_PATH = ":".join([
    "/opt/ros/jazzy/lib",
    "/usr/lib",
    "/usr/local/lib",
])

def ros2_cc_binary(
        name,
        srcs,
        hdrs = [],
        deps = [],
        data = [],
        copts = [],
        linkopts = [],
        strip_include_prefix = "include",
        target_compatible_with = None,
        visibility = None,
        ros_deps = ["@ros_jazzy//:rclcpp"]):
    """Define a ROS 2 C++ node executable.

    Creates:
      _<name>_lib   cc_library with the node sources (linkable by tests)
      _<name>_cc    raw cc_binary (used by deployment packaging)
      <name>        runfiles-aware /bin/sh launcher for `bazel run`
      <name>_bin    alias to the raw ELF for release rules
    """
    header_deps = []
    if hdrs:
        cc_library(
            name = "_" + name + "_headers",
            hdrs = hdrs,
            includes = [strip_include_prefix],
            deps = deps,
        )
        header_deps = [":_" + name + "_headers"]
    cc_library(
        name = "_" + name + "_lib",
        srcs = srcs,
        deps = header_deps + deps + ros_deps,
        copts = copts,
        linkopts = linkopts,
        visibility = ["//visibility:private"],
    )
    inner_name = "_" + name + "_cc"
    cc_binary_kwargs = {
        "name": inner_name,
        "deps": [":_" + name + "_lib"],
        "data": data,
        "visibility": ["//visibility:private"],
    }
    if target_compatible_with != None:
        cc_binary_kwargs["target_compatible_with"] = target_compatible_with
    cc_binary(**cc_binary_kwargs)
    native.alias(
        name = name + "_bin",
        actual = ":" + inner_name,
    )
    wrapper_kwargs = {
        "name": name,
        "binary": ":" + inner_name,
        "visibility": visibility,
    }
    if target_compatible_with != None:
        wrapper_kwargs["target_compatible_with"] = target_compatible_with
    ros2_wrapped_binary(**wrapper_kwargs)

def ros2_shared_library(
        name,
        srcs,
        hdrs = [],
        deps = [],
        data = [],
        copts = [],
        linkopts = [],
        soname = None,
        strip_include_prefix = "include",
        target_compatible_with = None,
        visibility = None,
        ros_deps = ["@ros_jazzy//:rclcpp"]):
    """Plugin .so (pluginlib/nav2 layers) with a stable SONAME."""
    header_deps = []
    if hdrs:
        cc_library(
            name = "_" + name + "_headers",
            hdrs = hdrs,
            includes = [strip_include_prefix],
            deps = deps,
        )
        header_deps = [":_" + name + "_headers"]
    cc_binary_kwargs = {
        "name": name,
        "srcs": srcs,
        "deps": header_deps + deps + ros_deps,
        "data": data,
        "copts": copts,
        "linkopts": linkopts + ["-Wl,-soname," + (soname or ("lib%s.so" % name))],
        "linkshared": True,
        "visibility": visibility or ["//visibility:public"],
    }
    if target_compatible_with != None:
        cc_binary_kwargs["target_compatible_with"] = target_compatible_with
    cc_binary(**cc_binary_kwargs)

def ros2_cc_test(
        name,
        src,
        deps = [],
        data = [],
        copts = [],
        linkopts = [],
        env = {},
        tags = [],
        size = "small",
        target_compatible_with = None,
        visibility = None):
    """gtest target that links rclcpp and gets the Jazzy runtime environment."""

    # Bazel's test sandbox does not always export HOME; rcutils needs it to
    # expand ~/.ros and to create the spdlog directory.
    test_env = {
        "HOME": "/tmp",
        "ROS_HOME": "/tmp/orion_ros_test_home",
        "LD_LIBRARY_PATH": ROS2_TEST_LD_LIBRARY_PATH,
    }
    test_env.update(env)
    orion_cc_test(
        name = name,
        src = src,
        deps = deps + ["@ros_jazzy//:rclcpp"],
        data = data,
        copts = copts,
        linkopts = linkopts,
        env = test_env,
        tags = tags,
        size = size,
        target_compatible_with = target_compatible_with,
        visibility = visibility,
    )

def ros2_python_node(
        name,
        srcs,
        main,
        deps = [],
        data = [],
        args = [],
        visibility = None):
    """ROS 2 Python node executed by the system Python 3.12 runtime.

    rules_python supplies the launcher, but the ROS site-packages are injected
    at run time by the wrapper, so rclpy/rosidl keep using the system ABI.
    """
    binary_name = "_" + name + "_py"
    py_binary(
        name = binary_name,
        srcs = srcs,
        main = main,
        deps = deps,
        data = data,
        visibility = ["//visibility:private"],
    )
    ros2_wrapped_binary(
        name = name,
        binary = ":" + binary_name,
        include_python_env = True,
        args = args,
        visibility = visibility,
    )
