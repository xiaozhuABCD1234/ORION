"""ORION defaults for C++ libraries and tests.

Mirrors the layout heuristics used by the ROS packages so BUILD files stay
short. `orion_cc_library` derives -isystem include roots from `hdrs`:

  hdrs under include/  ->  includes = ["include"]; consumers write
                            #include "<package>/<header>.hpp"
  hdrs at package root ->  virtual include tree; consumers write
                            #include "<subdir>/<header>.hpp"

Everything else (copts, linkopts, deps, visibility, data, ...) is passed
through unchanged.
"""

load("@rules_cc//cc:defs.bzl", "cc_library", "cc_test")

# Tag applied to every unit test so `bazel test --config=unit //...` discovers
# the repo's tests without a hand-maintained target list. Extended tests carry
# both tags; test:unit excludes them.
ORION_UNIT_TEST_TAG = "orion_unit_test"
ORION_EXTENDED_TEST_TAG = "orion_extended_test"

_PTHREAD_LINKOPTS = [
    "-lpthread",
    "-lrt",
]

def orion_cc_library(
        name,
        hdrs = [],
        srcs = [],
        deps = [],
        **kwargs):
    """cc_library that derives its include layout from `hdrs`."""
    if hdrs and "includes" not in kwargs and "strip_include_prefix" not in kwargs:
        if all([h.startswith("include/") for h in hdrs]):
            kwargs["includes"] = ["include"]
        else:
            kwargs["strip_include_prefix"] = "."
    cc_library(
        name = name,
        srcs = srcs,
        hdrs = hdrs,
        deps = deps,
        **kwargs
    )

def orion_cc_test(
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
    """cc_test with gtest/gmock_main and the ORION unit-test tag."""
    srcs = src if type(src) == "list" else [src]
    kwargs = {
        "name": name,
        "srcs": srcs,
        "deps": deps + [
            "@googletest//:gtest",
            "@googletest//:gtest_main",
        ],
        "data": data,
        "copts": copts,
        "linkopts": _PTHREAD_LINKOPTS + linkopts,
        "env": env,
        "linkstatic": True,
        "size": size,
        "tags": tags + [ORION_UNIT_TEST_TAG],
        "target_compatible_with": target_compatible_with,
    }
    if visibility != None:
        kwargs["visibility"] = visibility
    cc_test(**kwargs)

def orion_extended_test(
        name,
        src,
        deps = [],
        data = [],
        copts = [],
        linkopts = [],
        env = {},
        tags = [],
        size = "large",
        target_compatible_with = None,
        visibility = None):
    """Slow/heavy test: only runs under `bazel test --config=extended`."""
    orion_cc_test(
        name = name,
        src = src,
        deps = deps,
        data = data,
        copts = copts,
        linkopts = linkopts,
        env = env,
        tags = tags + [ORION_EXTENDED_TEST_TAG],
        size = size,
        target_compatible_with = target_compatible_with,
        visibility = visibility,
    )
