# python_site_packages is a symlink created by jazzy_repo.bzl pointing at the
# system ROS site-packages (<prefix>/lib/python3.12/site-packages).
py_library(
    name = "rosidl_parser",
    data = glob(
        [
            "python_site_packages/rosidl_parser/**",
            "python_site_packages/rosidl_parser*.*",
        ],
        allow_empty = True,
    ),
    imports = ["python_site_packages"],
)

py_library(
    name = "rclpy",
    data = glob(
        [
            "python_site_packages/rclpy/**",
            "python_site_packages/rclpy*.*",
            "python_site_packages/rosidl_runtime_py/**",
            "python_site_packages/rosidl_runtime_py*.*",
        ],
        allow_empty = True,
    ),
    imports = ["python_site_packages"],
    deps = [":rosidl_parser"],
)
