set shell := ["bash", "-cu"]
ros_distro := env_var_or_default("ROS_DISTRO", "jazzy")
ws := justfile_directory()

# 列出所有配方
default:
    @just --list

# 启用仓库内的 Git 规约钩子（克隆后执行一次）
hooks:
    git config core.hooksPath .githooks
    chmod +x .githooks/*

# 构建（Release）；自动补 gz vendor 的 extra_cmake，否则 sim 找不到 gz-sim
build *args:
    bash -c 'export PATH=/usr/bin:$PATH && source /opt/ros/{{ros_distro}}/setup.bash && cd {{ws}} && \
    EXTRA=$(for d in /opt/ros/{{ros_distro}}/opt/gz_*_vendor/extra_cmake; do [ -d "$d" ] && printf ":%s" "$d"; done) && \
    export CMAKE_PREFIX_PATH="${EXTRA#:}:${CMAKE_PREFIX_PATH:-}" && \
    colcon build --base-paths ros/src {{args}} --cmake-args -DCMAKE_BUILD_TYPE=Release'

# 仿真依赖：sim + bringup + nav_web 后端（bringup 不依赖 nav_web，console:=true 需要它）
build-sim:
    just build --packages-up-to sim bringup nav_web

# Bazel 构建（迁移期与 colcon 并存；M6 后成为默认入口）
build-bazel *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && cd {{ws}} && \
    bazel build --config=x86 {{args}}'

# Bazel 单元测试（orion_unit_test 标签）
test-bazel *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && cd {{ws}} && \
    bazel test --config=x86 --config=unit {{args}}'

# 跑单元/集成测试（默认跳过 lint；lint 见 `just test-lint`）
test *args:
    bash -c 'export PATH=/usr/bin:$PATH && source /opt/ros/{{ros_distro}}/setup.bash && cd {{ws}} && source install/setup.bash && \
    rm -rf build/*/test_results && \
    colcon test --event-handlers console_direct+ --ctest-args -LE lint {{args}} && \
    colcon test-result --verbose'

# 只跑 lint（上游 point_lio 等存在历史告警，默认不阻塞 test）
test-lint *args:
    bash -c 'export PATH=/usr/bin:$PATH && source /opt/ros/{{ros_distro}}/setup.bash && cd {{ws}} && source install/setup.bash && \
    colcon test --event-handlers console_direct+ --ctest-args -L lint {{args}}; \
    colcon test-result --verbose'

# 清理构建产物
clean:
    rm -rf {{ws}}/build {{ws}}/install {{ws}}/log

# 录 bag（雷达 + 可选 D435i）
record *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    mkdir -p {{ws}}/bags && cd {{ws}}/bags && \
    ros2 launch bringup record.launch.py {{args}}'

# nav_web 后端（内部 127.0.0.1:18091；demo 客户端：cd clients/web && npm run dev）
backend *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && {{ws}}/install/nav_web/lib/nav_web/nav_web --host 127.0.0.1 --port 18091 {{args}}'

# 性能基准:回放真实 bag(参数转发给 tools/scripts/bench/bench_bag.py,如 just bench-bag bags/xxx rate=1)
bench-bag *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && python3 tools/scripts/bench/bench_bag.py {{args}}'

# 性能基准:Gazebo 无头仿真导航(参数转发给 tools/scripts/bench/bench_sim.py)
bench-sim *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && python3 tools/scripts/bench/bench_sim.py {{args}}'

# 性能基准:多目标逐目标独立会话(reset-per-trial,避免背靠背目标状态问题)
bench-sim-trials *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && python3 tools/scripts/bench/bench_sim_trials.py {{args}}'

# 真机全栈
slam *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && ros2 launch bringup slam.launch.py {{args}}'

alias run := slam

# Gazebo 仿真全栈（sim）
sim *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && ros2 launch bringup slam.launch.py sim:=true use_driver:=false use_sim_time:=true planner:=true robot_control:=true {{args}}'

# 只起 Gazebo 仿真环境（sim 包，不含 SLAM/导航栈）：just sim-only [world_file:=…] [world:=room] [headless:=true]
sim-only *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && ros2 launch sim sim.launch.py {{args}}'

alias gazebo := sim-only

# Gazebo 仿真：雷达前倾 30° 安装（mount_pitch=0.5236 rad）
sim-tilt *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && ros2 launch bringup slam.launch.py sim:=true use_driver:=false use_sim_time:=true planner:=true robot_control:=true mount_pitch:=0.5236 {{args}}'

# 回放最近的 bag：just replay [bag=bags/xxx] [rate=2] [其它 launch 参数...]
replay *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && bag=""; rate="1.0"; extra=(); \
    for a in "$@"; do case "$a" in \
      bag=*) bag="${a#bag=}";; \
      rate=*) rate="${a#rate=}";; \
      *) extra+=("$a");; \
    esac; done; \
    [ -n "$bag" ] || bag=$(ls -dt bags/*/ 2>/dev/null | head -1); \
    [ -n "$bag" ] || { echo "bags/ 下没有 bag；可显式传 bag=bags/xxx" >&2; exit 1; }; \
    case "$rate" in ""|*[!0-9.]*) echo "rate 必须是数字，例如 rate=2 或 1.5（收到 $rate）" >&2; exit 1;; esac; \
    echo "replay $bag rate=$rate ${extra[*]:-}"; \
    ( trap - INT; exec ros2 launch bringup slam.launch.py use_driver:=false use_sim_time:=true ${extra[@]+"${extra[@]}"} ) & \
    LP=$!; trap "kill -INT $LP 2>/dev/null; wait $LP 2>/dev/null" EXIT; \
    sleep 8; \
    if ! kill -0 "$LP" 2>/dev/null; then \
      echo "[replay] slam.launch.py exited before bag playback" >&2; \
      wait "$LP"; exit $?; \
    fi; \
    ros2 bag play "$bag" --clock --rate "$rate"' _ {{args}}

# 璇玑底盘真机导航（profile=实测安装配置 YAML 的完整路径）
astrall *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && ros2 launch bringup astrall_navigation.launch.py {{args}}'

# M20 底盘真机导航（当前导航感知入口仍需外接 MID-360 和实测 profile）
m20 *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && ros2 launch bringup astrall_navigation.launch.py \
    astrall_driver:=false m20_driver:=true {{args}}'

# 仅启动 M20 SDK 速度/状态桥（外部另行启动 m20_sdk_deploy/rl_deploy）
m20-control *args:
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    cd {{ws}} && ros2 launch m20_hardware m20_control.launch.py {{args}}'

# 璇玑底盘联通检查（只读）：板卡网卡地址、机身 ping
astrall-check iface="enp5s0":
    bash -c 'ip -brief addr show {{iface}} || true; \
    echo "--- ping 10.18.10.100 ---"; ping -c 3 -W 1 10.18.10.100 || \
    echo "机身不可达：接网口后给板卡配 10.18.10.200-209/24，如 sudo ip addr add 10.18.10.200/24 dev {{iface}}"'

# 急停 / 复位：just estop [true|false]
estop active="true":
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    ros2 topic pub -r 10 -t 5 /estop std_msgs/msg/Bool "{data: {{active}}}"'

# 申请/交还 SDK 控制权：just astrall-enable [true|false]（先拨遥控器三档开关到 1 释放）
astrall-enable enable="true":
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && source {{ws}}/install/setup.bash && \
    ros2 service call /astrall/enable std_srvs/srv/SetBool "{data: {{enable}}}"'

# 保存 2D 占据图（nav2 map_saver）
save-map out="PCD/backend_occ" topic="/occupancy_map_2d/map":
    bash -c 'source /opt/ros/{{ros_distro}}/setup.bash && p="{{out}}"; p="${p#out=}"; case "$p" in /*) ;; *) p="{{ws}}/$p";; esac; \
    t="{{topic}}"; t="${t#topic=}"; \
    mkdir -p "$(dirname "$p")" && ros2 run nav2_map_server map_saver_cli -t "$t" -f "$p" --ros-args -p save_map_timeout:=10.0'

# 部署/打包入口（M5 前转发到 remote/，M6 后合并为默认流程）
deploy *args:
    just --justfile {{ws}}/remote/justfile --working-directory {{ws}} {{args}}
