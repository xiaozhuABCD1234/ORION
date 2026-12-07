#!/usr/bin/env bash
# 规约层共享规则库（主仓库 ORION）
# 修改规则后请在两个草稿提交上试跑: bash -n .githooks/*.sh && .githooks/commit-msg <file>

ALLOWED_TYPES=(feat fix perf docs style refactor test build ci chore revert merge)

# 主仓库只收顶层文件与文档，scope 用固定白名单；
# 核心代码在 ros/、modules/、platform/；demo 客户端在 clients/web/（独立仓库）。
SCOPE_WHITELIST=(repo docs hooks ci deps workspace ros modules platform remote clients web deploy)

SUBJECT_MAX_LEN=72
NO_TRAILING_PERIOD=1
BODY_LINE_MAX_LEN=100

BRANCH_PATTERNS=(
  'main'
  'develop'
  'release/[a-z0-9._-]+'
  '(feat|fix|perf|refactor|test|docs|chore)/[a-z0-9._/-]+'
)

# 产物、依赖、编辑器缓存一律不入库
FORBIDDEN_PATHS=(
  '(^|/)build/'
  '(^|/)dist/'
  '(^|/)node_modules/'
  '(^|/)\.nuxt/'
  '(^|/)\.output/'
  '(^|/)__pycache__/'
  '\.(vc\.db|db-wal|db-shm)$'
)
MAX_FILE_SIZE=$((5 * 1024 * 1024))
CHECK_CONFLICT_MARKERS=1

warn() { echo >&2 "⚠ $*"; }
err()  { echo >&2 "✘ $*"; }
hint() { echo >&2 "  $*"; }

# 按终端显示宽度计（中文占 2 列）
str_width() {
  python3 -c 'import sys;print(sum(2 if ord(c)>0x2E80 else 1 for c in sys.argv[1]))' "$1"
}

in_array() {
  local v="$1"; shift
  local x
  for x in "$@"; do [ "$x" = "$v" ] && return 0; done
  return 1
}

# 取出 subject 中的 scope（可能为空）
subject_scope() {
  echo "$1" | sed -nE 's/^[a-z]+\(([a-zA-Z0-9_/-]+)\)!?: .*/\1/p'
}

check_subject() {
  local s="$1"

  if ! echo "$s" | grep -Eq '^(feat|fix|perf|docs|style|refactor|test|build|ci|chore|revert|merge)(\([a-zA-Z0-9_/-]+\))?!?: .'; then
    err "不符合 <type>(<scope>): <subject> 格式: $s"
    hint "type: ${ALLOWED_TYPES[*]}"
    hint "示例: docs(repo): 补充 Git 规约与钩子启用方式"
    return 1
  fi

  if [ "$NO_TRAILING_PERIOD" = 1 ] && echo "$s" | grep -Eq '[。.]$'; then
    err "subject 结尾不要加句号: $s"
    return 1
  fi

  local w
  w="$(str_width "$s")"
  if [ "$w" -gt "$SUBJECT_MAX_LEN" ]; then
    err "subject 过长(${w} > ${SUBJECT_MAX_LEN} 显示宽度): $s"
    return 1
  fi

  if [ "${#SCOPE_WHITELIST[@]}" -gt 0 ]; then
    local scope top
    scope="$(subject_scope "$s")"
    if [ -n "$scope" ]; then
      top="${scope%%/*}"
      if ! in_array "$top" "${SCOPE_WHITELIST[@]}"; then
        err "scope '$scope' 不在允许列表: ${SCOPE_WHITELIST[*]}"
        return 1
      fi
    fi
  fi

  return 0
}
