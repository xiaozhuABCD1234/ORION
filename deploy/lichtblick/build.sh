#!/usr/bin/env bash
set -euo pipefail

root_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
deploy_dir="$root_dir/deploy/lichtblick"
version="1.32.1"
tag="orion-lichtblick:${version}-sentry-native"
patch_file="$deploy_dir/lichtblick-sentry-native-panel.patch"
work_dir=$(mktemp -d -- "${TMPDIR:-/tmp}/orion-lichtblick.XXXXXXXX")
work_dir=$(cd "$work_dir" && pwd -P)
trap 'rm -rf -- "$work_dir"' EXIT
source_dir="$work_dir/source"

# Always patch a private checkout. A supplied repository is read-only input,
# including when it has staged edits, untracked files or a linked worktree.
if [[ -n "${LICHTBLICK_SOURCE:-}" ]]; then
  if ! git -C "$LICHTBLICK_SOURCE" rev-parse --verify HEAD >/dev/null 2>&1; then
    echo "LICHTBLICK_SOURCE 必须指向已有 Git 仓库" >&2
    exit 1
  fi
  git clone --no-local --depth=1 --single-branch -- "$LICHTBLICK_SOURCE" "$source_dir"
else
  git clone --branch "v${version}" --single-branch --depth=1 \
    https://github.com/lichtblick-suite/lichtblick.git "$source_dir"
fi

cd "$source_dir"
expected_sha="bd92d4055d6e0715e73ca1e54dc7927ed3666824"
actual_sha=$(git rev-parse HEAD)
if [ "$actual_sha" != "$expected_sha" ]; then
  echo "Lichtblick source is $actual_sha, expected $expected_sha" >&2
  exit 1
fi
git apply --check "$patch_file"
git apply "$patch_file"

codex_node_dir="$HOME/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin"
if [ -d "$codex_node_dir" ]; then
  export PATH="$codex_node_dir:$PATH"
fi
export ELECTRON_SKIP_BINARY_DOWNLOAD=1 PLAYWRIGHT_SKIP_BROWSER_DOWNLOAD=1
export HUSKY=0 YARN_ENABLE_GLOBAL_CACHE=1 YARN_NPM_REGISTRY_SERVER=https://registry.npmjs.org
command -v corepack >/dev/null || {
  echo "需要 Node.js 24+ 和 Corepack" >&2
  exit 1
}
corepack yarn install --immutable
corepack yarn test --runInBand --runTestsByPath \
  packages/suite-base/src/panels/ThreeDeeRender/ThreeDeeRender.test.tsx \
  packages/suite-base/src/panels/ThreeDeeRender/Renderer.test.ts
corepack yarn web:build:prod

context_dir="$work_dir/context"
mkdir "$context_dir"
cp -a web/.webpack/. "$context_dir/"
docker build --file "$deploy_dir/Dockerfile" --tag "$tag" "$context_dir"
echo "Built $tag"
