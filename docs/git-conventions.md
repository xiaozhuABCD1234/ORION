# Git 规约（主仓库 ORION）

本文件描述 ORION 主仓库的分支、提交信息与文件约束。规则同时落在
`.githooks/` 中，由 Git 在本地强制执行；CI 侧可复用同一套规则。

## 1. 仓库边界

| 路径 | 归属 | 说明 |
| --- | --- | --- |
| 根目录 | 本仓库 | README、文档、工作区级配置、脚本 |
| `deploy/` | 本仓库 | 部署层：systemd 单元、运行包装脚本、装机文档 |
| `nav-ws/` | 独立仓库 `A2W-ws` | ROS 2 在线导航内核，规约见 `nav-ws/docs/git-conventions.md` |
| `web/` | 独立仓库 `web-console` | Web 控制台，规约见 `web/` 内的 commitlint/husky 配置 |

主仓库的 `.gitignore` 默认忽略 `nav-ws/` 与 `web/`，避免把嵌套仓库误加为
无 `.gitmodules` 的 gitlink。若后续要锁定子项目版本，改为 submodule：

```bash
# 先删除 .gitignore 中的 /nav-ws/ 与 /web/
git submodule add git@github.com:xiaozhuABCD1234/A2W-ws.git nav-ws
git submodule add git@github.com:xiaozhuABCD1234/web-console.git web
```

业务代码的提交请进入对应子仓库完成，不要在主仓库里提交它们的文件。

## 2. 启用钩子

`core.hooksPath` 是本地配置，不会随 clone 复制，克隆后执行一次：

```bash
git config core.hooksPath .githooks
chmod +x .githooks/*
```

脚本会设置 `core.hooksPath=.githooks` 并补齐可执行权限。

## 3. 分支命名

| 模式 | 用途 |
| --- | --- |
| `main` | 稳定分支，只接受合并 |
| `develop` | 集成分支（可选） |
| `release/<版本>` | 发布准备 |
| `feat/<描述>` | 新功能 |
| `fix/<描述>` | 缺陷修复 |
| `perf/<描述>` | 性能优化 |
| `refactor/<描述>` | 重构 |
| `test/<描述>` | 测试 |
| `docs/<描述>` | 文档 |
| `chore/<描述>` | 杂项 |

描述用小写字母、数字、`.`、`_`、`/`、`-`。`pre-commit` 会拒绝不合规的分支名，
可用 `git branch -m <新名字>` 就地改名。

## 4. 提交信息

```
<type>(<scope>): <subject>

<body>
```

- `type`：`feat` `fix` `perf` `docs` `style` `refactor` `test` `build` `ci` `chore` `revert` `merge`
- `scope`：主仓库固定白名单 `repo` `docs` `hooks` `ci` `deps` `workspace` `nav-ws` `web` `deploy`，可省略
- `subject`：中文简述，不加句号，显示宽度 ≤ 72（中文按 2 列计）
- 标题与正文之间必须空一行；正文单行显示宽度 ≤ 100
- 一个提交包含多类改动时，用 `; ` 连接多段，每段都必须合规：
  `fix(repo): 修正钩子路径; docs: 补充分支说明`
- 破坏性改动在 type/scope 后加 `!`，并在正文说明迁移方式

示例：

```
feat(hooks): 新增分支与提交信息校验

- 分支名白名单
- 多类型提交按 "; " 分段校验
```

`Revert ...`、`Merge ...` 由 Git 生成，自动跳过校验。

## 5. 文件约束

`pre-commit` 对暂存内容检查：

- 禁止提交 `build/`、`dist/`、`node_modules/`、`.nuxt/`、`.output/`、
  `__pycache__/` 等产物路径；
- 单文件 ≤ 5 MB，大文件请用 Git LFS 或加入 `.gitignore`；
- 禁止未解决的冲突标记（`<<<<<<<` / `>>>>>>>`）；
- 禁止无 `.gitmodules` 的子模块 gitlink。

主仓库 `.gitattributes` 统一 `eol=lf`，并把图片、压缩包、bag、PCD 等标记为二进制。

## 6. 绕过与注意事项

- `git commit --no-verify` 可跳过钩子，仅用于本地临时提交，推送前应重新整理。
- 钩子只做格式与边界检查，不替代代码审查、测试和 CI。
- 修改 `.githooks/lib.sh` 后，用 `bash -n .githooks/*` 做语法检查，并至少试跑
  一条合规与一条不合规的提交信息。
