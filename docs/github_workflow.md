# GitHub 工作流指南

本文档是本项目后续开发、推送、打版本、发布 Release 的统一操作手册。

目标是让你以后只看这份文档，就能独立完成：

- 日常开发
- 提交与推送
- 同步远端最新代码
- 选择版本号
- 打 tag
- 创建 GitHub Release
- 处理常见问题

本文档默认采用当前仓库已经整理好的版本线：

```text
v0.1.0 -> v0.2.0 -> v0.3.0 -> v1.0.0 -> v1.1.0
```

## 1. 基本概念

为了后续操作不混乱，先统一几个概念。

### 1.1 `main` 是什么

`main` 是项目的主开发分支。

它的特点是：

- 会持续更新
- 你平时开发的最新代码通常都在这里
- 不等于“最新正式发布版本”

### 1.2 `tag` 是什么

`tag` 是给某一个具体提交打上的版本标签。

例如：

- `v1.1.0`
- `v1.2.0`
- `v1.2.1`

它的作用是：

- 把某次提交固定成一个可追溯的版本点
- 方便以后回看、回退、复现、比赛留档、答辩留档

### 1.3 `Release` 是什么

`Release` 是 GitHub 基于某个 `tag` 做出来的发布页面。

它可以包含：

- 发布标题
- 发布说明
- 附件资产
- 是否为预发布版
- 是否为最新正式版本

结论：

- `tag` 是 Git 的版本标签
- `Release` 是 GitHub 的发布展示页

### 1.4 为什么 `main` 最新了还要发布版本

因为：

- `main` 代表“当前持续开发状态”
- `Release` 代表“某个稳定时刻的正式快照”

你平时可以一直往 `main` 推代码，但只有当你认为“这个状态值得记成正式版本”时，才需要打 `tag` 并创建 `Release`。

## 2. 推荐工作方式

本项目后续推荐采用最简单、最稳妥的工作方式：

- 平时直接在 `main` 上开发
- 每次完成一个明确功能或修复就提交
- 日常提交只需要推到 `main`
- 只有在准备正式发布时，才打 `tag` 和建 `Release`

这是当前最适合你个人维护该项目的流程。

## 3. 第一次配置

如果你要在一台新机器上开始开发，按下面步骤做。

### 3.1 克隆仓库

```bash
cd /home/bruce/桌面
git clone https://github.com/swkajnBruceee/AutoAim.git AutoAim_work
cd AutoAim_work
```

建议：

- 以后长期开发统一使用这个新克隆出来的目录
- 不要长期在 `/tmp/autoaim-release-history` 里开发
- 不要继续把历史整理前的旧仓库当成正式工作目录

### 3.2 检查版本线

```bash
git log --oneline --decorate --graph --max-count=10
git tag
```

你应该能看到：

- `v0.1.0`
- `v0.2.0`
- `v0.3.0`
- `v1.0.0`
- `v1.1.0`

### 3.3 配置 Git 身份

如果这台机器还没配过 Git 用户信息：

```bash
git config --global user.name "你的 GitHub 用户名"
git config --global user.email "你的 GitHub 邮箱"
```

检查：

```bash
git config --global --get user.name
git config --global --get user.email
```

### 3.4 配置 HTTPS 认证

如果你通过 HTTPS 推送 GitHub，GitHub 密码框里应使用 `Personal Access Token`，不是 GitHub 登录密码。

如果你不想每次都输入：

```bash
git config --global credential.helper store
```

第一次输入后会缓存到本机。

## 4. 日常开发流程

这是以后最常用的流程。

### 4.1 开始开发前先同步远端

```bash
git checkout main
git pull --rebase origin main
```

作用：

- 确保你本地是最新主线
- 避免你在旧代码上继续改

### 4.2 开发和自测

修改代码后，先做你需要的本地验证，例如：

```bash
cmake --build build -j4
./run_sf2.sh configs/test6_engine_headless.yaml
```

根据你的改动内容，自测方式可以不同。

### 4.3 查看改动

```bash
git status
git diff
```

如果你只想看某个文件：

```bash
git diff README.md
git diff src/main.cpp
```

### 4.4 提交改动

```bash
git add -A
git commit -m "feat: improve live startup flow"
```

推荐提交信息前缀：

- `feat:` 新功能
- `fix:` 修复 bug
- `docs:` 文档更新
- `refactor:` 重构
- `chore:` 杂项维护

示例：

```bash
git commit -m "fix: handle Daheng camera reconnect failure"
git commit -m "docs: update release workflow guide"
git commit -m "chore: ignore generated runtime artifacts"
```

### 4.5 推送到 GitHub

```bash
git push origin main
```

到这一步为止，你只是把最新开发代码推到 `main`，还没有“发布新版本”。

## 5. 日常同步流程

如果你在别的机器、别的目录、或 GitHub 网页上改过代码，回到当前机器开发前先同步。

```bash
git checkout main
git pull --rebase origin main
```

如果执行时提示本地有未提交改动：

```bash
git status
```

然后二选一：

### 5.1 方案 A：先提交

```bash
git add -A
git commit -m "wip: save local progress"
git pull --rebase origin main
```

### 5.2 方案 B：先临时存起来

```bash
git stash push -u -m "temp before pull"
git pull --rebase origin main
git stash pop
```

如果没有特别需要，优先采用“先提交”的方式，比长期 `stash` 更清晰。

## 6. 什么时候应该发新版本

只有当你满足下面任意一种情况时，才建议发布版本：

- 有一批新增能力已经稳定
- 有一版比赛、答辩、演示、部署需要留档
- 有一个明确里程碑需要固化
- 你希望别人下载某个正式稳定版本
- 你需要保留可回滚的稳定节点

如果只是普通开发中的中间状态，只推 `main` 就够了，不需要打版本。

## 7. 版本号怎么选

本项目采用 `Semantic Versioning`：

```text
MAJOR.MINOR.PATCH
```

### 7.1 `PATCH`

例如：

- `v1.1.0 -> v1.1.1`
- `v1.1.1 -> v1.1.2`

适用于：

- 修 bug
- 文档修正
- 小幅稳定性优化
- 不改变主要能力和使用方式

### 7.2 `MINOR`

例如：

- `v1.1.0 -> v1.2.0`

适用于：

- 新增明确功能
- 增加新配置、新工具、新模块
- 增强部署能力、联调能力、运行链路

### 7.3 `MAJOR`

例如：

- `v1.2.0 -> v2.0.0`

适用于：

- 发生大范围结构调整
- 旧配置、旧接口、旧流程不再兼容
- 使用方式发生根本变化

### 7.4 快速判断规则

- 只是修修补补：升 `PATCH`
- 新增能力但兼容旧用法：升 `MINOR`
- 老用法会坏：升 `MAJOR`

## 8. 正式发布一个新版本

下面以发布 `v1.2.0` 为例说明完整流程。

### 8.1 确保本地是最新主线

```bash
git checkout main
git pull --rebase origin main
```

### 8.2 完成代码、自测、文档整理

确保：

- 你要发布的代码已经提交到 `main`
- 你已经做过基本验证
- 文档和说明已经同步

建议至少检查：

- [CHANGELOG.md](../CHANGELOG.md)
- [README.md](../README.md)
- [version_history.md](../version_history.md)

### 8.3 更新 `CHANGELOG.md`

在 `CHANGELOG.md` 顶部新增一个新版本条目，例如：

```md
## [v1.2.0]

### Summary

一句话说明这一版的重点。

### Added

- 新增内容 A
- 新增内容 B

### Changed

- 调整内容 A

### Fixed

- 修复内容 A
```

注意：

- 如果只是修复版，可以没有 `Added`
- 如果没有修复项，也可以不写 `Fixed`
- 重点是让以后自己能快速看懂这一版做了什么

### 8.4 提交发布准备改动

```bash
git add CHANGELOG.md README.md version_history.md
git commit -m "chore(release): prepare v1.2.0"
git push origin main
```

如果这次 release 没有改 `README.md` 或 `version_history.md`，也可以只提交 `CHANGELOG.md`。

### 8.5 打 tag

```bash
git tag -a v1.2.0 -m "Release v1.2.0"
git push origin v1.2.0
```

检查：

```bash
git tag
git show v1.2.0 --stat
```

### 8.6 在 GitHub 上创建 Release

进入仓库主页后：

1. 点击右侧 `Releases`
2. 点击 `Draft a new release` 或 `Create a new release`
3. 选择已有 tag：`v1.2.0`
4. 填写标题
5. 填写正文
6. 如果需要，上传附件
7. 如果是正式版，不勾 `pre-release`
8. 如果它应当是当前最新稳定版，勾选 `Set as the latest release`
9. 点击 `Publish release`

### 8.7 Release 标题建议

建议采用：

```text
v1.2.0 - 简短描述
```

例如：

```text
v1.2.0 - Improved Live Runtime
v1.2.1 - Serial Stability Fixes
v2.0.0 - Runtime Architecture Refresh
```

### 8.8 Release 正文建议

直接复用 `CHANGELOG.md` 对应版本的内容即可。

最简单做法：

- 标题照着填
- 正文从 `CHANGELOG.md` 复制

## 9. 预发布版和正式版怎么区分

### 9.1 预发布版

适用于：

- 功能基本完成，但还想继续验证
- 准备让别人试用，但不想标成稳定版
- 你自己也认为这版还不是最终交付状态

GitHub 创建 Release 时：

- 勾选 `Set as a pre-release`

### 9.2 正式版

适用于：

- 这版可以作为长期参考版本
- 你愿意让别人直接下载并使用
- 可以作为比赛、演示、留档的基线

GitHub 创建 Release 时：

- 不勾选 `pre-release`
- 如有需要，勾选 `Set as the latest release`

### 9.3 当前项目建议

- `v0.x`：一般视为预发布阶段
- `v1.x`：视为正式稳定线

## 10. GitHub 页面上怎么发布 Release

下面按网页操作写得更细一点。

### 10.1 新建一个 Release

1. 打开仓库主页
2. 点击右侧 `Releases`
3. 点击 `Create a new release`
4. 在 `Choose a tag` 里选择已有 tag
5. 在 `Release title` 填标题
6. 在正文框填写发布说明
7. 如需上传压缩包，把文件拖进去
8. 按需要勾选：
   - `Set as a pre-release`
   - `Set as the latest release`
9. 点击 `Publish release`

### 10.2 修改已有 Release

1. 打开该 Release 页面
2. 点击 `Edit`
3. 修改标题、正文、附件或勾选项
4. 点击 `Update release`

## 11. 版本发布后的继续开发

发布完 `v1.2.0` 后，不需要切换到别的特殊状态。

你只需要继续正常开发：

```bash
git checkout main
git pull --rebase origin main
# 继续改代码
git add -A
git commit -m "feat: add xxx"
git push origin main
```

此时：

- `main` 会继续前进
- `v1.2.0` 会留在它对应的那次提交上
- 以后如果你再准备发版，就在某个新的稳定提交上打 `v1.2.1` 或 `v1.3.0`

## 12. 热修复流程

如果你已经发布了 `v1.2.0`，后来发现一个小问题，想快速发 `v1.2.1`，按下面做。

### 12.1 修复代码

```bash
git checkout main
git pull --rebase origin main
```

修改代码并验证。

### 12.2 更新 `CHANGELOG.md`

新增：

```md
## [v1.2.1]

### Fixed

- 修复 xxx
```

### 12.3 提交、打 tag、发布

```bash
git add -A
git commit -m "fix: resolve xxx"
git push origin main

git tag -a v1.2.1 -m "Release v1.2.1"
git push origin v1.2.1
```

然后去 GitHub 创建 `v1.2.1` 的 Release。

## 13. 附件资产怎么处理

### 13.1 普通情况下

正常新版本通常不需要手工上传旧 zip。

GitHub 会自动提供：

- Source code (`zip`)
- Source code (`tar.gz`)

### 13.2 什么时候需要手工上传附件

例如：

- 你想上传编译好的程序包
- 你想上传模型文件
- 你想上传历史压缩包
- 你想上传专门给别人使用的部署包

### 13.3 当前项目的特殊情况

历史版本 `v0.1.0 ~ v1.0.0` 对应的是原始历史压缩包，因此这些版本的 Release 页面适合上传对应旧 zip。

后续新版本一般不必沿用这种方式，除非你自己希望保留额外的发布附件。

## 14. 不要再做的事情

以下操作不是后续日常开发流程的一部分。

### 14.1 不要重复重建历史

除非你明确要重做历史整理，否则不要再运行：

```bash
tools/rebuild_release_history.sh
```

这个脚本是为了“补历史版本线”准备的，不是日常发版工具。

### 14.2 不要频繁强推重写历史

除非你非常确定自己在做什么，否则不要日常使用：

```bash
git push --force
git push --force-with-lease
```

正常开发和发布不需要强推。

### 14.3 不要把临时文件和构建产物提交进仓库

例如：

- `build/`
- `build_local/`
- `build_check/`
- `build_verify/`
- `.local_cuda/`
- `.local_tensorrt/`
- `.DS_Store`

提交前先看：

```bash
git status
```

## 15. 常见故障处理

### 15.1 `git push` 提示认证失败

如果是 HTTPS：

- 用户名填 GitHub 用户名
- 密码框里填 `Personal Access Token`

如果你填的是 GitHub 登录密码，会失败。

### 15.2 `git push --force-with-lease` 提示 `stale info`

先同步远端引用：

```bash
git fetch origin main
```

再重试。

### 15.3 `git pull --rebase` 失败

先看状态：

```bash
git status
```

如果有未提交改动：

- 先提交
- 或者先 `git stash`

### 15.4 不小心打错 tag

如果 tag 还没推送：

```bash
git tag -d v1.2.0
```

如果 tag 已经推送到远端：

```bash
git tag -d v1.2.0
git push origin :refs/tags/v1.2.0
```

然后再重新打正确的 tag。

### 15.5 Release 标题或正文写错了

去 GitHub 页面编辑对应 Release 即可，不需要重打 tag。

### 15.6 想知道某个版本对应哪次提交

```bash
git show v1.1.0 --stat
git rev-list -n 1 v1.1.0
```

### 15.7 想比较两个版本之间差了什么

```bash
git diff --stat v1.1.0..v1.2.0
git log --oneline v1.1.0..v1.2.0
```

## 16. 最常用命令速查

### 16.1 日常同步

```bash
git checkout main
git pull --rebase origin main
```

### 16.2 查看状态

```bash
git status
git diff
```

### 16.3 提交并推送

```bash
git add -A
git commit -m "feat: xxx"
git push origin main
```

### 16.4 发布新版本

```bash
git add CHANGELOG.md README.md version_history.md
git commit -m "chore(release): prepare v1.2.0"
git push origin main

git tag -a v1.2.0 -m "Release v1.2.0"
git push origin v1.2.0
```

### 16.5 查看版本差异

```bash
git diff --stat v1.1.0..v1.2.0
git log --oneline --decorate v1.1.0..v1.2.0
```

## 17. 每次发版前的检查清单

发版前建议逐项确认：

- 当前代码已经推到 `main`
- 本地 `git status` 干净，或你知道哪些文件不准备发
- 关键功能已经自测
- `CHANGELOG.md` 已更新
- 版本号已经想清楚是 `PATCH / MINOR / MAJOR`
- 你知道这版是否应标成 `pre-release`
- 你知道这版是否应设置为 `latest release`

## 18. 结论

以后就按这条节奏做：

1. 平时改代码并推送到 `main`
2. 到了稳定时刻，更新 `CHANGELOG.md`
3. 选一个正确版本号
4. 在当前提交上打 tag
5. 去 GitHub 建 Release

只要你坚持这套流程，仓库历史、版本线和发布页面都会长期保持清楚。
