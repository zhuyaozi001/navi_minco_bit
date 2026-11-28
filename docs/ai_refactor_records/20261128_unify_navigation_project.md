# 导航主项目与仿真仓库合并记录

## User Intent

将 `navi_minco_bit` 与 `nav-simulation` 合并为一个完整项目，避免主仓库通过 submodule 依赖另一个仓库。

## Scope

- 把 `src/simulation` 改为 `navi_minco_bit` 的普通目录。
- 保留主仓库与仿真仓库双方 Git 历史。
- 固定当前已验证的仿真内容 `f376c7d97a15e4f0065db19bb258ffd4e5e7a8cb`。
- 删除 `.gitmodules`，停止跟踪仿真历史中的 `__pycache__/*.pyc`。
- 保留独立 `nav-simulation` 远端作为历史镜像，不执行远端删除。

## Modifier Changes

- 通过带两个父提交的 merge 合并主仓库 `8aa67119` 与仿真提交 `f376c7d`。
- 使用 `git read-tree --prefix=src/simulation` 将仿真树放入主仓库，文件路径和 ROS 包结构不变。
- 主仓库不再包含 `src/simulation` gitlink，也不再需要 `git clone --recursive`。
- 本机未跟踪的中间地图、缓存和其他工作区文件保持原样；未将其强制纳入项目。
- 根 README 增加单项目结构说明。

## History and Safety Notes

- 初次误取本地仿真 `master` 后，在提交前发现其与当前 `checkpoint/20261128` 不同；未提交该错误内容。
- 最终明确使用当前已验证提交 `f376c7d`，暂存结果没有旧文件删除或错误分支内容。
- 原 submodule `.git` 指针已备份到 `/home/gwood/navigation_versions/20261128_unify_project/`。
- 没有删除独立仿真远端，没有清理用户工作区中的未跟踪文件。

## Verification

待完成合并提交后的构建、合同测试和远端 SHA 核对后补充。

## Final Result

待验证。
