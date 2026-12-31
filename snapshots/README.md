# 定位源码快照

`neu_zloc_ws_source/src/frontend` 已在原始快照的基础上做在线计算优化，原始版本可从本仓库提交 `a75cb1b` 取回。主工作区仍会跳过这个快照。要试用优化，请按下文独立编译整个定位工作区，保留 `config` 和 `cmake` 的相对路径。线程设置见 [ZLIO 参数文档](neu_zloc_ws_source/src/frontend/docs/parameters.md)。

`neu_zloc_ws_source/` 是 2026-12-11 实验使用的 `/home/gwood/bit_ws_mnt/neu_zloc_ws/source` 源码快照，包含定位前端、后端及其原有许可证。该目录的 `COLCON_IGNORE` 防止主仓库编译时重复发现 ROS 包；需要独立构建时，复制至独立工作区并删除该标记。实验还依赖外部生成的地图、配置和本机仿真工作区，单靠该快照不能复现实验。

`benchmark_runtime/` 保存最近 0.40 米俯瞰实验所用的外部脚本、配置以及地图索引文件，并含七区域示例路线。209 个关键帧点云未上传，因此此处的地图资料不完整。文件保留原始路径引用，环境相关路径和构建产物需要在目标机器上重新适配；这份快照是留存，不是可直接执行的安装包。
