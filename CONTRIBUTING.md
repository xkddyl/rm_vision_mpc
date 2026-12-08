# 队员协作

> 内部资料，仅限战队成员和授权维护人员使用。

主仓库为战队私有仓库 `xkddyl/rm_vision_mpc`。上游开源项目只作技术参考，不向上游提交本队改动，也不得把包含内部模型、标定参数和海康 SDK 的源码或发布包公开。

当前文档版本：`v2026.11.30-internal.1`。版本规则和发布范围见 [VERSION.md](VERSION.md)。

```bash
git clone https://github.com/xkddyl/rm_vision_mpc.git
cd rm_vision_mpc
git switch -c fix/你的任务名
```

检测、跟踪、串口接口分别按 `src/rm_auto_aim`、`src/rm_serial_driver` 分工；常用参数在 `src/rm_vision_bringup/config/node_params.yaml`。同步之前先提交或暂存自己的修改，不用整包覆盖别人的文件。

接口修改先运行 `python3 tools/test_world_contract.py`。依赖、ROS构建及世界Pitch契约见 [README](README.md) 和 [接口说明](docs/world_pitch_contract_20261127.md)。完整ROS构建需要Ubuntu/ROS环境，主机测试不替代实车验证。

```bash
git add 你修改的文件
git commit -m "说明改动的具体行为"
git push -u origin HEAD
```

有私有仓库写权限的队员推送自己的分支，再用 Pull Request 汇总。发给队友时优先发送分支、提交或不可变标签链接，不使用未记录版本号的 ZIP。

发布前更新 `CHANGELOG.md`，确认 `VERSION.md`、README、标签、发布包和 `SHA256SUMS` 一致。内部发布流程见 [docs/internal-release.md](docs/internal-release.md)。

当前版本包含世界 Pitch 修复、安全边界加固和 PC 回归；Ubuntu 部署、安装外参、Yaw 原点及实车闭环仍需分别验收。不要把“main 能下载”或“主机测试通过”当作实车验收完成。
