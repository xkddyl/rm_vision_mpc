# 内部发布流程

> 流通范围：战队内部。适用版本：`v2026.11.30-internal.1`。

本项目只允许在战队私有仓库和受控内部存储中发布。包含海康 SDK、内部模型或标定数据的构建包不得上传到公开平台。

## 发布前检查

1. 确认工作树只包含本次计划发布的改动。
2. 确认 [VERSION.md](../VERSION.md)、[CHANGELOG.md](../CHANGELOG.md)、README 和发布包使用同一版本号。
3. 在 Ubuntu 22.04 + ROS 2 Humble 环境完成全量构建。
4. 执行主机回归，并分别记录软硬件验证范围。
5. 确认未提交凭据、日志、`build/`、`install/`、`log/`、`.venv/` 或现场标定私密数据。
6. 确认发布标签对应一个不可变提交。

## 推荐验证命令

```bash
export RM_VISION_WS=/path/to/rm_vision_mpc/rm_vision
cd "$RM_VISION_WS"
source tools/setup_local.sh

colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/yolo26_dnn_detector --output-on-failure \
  -R '^(test_pnp_filter|test_dnn_preprocess|test_image_validation)$'
ctest --test-dir build/armor_tracker --output-on-failure \
  -R '^(test_measurement_noise|test_confidence_ekf|test_tracker_initialization)$'
ctest --test-dir build/io_context --output-on-failure -R '^test_msg_converters$'
ctest --test-dir build/udp_driver --output-on-failure -R '^test_udp_data$'
ctest --test-dir build/rm_serial_driver --output-on-failure \
  -R '^(serial_packet_stream_test|world_trajectory_contract_test)$'
python3 tools/test_world_contract.py
```

主机测试不替代 ROS 节点、相机、串口、电控闭环或实车验证。

## 创建内部版本

版本格式：

```text
vYYYY.MM.DD-internal.N
```

发布负责人确认提交后执行：

```bash
git tag -a v2026.11.30-internal.1 -m "Internal release v2026.11.30-internal.1"
git push origin v2026.11.30-internal.1
```

不得改写已经推送的发布标签。需要修正时递增 `N`，创建新版本。

## 发布包

压缩包名称：

```text
rm_vision_mpc-v2026.11.30-internal.1.zip
```

发布包至少包含：

- 已跟踪源码、配置、模型和文档。
- 对应 Git 提交号。
- 构建与测试结果摘要。
- `SHA256SUMS` 清单。

不包含：

- 本地 `build/`、`install/`、`log/`、`.venv/`。
- 用户凭据、SSH 配置、日志和现场私密数据。
- 未获授权外发的第三方文件。

生成校验文件：

```bash
sha256sum rm_vision_mpc-v2026.11.30-internal.1.zip > SHA256SUMS
```

## 分发

- 只使用战队私有仓库、私有 Release 或受控内部存储。
- 分发时同时提供版本号、提交号、校验文件和验证范围。
- 不得把“构建通过”描述为“实车通过”。
- 对外截图或演示材料必须去除内部参数、模型细节、串口路径和设备标识。

## 回滚

回滚时仍以不可变标签为准，优先部署上一个已验收版本。禁止用未记录版本号的 ZIP 覆盖现场目录，也不要覆盖现场 `build/`、`install/`、`log/` 后再声称已回滚。
