# AGV QR Calib Guard

[English](./README.en.md) | **简体中文**

[![CI](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](#快速上手离线体验)
[![Zero Dependencies](https://img.shields.io/badge/dependencies-stdlib%20only-brightgreen.svg)](#设计特点)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](./LICENSE)

> **面向二维码导航 AGV / AMR 的 AI 辅助自动标定、马尔可夫可靠性门禁与安全脱困工具链（零第三方依赖，纯 Python 标准库）。**

让 AI Agent（如 Claude Code / Gemini / Codex）与现场工程师在**代码级安全护栏**内，自动完成地面二维码角度标定、高速跑测可靠性量化验收、单码污损自诊断与定位丢失自动回码。

---

## 为什么做这个工具？

在二维码导航 AGV 现场调试与高速压测（`1.5 ~ 3.0 m/s`）中，最常见也最耗时的 4 类痛点：

1. **读头装歪 vs 地面码贴歪分不清**：凭感觉改地图角度容易把读头安装偏置“摊”到地面码上，甚至连续同向叠角导致高速横向甩尾；
2. **高速偶发漏读难量化归因**：单靠“跑了几圈没报警”无法评估长期失锁风险，也很难分辨是单张贴纸脏污、相机边缘半截残帧假告警，还是解码时间窗瓶颈；
3. **跑偏失锁后人工推车效率低**：测试场频繁需要遥控回码，且手动挪车数据容易污染标定样本；
4. **想引入 AI Agent 自动闭环调参，但不敢交出 `root` 与控车权**：必须把“严禁改 X/Y 坐标、严禁行驶中重启、防误启多调度、文件 SHA-256 审批绑定”全部锁死在代码里。

---

## 核心架构与工作流

```mermaid
flowchart LR
    A["车端实时日志 / 状态<br/>qr_collector.py + qr_status.py"] --> B["只读诊断与标定<br/>qr_calibrate.py<br/>(angles / lateral / speed-gate / audit)"]
    B --> C{"是否通过安全审计?<br/>防叠角甩尾 / 基线SHA / 禁改XY"}
    C -->|通过| D["受控改图与分段限速<br/>qr_speed_map.py + qr_map_push.py"]
    C -->|拦截| E["输出硬件/贴纸排查建议<br/>(如安装角偏置 / 贴纸断崖)"]
    D --> F["安全重启 & 任务控制<br/>qr_safe_restart.py + qr_task_ctrl.py"]
    G["24h 看门狗<br/>qr_alert_watch.py"] -->|越界/失锁| H["龟速电子围栏自动脱困<br/>qr_safe_recover.py<br/>(15Hz死人开关 + 65mm方螺)"]
    I["AI 低权限安全网关<br/>qr_ai_gate.py + qr_ai_approve.py"] -.->|白名单 / 审批 / 审计| B
    I -.-> D
    I -.-> F
    I -.-> H
```

---

## 核心功能一览

| 模块 | 文件 | 核心能力 |
| --- | --- | --- |
| **去偏置角度求解** | [tools/qr_calibrate.py](./tools/qr_calibrate.py) (`angles`) | 双向直行相邻差分 + `L1-IRLS` 正规方程求解，自动分离“读头安装角全局偏置”与“单码贴歪”；整走廊偏置 `≥0.4°` 自动拒改地图并提示先校读头 |
| **马尔可夫可靠性门禁** | [tools/qr_calibrate.py](./tools/qr_calibrate.py) (`speed-gate`) | 基于码距与 `MaxMarkerDistance` 计算 **1 小时连续漏码丢定位概率（点估计 + 95% Wilson 保守上界）**；自动识别合法绕行切段、过滤单帧滞后回声、分离上下边缘半截残帧、内置**单码贴纸突发污损断崖检测** |
| **硬锁地图审计与推送** | [tools/qr_map_push.py](./tools/qr_map_push.py) | 彻底禁用 Y 坐标修改；拦截 `RefRad` 清零、锯齿 Y、超步长改角、**连续 3 码同向叠角甩尾**；支持基线 SHA-256 锁定与一键回滚 |
| **分段速度图生成** | [tools/qr_speed_map.py](./tools/qr_speed_map.py) | 保留已收敛角度，按 `起点码-终点码=速度` 生成多段限速地图（如主直线 `2.5 m/s` + 宽码距充电段 `1.0 m/s`） |
| **龟速安全自动脱困** | [tools/qr_safe_recover.py](./tools/qr_safe_recover.py) | 逆向优先极坐标平滑逼近 + `65 mm` 视野匹配走廊偏置方螺搜索 + 位姿冻结斜切横扫兜底；15Hz 死人开关心跳 + 动态地图电子围栏 + 脱困样本自动隔离；**内置 2D 差速运动学离线仿真** |
| **24h 告警与假死看门狗** | [tools/qr_alert_watch.py](./tools/qr_alert_watch.py) | 监控定位丢失、横向逼近 FOV 硬边界（`±55 mm`）、定位进程假死；支持 `--status` / `--tail N` 只读不抢锁查看 |
| **受控重启与任务启停** | [tools/qr_safe_restart.py](./tools/qr_safe_restart.py)<br>[tools/qr_task_ctrl.py](./tools/qr_task_ctrl.py) | 仅认实测轮速 `speed_measured == 0`、空订单、最近 3 秒在码；`pause` 自动记录快照，`start` 仅恢复刚暂停任务，杜绝多调度误全启 |
| **读头参数有界探索** | [tools/qr_camera.py](./tools/qr_camera.py) | 亮度/曝光/增益/频闪参数带基线快照、单步窗口与自动回读校验（读码劣化自动回滚） |
| **AI 低权限双模网关** | [tools/qr_ai_gate.py](./tools/qr_ai_gate.py)<br>[tools/qr_ai_approve.py](./tools/qr_ai_approve.py) | **严格生产模式**（命令+文件 SHA-256 绑定人工一次性审批）与 **研发封闭场模式**（免逐条审批、全量落盘审计）一键切换 |

---

## 快速上手（无需硬件，30 秒离线体验）

纯 Python `3.8+` 标准库实现，克隆后即可直接运行全量测试、2D 脱困仿真与端到端离线标定演示：

```bash
# 1. 运行全套 177 项单元测试 + 随机契约不变量属性测试
python3 -m unittest discover -s tests -p "test_*.py"

# 2. 运行内置 2D 差速运动学 + ±55mm FOV 自动脱困仿真（5 组工况）
python3 tools/qr_safe_recover.py --simulate

# 3. 运行一键端到端离线演示（合成歪码角度求解 + 贴纸突发污损断崖检测 + 地图防甩尾审计）
python3 examples/run_offline_demo.py
```

---

## 适配你的 AGV（环境变量配置）

所有车端 HTTP / 调度 / MQTT / 日志路径均通过环境变量可配（默认值见 [tools/agv_common.py](./tools/agv_common.py)）：

| 环境变量 | 作用 | 默认值 |
| --- | --- | --- |
| `AGV_STATUS_URL` | 车端实时状态 HTTP 接口 | `http://127.0.0.1/api/realtime/status` |
| `AGV_FLEET_BASE_URL` | 调度/地图服务端基址 | `http://127.0.0.1:5002` |
| `AGV_CAMERA_RUNTIME_URL` | 读头运行时参数接口 | `http://127.0.0.1/api/camera/runtime` |
| `AGV_MQTT_HOST` / `AGV_MQTT_TOPIC` | 告警推送 MQTT 地址与主题 | `127.0.0.1` / `agv/qr_guard/alert` |
| `AGV_VEHICLE_LOG` / `AGV_BARCODE_LOG` | 车端周期日志与读码日志路径 | `/var/log/agv/...` |
| `AGV_DATA_DIR` / `AGV_TOOLS_DIR` | 样本落盘目录与工具安装目录 | `/var/lib/agv-qr-guard/samples` / `/opt/agv-qr-guard/tools` |

车端 Linux（systemd）一键部署（含严格生产模式 / `--rd-closed` 研发封闭场模式双模切换）详见 [AGENTS.md](./AGENTS.md) 与 [tools/install.sh](./tools/install.sh)。

---

## 安全免责声明

本项目中的自动控车脱困与地图推送模块涉及物理移动机器人控制：
- **生产车间部署请务必使用默认严格模式**，并由现场工程师亲自完成电子围栏、急停看门狗（`--test-watchdog`）与地图基线 SHA-256 核验；
- `--rd-closed`（研发封闭场模式）仅适用于**无人员与障碍物的封闭测试场地**，严禁直接用于生产运行环境。

## License

[MIT License](./LICENSE)
