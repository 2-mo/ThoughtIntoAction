# 远程调用策略（本机作为服务端）

外部程序（另一台机器、脚本、评测任务）只需要给 **任务描述** 和 **时长**；模型地址、RTC
参数和 dry-run 由本机在策略页选定后保存。运行与你手动点「运行策略」完全一致。

## 本机准备（一次性）

策略页 → 选模型卡片 → 「保存当前设置为远程默认」。等价于：

```bash
curl -X PUT http://<本机IP>:8000/api/v1/policy/remote/config \
  -H 'content-type: application/json' \
  -d '{"model_id":"towel_v2_local","rtc":true,"chunk_steps":50,
       "reinfer_remaining":30,"blend":16,"guidance":10,"dry_run":false}'
```

前提：内核已启动、控制权空闲（遥操或手机占用时会返回 409）。

## 对方发起运行

```bash
curl -X POST http://<本机IP>:8000/api/v1/policy/remote \
  -H 'content-type: application/json' \
  -d '{"prompt":"Fold the towel on the table.","seconds":60}'
```

```json
{"state":"running","prompt":"Fold the towel on the table.","seconds":60,
 "model":{"id":"towel_v2_local","name":"叠毛巾 v2 · 本地 5070","url":"ws://127.0.0.1:8008"},
 "operation":{"kind":"policy","state":"running","log":"policy-20261117-160000.log"}}
```

`seconds` 省略时默认 60，范围 1..300；`prompt` 1..500 字符。

## 对方获取执行反馈

```bash
curl http://<本机IP>:8000/api/v1/policy/remote
```

| 字段 | 含义 |
| --- | --- |
| `state` / `running` | `idle` / `running` / `stopped` / `failed`，以及是否在跑 |
| `progress.chunks` | 已执行的块数 |
| `progress.rejected` | 被内核拒绝的动作数（桌面平面、限位等） |
| `progress.last_chunk_latency_ms` | 最近一次推理时延 |
| `events` | 运行日志最近 20 条事件：`connected` / `chunk` / `rejected` |
| `run.directory` | 本次产物目录（`commands.jsonl`、`summary.json`） |
| `run.summary` | 结束后才有：块数、命令数、拒绝数、结束原因 |

### 实时反馈 `kernel`

`kernel` 是内核反馈的实时状态：每次 `GET` 读一次当前值，不是推流；按自己需要的频率
轮询即可，一般 1–10 Hz。

```json
"kernel": {
  "connected": true,
  "pair": false,
  "runtime_id": "robot-59a2f04c155e",
  "phase": "hold",
  "owner": "policy",
  "q":  [-0.006, 0.004, 1.569, -0.005, 1.572, -0.004],
  "dq": [0.0, -0.002, 0.0, 0.0, 0.0, -0.001],
  "gripper_width": 0.061,
  "gripper_widths": null,
  "feedback_age_ms": 11.8
}
```

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `connected` | bool | 内核是否在线；`false` 时只有这一个字段 |
| `pair` | bool | 双臂是两个内核组成的一对时为 `true` |
| `runtime_id` | str | 内核运行 ID，对应 `outputs/runtime/control/<ID>` |
| `phase` | str | 控制阶段：`idle` / `hold` / `teleop` / `grasp` 等，故障时是原因文字 |
| `owner` | str \| null | 当前控制权持有者（`policy`、遥操客户端等） |
| `q` | float[] | 关节角，rad；单臂 6 维，双臂 12 维（先左后右） |
| `dq` | float[] | 关节速度，rad/s；顺序与 `q` 一致 |
| `gripper_width` | float \| null | 单臂夹爪开度，m |
| `gripper_widths` | float[] \| null | 双臂每臂开度，m；单臂为 `null` |
| `feedback_age_ms` | float | 最近一次电机反馈距今的毫秒数；持续增大说明内核卡住或掉线 |

这些是内核的**反馈值**，不是策略下发的命令；要与画面严格对齐需要同一时刻取值，目前
没有逐帧时间戳，轮询间隔就是对齐精度。

轮询示例：

```python
import time, requests

run = requests.post(f"{base}/api/v1/policy/remote",
                    json={"prompt": "Fold the towel on the table.", "seconds": 60}).json()
while True:
    status = requests.get(f"{base}/api/v1/policy/remote").json()
    if not status["running"]:
        print(status["run"].get("summary"))
        break
    time.sleep(1)
```

## 运行中看画面（可选）

推理期间相机服务由策略进程自己拉起（策略客户端用的是同一个共享相机服务），不需要另开
采集页；看到的画面就是策略正在使用的那一帧。

```bash
# 浏览器直接打开，或终端里看
ffplay -f mjpeg -framerate 30 'http://<本机IP>:8000/api/v1/collection/camera-stream/wrist_rgb.mjpeg'
```

脚本里取帧：

```python
import cv2
cap = cv2.VideoCapture("http://<本机IP>:8000/api/v1/collection/camera-stream/exterior_rgb.mjpeg",
                       cv2.CAP_FFMPEG)
ok, frame = cap.read()
```

- `camera_id` 取自 `GET /api/v1/system/status` 的 `cameras`，只请求策略实际使用的那几路。
- 单帧版本：`GET /api/v1/collection/camera-preview/<camera_id>.jpg`，响应头 `X-Frame-Age`
  给出帧龄，适合低频抓图的脚本。
- 流参数固定：最长边 640、JPEG q70、≤30 fps，单路约 6–12 Mbps；只有彩色，没有深度。
- 控制台与相机必须在同一台机器上（预览走本机 unix socket）。
- 鉴权与其余接口一致：控制台以 `--token` 启动时加 `?token=<配对令牌>`，未设则不需要。
- 这两个端点属于采集页的内部端点（`include_in_schema=False`），路径可能随版本调整；长期
  依赖前以本机实际版本为准。

当前这台的三个相机（参数来自 总览 → 接入配置，换机器或改接入后以 `/api/v1/system/status`
返回的 `cameras` 为准）：

| camera_id | 标注 | 安装/绑定 | 型号 | 序列号 | 采集 | 推流 |
| --- | --- | --- | --- | --- | --- | --- |
| `exterior_rgb` | 左腕相机（外部视角） | 固定 | D435 | 335522070264 | 640×480 @30 | 640×480 q70 ≤30 fps |
| `wrist_rgb` | 腕部相机 | 左腕 arm1 | D435 | 342522073342 | 640×480 @30 | 640×480 q70 ≤30 fps |
| `wrist_second_rgb` | 右腕相机 | 右腕 arm2 | D435 | 344322073237 | 640×480 @30 | 640×480 q70 ≤30 fps |

## 提前结束

```bash
curl -X POST http://<本机IP>:8000/api/v1/policy/remote/stop
```

## 错误码

| 码 | 原因 |
| --- | --- |
| 400 | `prompt`/`seconds` 不合法，或本机还没选定远程模型 |
| 409 | 内核控制权被遥操/手机占用，或已有策略在运行 |
| 503 | 读不到内核状态 |

控制台以 `--token` 启动时，所有请求加 `?token=<配对令牌>`。
