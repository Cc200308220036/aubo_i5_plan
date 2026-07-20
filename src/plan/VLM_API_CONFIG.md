# VLM API 配置与模型切换指南

> **创建时间**：2026-06-30
> **关联文档**：[VLM_AUBO.md](file:///home/cyw/aubo_ros2_ws/src/plan/VLM_AUBO.md)（总体方案）、[VLM_1.md](file:///home/cyw/aubo_ros2_ws/src/plan/VLM_1.md)（阶段三前三步）
> **适用范围**：Step 4 VLM 码放规划节点的 API KEY 配置、模型切换、故障排查

---

## 一、API KEY 配置方式（3 种，任选其一）

### 方式 1：直接写入代码（推荐，最方便切换）

**文件**：[vlm_client.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py#L40)

```python
# ★★★ API KEY 配置入口 ★★★
# 直接在此处写入 API KEY 即可，无需 export 环境变量。
# 留空则回退到环境变量 OPENAI_API_KEY / ZHIPU_API_KEY。
# 优先级：显式参数 api_key > 环境变量 > DEFAULT_API_KEY
DEFAULT_API_KEY = 'c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM'
```

**当前已写入的 KEY**：`c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM`（智谱 GLM key）

**切换 API KEY**：直接修改上述行的字符串值即可，无需重启系统，重新编译后生效。

### 方式 2：环境变量（适合 CI/CD 或临时测试）

```bash
# 当前 shell 临时配置
export OPENAI_API_KEY="c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM"
export OPENAI_API_BASE="https://open.bigmodel.cn/api/paas/v4"

# 永久配置（写入 ~/.bashrc）
echo 'export OPENAI_API_KEY="你的智谱key"' >> ~/.bashrc
source ~/.bashrc
```

### 方式 3：launch 参数（适合单次启动覆盖）

```bash
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    vlm_api_key:="c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM" \
    vlm_api_base:="https://open.bigmodel.cn/api/paas/v4"
```

### 优先级（高 → 低）

```
1. launch 参数 vlm_api_key / ros2 run -p api_key
2. 环境变量 OPENAI_API_KEY / ZHIPU_API_KEY
3. 代码常量 DEFAULT_API_KEY（vlm_client.py 第 40 行）
```

---

## 二、模型切换方法

### 2.1 修改默认模型（代码级）

**文件**：[vlm_client.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py#L43)

```python
DEFAULT_MODEL = 'glm-4.6v'  # 当前默认值
```

### 2.2 launch 参数切换模型（推荐，无需改代码）

```bash
# 使用 glm-4.6v（完整版，思考模型，63s 响应）
ros2 launch aubo_palletizing vision_palletizing.launch.py vlm_model:="glm-4.6v"

# 使用 glm-4.6v-flash（快速版，易限流）
ros2 launch aubo_palletizing vision_palletizing.launch.py vlm_model:="glm-4.6v-flash"

# 禁用 VLM，仅用 fallback 几何计划（调试用）
ros2 launch aubo_palletizing vision_palletizing.launch.py vlm_use:=false
```

### 2.3 ros2 run 单独启动节点时切换模型

```bash
ros2 run aubo_palletizing vlm_planner_node --ros-args \
    -p model:="glm-4.6v" \
    -p api_key:="c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM" \
    -p use_vlm:=true
```

---

## 三、支持的 VLM 模型对比

### 3.1 智谱 GLM 系列（当前默认）

| 模型名 | 类型 | 响应时间 | 限流情况 | JSON 输出 | 推荐场景 |
|--------|------|---------|---------|----------|---------|
| `glm-4.6v` | 思考模型 | ~63s | 无限流 | ⚠️ 需优化 prompt | 高质量规划 |
| `glm-4.6v-flash` | 快速版 | ~1s | 易限流 | 未验证 | 快速测试 |
| `glm-4v-plus` | 视觉版 | ~10s | 未知 | 未验证 | 备选 |
| `glm-4v-flash` | 视觉版 | ~3s | 未知 | 未验证 | 备选 |

**切换 API base**：智谱统一使用 `https://open.bigmodel.cn/api/paas/v4`

### 3.2 OpenAI GPT 系列（需更换 API base + key）

```bash
# 切换到 GPT-4o
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    vlm_model:="gpt-4o" \
    vlm_api_key:="sk-你的OpenAI key" \
    vlm_api_base:="https://api.openai.com/v1"
```

| 模型名 | API base | 响应时间 | JSON 输出 | 备注 |
|--------|---------|---------|----------|------|
| `gpt-4o` | `https://api.openai.com/v1` | ~10s | ✅ 优秀 | 需 OpenAI key |
| `gpt-4o-mini` | `https://api.openai.com/v1` | ~3s | ✅ 良好 | 便宜 |

### 3.3 阿里通义千问 Qwen-VL 系列（需更换 API base + key）

```bash
# 切换到 Qwen-VL-Max
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    vlm_model:="qwen-vl-max" \
    vlm_api_key:="sk-你的DashScope key" \
    vlm_api_base:="https://dashscope.aliyuncs.com/compatible-mode/v1"
```

| 模型名 | API base | 响应时间 | 备注 |
|--------|---------|---------|------|
| `qwen-vl-max` | `https://dashscope.aliyuncs.com/compatible-mode/v1` | ~8s | 阿里最强 VLM |
| `qwen-vl-plus` | 同上 | ~4s | 性价比高 |

### 3.4 本地模型（Ollama，免费但需 GPU）

```bash
# 启动本地 Ollama 服务
ollama serve  # 默认端口 11434

# 使用本地模型
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    vlm_model:="llava:13b" \
    vlm_api_key:="ollama" \
    vlm_api_base:="http://localhost:11434/v1"
```

---

## 四、当前配置状态（2026-06-30 实测）

### 4.1 已配置

| 配置项 | 值 | 位置 |
|--------|---|------|
| API KEY | `c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM` | vlm_client.py:40 |
| API base | `https://open.bigmodel.cn/api/paas/v4` | vlm_client.py:42 |
| 默认模型 | `glm-4.6v` | vlm_client.py:43 |

### 4.2 实测结果

| 模型 | API 调用 | 响应时间 | 结果 | 问题 |
|------|---------|---------|------|------|
| `glm-4.6v-flash` | ✅ 成功 | 1s | ❌ 限流 | `该模型当前访问量过大` |
| `glm-4.6v` | ✅ 成功 | 63s | ⚠️ JSON 解析失败 | 返回 reasoning_content（推理过程），未输出 JSON |

### 4.3 关键发现

1. **API KEY 有效** ✅：两个模型都能成功调用智谱 API
2. **VLM 调用链路通畅** ✅：vlm_planner_node → vlm_client → 智谱 API → 解析响应
3. **fallback 机制可靠** ✅：VLM 失败后自动回退到几何计划，中心偏移仅 7.7mm
4. **glm-4.6v 思考模型问题** ⚠️：
   - 该模型会先输出长篇推理过程（reasoning_content）
   - 推理过程消耗了 max_tokens (4096)，导致最终 JSON 未生成
   - 日志显示 VLM 正确分析了面积排序，但被截断

---

## 五、后续实验步骤

### 实验 1：验证 API KEY 配置（已完成 ✅）

```bash
# 启动节点，观察日志是否显示脱敏 KEY
ros2 run aubo_palletizing vlm_planner_node --ros-args -p use_vlm:=true
# 预期日志：api_key=c8472845***DHmM
```

### 实验 2：优化 glm-4.6v 的 JSON 输出（待进行）

**问题**：glm-4.6v 返回 reasoning_content 而非 JSON

**解决方案 A：增加 max_tokens**

```bash
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    vlm_model:="glm-4.6v" \
    # 需修改 launch 文件中 max_tokens: 8192 或 16384
```

**解决方案 B：优化 prompt**（推荐）

在 [vlm_client.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py) 的 `_build_prompt` 中强化 JSON 输出约束：

```python
# 在 prompt 末尾追加：
# 重要：不要输出推理过程，直接输出 JSON 代码块。
# 如果需要思考，请在 JSON 的 strategy 字段中简要说明。
```

**解决方案 C：切换到非思考模型**

```bash
# 使用 glm-4v-plus（非思考模型，直接输出 JSON）
ros2 launch aubo_palletizing vision_palletizing.launch.py vlm_model:="glm-4v-plus"
```

### 实验 3：完整系统集成测试（Step 6，待实施）

```bash
# 1. 启动完整系统
ros2 launch aubo_palletizing vision_palletizing.launch.py multi_sku:=true

# 2. 观察话题
ros2 topic echo /palletizing/pallet_plan --once

# 3. 验证 plan 来源
# source="vlm" 表示 VLM 成功
# source="fallback" 表示 VLM 失败，几何兜底
```

### 实验 4：切换其他 VLM 模型测试（可选）

```bash
# GPT-4o（需 OpenAI key）
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    vlm_model:="gpt-4o" \
    vlm_api_key:="sk-你的OpenAI key" \
    vlm_api_base:="https://api.openai.com/v1"

# Qwen-VL-Max（需阿里 key）
ros2 launch aubo_palletizing vision_palletizing.launch.py \
    vlm_model:="qwen-vl-max" \
    vlm_api_key:="sk-你的DashScope key" \
    vlm_api_base:="https://dashscope.aliyuncs.com/compatible-mode/v1"
```

---

## 六、故障排查

### 6.1 启动时 WARN：未配置 API KEY

**日志**：
```
[WARN] 未配置 API KEY（vlm_client.py DEFAULT_API_KEY 为空，且环境变量...）
```

**解决**：检查 [vlm_client.py:40](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py#L40) 的 `DEFAULT_API_KEY` 是否非空

### 6.2 VLM 调用失败：限流

**日志**：
```
[ERROR] VLM 调用失败: VLM API error: 该模型当前访问量过大，请您稍后再试
```

**解决**：
1. 等待几分钟后重试
2. 切换到其他模型：`vlm_model:="glm-4.6v"`
3. 检查智谱控制台的配额：https://open.bigmodel.cn/console/overview

### 6.3 VLM 调用失败：JSON 解析失败

**日志**：
```
[ERROR] VLM 调用失败: VLM 响应无法解析为 JSON。原始响应前 500 字符: '用户现在需要解决的是...'
```

**原因**：VLM 返回了推理过程（reasoning_content）而非 JSON

**解决**：
1. 优化 prompt（强化 JSON 输出约束）
2. 增加 max_tokens（launch 文件中 `max_tokens: 8192`）
3. 切换到非思考模型

### 6.4 VLM 响应超时

**日志**：
```
[ERROR] VLM 调用失败: HTTPSConnectionPool... Read timed out
```

**解决**：
1. 增加 timeout：launch 文件中 `timeout: 180`
2. 检查网络连接
3. 检查 API base URL 是否正确

### 6.5 验证 API KEY 是否有效

```bash
# 直接用 curl 测试
curl -X POST https://open.bigmodel.cn/api/paas/v4/chat/completions \
    -H "Authorization: Bearer c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM" \
    -H "Content-Type: application/json" \
    -d '{
        "model": "glm-4.6v",
        "messages": [{"role": "user", "content": "hello"}],
        "max_tokens": 100
    }'
# 预期：返回 200 + JSON 响应
```

---

## 七、代码修改记录

本次为支持代码内 API KEY 配置，修改了以下文件：

### 7.1 [vlm_client.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_client.py)

- 新增 `DEFAULT_API_KEY` 常量（第 40 行）
- 修改 `_get_api_key()` 支持三级优先级（显式参数 > 环境变量 > 代码常量）
- 修改 `DEFAULT_MODEL` 从 `glm-4.6v-flash` 改为 `glm-4.6v`（避免限流）

### 7.2 [vlm_planner_node.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/aubo_palletizing/vlm_planner_node.py)

- 新增 ROS2 参数 `api_key` / `api_base`（第 62-63 行）
- 新增 `_mask_key()` 方法，日志中脱敏显示 API KEY（前 8 位 + *** + 后 4 位）
- 新增 `_resolve_api_key()` 方法，解析最终使用的 API KEY
- VLM 客户端初始化时显示脱敏 KEY，便于调试

### 7.3 [vision_palletizing.launch.py](file:///home/cyw/aubo_ros2_ws/src/aubo_palletizing/launch/vision_palletizing.launch.py)

- 新增 4 个 LaunchArgument：`vlm_model` / `vlm_use` / `vlm_api_key` / `vlm_api_base`
- vlm_planner_node 参数改为从 LaunchConfiguration 读取
- 支持命令行 `ros2 launch ... vlm_model:=xxx vlm_api_key:=xxx`

---

## 八、关于 GLM-4.6M 模型说明

用户提到使用 "GLM-4.6M" 模型，经实测核实：

```bash
$ curl -X POST https://open.bigmodel.cn/api/paas/v4/chat/completions \
    -H "Authorization: Bearer c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM" \
    -H "Content-Type: application/json" \
    -d '{"model": "glm-4.6m", "messages": [{"role": "user", "content": "hi"}], "max_tokens": 10}'
{"error":{"code":"1211","message":"模型不存在，请检查模型代码。"}}
```

**确认**：智谱不存在 `glm-4.6m` 模型。"GLM-4.6M" 是 "GLM-4.6V" 的笔误（V = Vision，视觉模型）。

智谱官方可用的视觉模型：
- **GLM-4.6V**：视觉理解模型，思考模型，响应慢（~63s）但质量高
- **GLM-4.6V-Flash**：GLM-4.6V 快速版，易限流
- **GLM-4V-Plus**：视觉理解模型，非思考模型
- **GLM-4V-Flash**：视觉理解模型，快速版

**当前配置**：已使用 `glm-4.6v` 模型（最接近用户意图的视觉模型），API KEY 已验证有效。
