"""
VLM 客户端：码垛规划

移植自 OWG-main/owg/gpt_utils.py，适配智谱 GLM-4.6V API。

核心功能：
1. encode_image: 把 BGR / RGB ndarray 或 PIL.Image 编码为 base64 JPEG
2. request_vlm: 发送 system + user (text+image) 多模态请求
3. parse_response_json: 解析 VLM 响应中的 JSON（三级 fallback，移植自
   owg/visual_prompt.py 的 VisualPrompter.parse_response_json）

GLM-4.6V 思考模型兼容：当 message.content 为空时自动 fallback 到
reasoning_content（OWG 已实现的策略）。

环境变量：
  OPENAI_API_KEY  (兼容 OWG 命名) — 智谱 API key，形如 "xxx.xxx"
  OPENAI_API_BASE — 默认 https://open.bigmodel.cn/api/paas/v4
"""
from __future__ import annotations

import base64
import json
import math
import os
import random
import re
import time
from io import BytesIO
from typing import Any, Dict, List, Optional, Union

import numpy as np
import requests
from PIL import Image


# ---------------------------------------------------------------------------
# 默认配置（可被环境变量 / 显式参数覆盖）
# ---------------------------------------------------------------------------
# ★★★ API KEY 配置入口 ★★★
# 直接在此处写入 API KEY 即可，无需 export 环境变量。
# 留空则回退到环境变量 OPENAI_API_KEY / ZHIPU_API_KEY。
# 优先级：显式参数 api_key > 环境变量 > DEFAULT_API_KEY
DEFAULT_API_KEY = 'c8472845e37e428bbf8b2ab4a01c1891.Y4RmKBVuih1YDHmM'

DEFAULT_API_BASE = 'https://open.bigmodel.cn/api/paas/v4'
DEFAULT_MODEL = 'glm-4.6v'
DEFAULT_TIMEOUT = 60  # seconds


def _get_api_key() -> str:
    """获取 API key

    优先级：
      1. 环境变量 OPENAI_API_KEY / ZHIPU_API_KEY（兼容 OWG 命名）
      2. 代码常量 DEFAULT_API_KEY（直接写入，方便切换）
    """
    key = (os.environ.get('OPENAI_API_KEY', '') or
           os.environ.get('ZHIPU_API_KEY', '') or
           DEFAULT_API_KEY)
    if not key:
        raise RuntimeError(
            '未配置 API key。请任选一种方式：\n'
            '  1) 在 vlm_client.py 顶部 DEFAULT_API_KEY 写入 key\n'
            '  2) export OPENAI_API_KEY="your_key"')
    return key


def _normalize_api_url(base: str) -> str:
    """Accept either an API root or the complete chat-completions URL."""
    base = str(base).strip()
    # OWG 写法：base + '/chat/completions'
    if not base.endswith('/chat/completions'):
        base = base.rstrip('/') + '/chat/completions'
    return base


def _get_api_base() -> str:
    base = (os.environ.get('OPENAI_API_BASE', '') or
            DEFAULT_API_BASE)
    return _normalize_api_url(base)


# ---------------------------------------------------------------------------
# 图像编码
# ---------------------------------------------------------------------------
def encode_image_to_base64(image: Union[np.ndarray, Image.Image, str]) -> str:
    """编码图像为 base64 JPEG 字符串

    Args:
        image: BGR/RGB ndarray / PIL.Image / 文件路径

    Returns:
        base64 字符串
    """
    if isinstance(image, str):
        with open(image, 'rb') as f:
            return base64.b64encode(f.read()).decode('utf-8')

    if isinstance(image, Image.Image):
        pil = image
    elif isinstance(image, np.ndarray):
        # OWG 用 PIL.fromarray，假设 RGB；若调用方传 BGR，需要先转换
        if image.ndim != 3 or image.shape[2] not in (3, 4):
            raise ValueError(f'Unsupported image shape: {image.shape}')
        if image.shape[2] == 4:
            image = image[:, :, :3]
        # 假设输入是 RGB（ROS cv_bridge 默认 bgr8，调用方需先 BGR→RGB）
        pil = Image.fromarray(image.astype(np.uint8))
    else:
        raise TypeError(f'Unsupported image type: {type(image)}')

    buf = BytesIO()
    pil.save(buf, format='JPEG', quality=90)
    return base64.b64encode(buf.getvalue()).decode('utf-8')


# ---------------------------------------------------------------------------
# 请求构造
# ---------------------------------------------------------------------------
def _build_user_prompt(
    images: List[Any],
    text: Optional[str],
) -> Dict[str, Any]:
    """构造 user message（支持多图 + 文本）"""
    content: List[Dict[str, Any]] = []
    if text:
        content.append({'type': 'text', 'text': text})
    for img in images:
        b64 = encode_image_to_base64(img)
        content.append({
            'type': 'image_url',
            'image_url': {
                'url': f'data:image/jpeg;base64,{b64}',
                'detail': 'high',
            },
        })
    if not content:
        raise ValueError('images 和 text 不能同时为空')
    return {'role': 'user', 'content': content}


def request_vlm(
    images: Union[Any, List[Any]],
    prompt: str,
    system_prompt: str = '',
    *,
    model: str = DEFAULT_MODEL,
    temperature: float = 0.01,
    max_tokens: int = 2048,
    timeout: int = DEFAULT_TIMEOUT,
    api_key: Optional[str] = None,
    api_base: Optional[str] = None,
    thinking: Optional[Dict[str, str]] = None,
) -> str:
    """发送一次 VLM 请求，返回 message.content 字符串

    Args:
        images: 单张图或图片列表（ndarray / PIL / 路径）
        prompt: user 文本 prompt
        system_prompt: system 文本，可空
        model: 模型名（默认 glm-4.6v-flash）
        temperature: 0~1
        max_tokens: 单次响应最大 token 数
        timeout: HTTP 超时秒数
        api_key / api_base: 显式覆盖环境变量
        thinking: GLM-4.6/4.6V 思考模式控制，例如
            {'type': 'disabled'} 关闭思维链（推荐用于结构化 JSON 输出），
            {'type': 'enabled'} 开启深度思考，
            None 表示不传该字段（使用模型默认行为）

    Returns:
        VLM 返回的文本（已合并 reasoning_content fallback）
    """
    if not isinstance(images, list):
        images = [images]

    messages: List[Dict[str, Any]] = []
    if system_prompt:
        messages.append({'role': 'system', 'content': system_prompt})
    messages.append(_build_user_prompt(images, prompt))

    return request_vlm_messages(
        messages=messages,
        model=model,
        temperature=temperature,
        max_tokens=max_tokens,
        timeout=timeout,
        api_key=api_key,
        api_base=api_base,
        thinking=thinking,
    )


def request_vlm_messages(
    messages: List[Dict[str, Any]],
    *,
    model: str = DEFAULT_MODEL,
    temperature: float = 0.01,
    max_tokens: int = 2048,
    timeout: int = DEFAULT_TIMEOUT,
    api_key: Optional[str] = None,
    api_base: Optional[str] = None,
    thinking: Optional[Dict[str, str]] = None,
) -> str:
    """发送显式多轮 messages，返回最终 assistant 文本。

    对 429/5xx、服务端“访问量过大”和短暂网络异常做有限指数退避；
    只重试可恢复错误，鉴权/参数错误立即返回，避免进一步放大 API 压力。
    """
    key = api_key or _get_api_key()
    # launch 参数通常传 API 根地址，而环境变量路径过去会自动补全后缀；
    # 两条配置路径必须具有完全相同的行为，否则根地址会返回 HTTP 404。
    url = _normalize_api_url(api_base) if api_base else _get_api_base()

    payload = {
        'model': model,
        'messages': messages,
        'temperature': round(float(temperature), 2),
        'max_tokens': int(max_tokens),
        'n': 1,
    }
    # GLM-4.6/4.6V 思考模式控制（关闭后模型直接输出 JSON，避免思维链占满 token）
    if thinking is not None:
        payload['thinking'] = thinking

    headers = {
        'Content-Type': 'application/json',
        'Authorization': f'Bearer {key}',
    }

    max_attempts = 3
    last_error = ''
    for attempt in range(max_attempts):
        try:
            resp = requests.post(
                url, headers=headers, json=payload, timeout=timeout)
            try:
                data = resp.json()
            except ValueError as exc:
                data = {}
                last_error = f'HTTP {resp.status_code}, 非 JSON 响应: {exc}'

            err = data.get('error') if isinstance(data, dict) else None
            if err:
                msg = (err.get('message', str(err))
                       if isinstance(err, dict) else str(err))
                last_error = f'VLM API error: {msg}'
            elif resp.status_code >= 400:
                last_error = f'VLM HTTP error: {resp.status_code}'
            else:
                break

            recoverable_text = last_error.lower()
            recoverable = (
                resp.status_code in (408, 409, 429, 500, 502, 503, 504) or
                '访问量过大' in last_error or
                'overload' in recoverable_text or
                'rate limit' in recoverable_text or
                'too many requests' in recoverable_text
            )
            if not recoverable or attempt == max_attempts - 1:
                raise RuntimeError(last_error)

            retry_after = resp.headers.get('Retry-After', '')
            try:
                delay = max(float(retry_after), 0.0)
            except (TypeError, ValueError):
                delay = 0.0
            if delay <= 0.0:
                delay = 1.5 * (2 ** attempt) + random.uniform(0.0, 0.5)
            time.sleep(min(delay, 8.0))
        except requests.RequestException as exc:
            last_error = f'VLM network error: {exc}'
            if attempt == max_attempts - 1:
                raise RuntimeError(last_error) from exc
            delay = 1.5 * (2 ** attempt) + random.uniform(0.0, 0.5)
            time.sleep(min(delay, 8.0))
    else:
        raise RuntimeError(last_error or 'VLM request failed')

    if 'choices' not in data or not data['choices']:
        raise RuntimeError(f'VLM 返回异常，无 choices: {data}')

    msg_obj = data['choices'][0].get('message', {})
    content = msg_obj.get('content', '') or ''
    # GLM-4.6V 思考模型：content 可能为空，fallback 到 reasoning_content
    if not content.strip():
        reasoning = msg_obj.get('reasoning_content', '') or ''
        if reasoning.strip():
            content = reasoning
    return content


# ---------------------------------------------------------------------------
# JSON 响应解析（移植自 owg/visual_prompt.py parse_response_json）
# ---------------------------------------------------------------------------
def parse_response_json(response: str) -> Optional[Any]:
    """从 VLM 文本响应中解析 JSON

    三级 fallback（与 OWG 一致）：
      1. "Plan:\n```json\n...\n```"  (带 Plan: 前缀的代码块)
      2. ```json\n...\n```  (普通代码块)
      3. 裸 JSON 对象/数组

    Returns:
        解析后的 Python 对象（dict / list），失败返回 None
    """
    if not response or not response.strip():
        return None

    # 1) Plan: 前缀 + ```json ``` 代码块
    m = re.search(r'Plan:\s*```json\s*(.*?)\s*```', response, re.DOTALL)
    if m:
        try:
            return _safe_json_loads(m.group(1))
        except Exception:
            pass

    # 2) 普通 ```json ``` 代码块
    m = re.search(r'```json\s*(.*?)\s*```', response, re.DOTALL)
    if m:
        try:
            return _safe_json_loads(m.group(1))
        except Exception:
            pass

    # 2.5) 普通 ``` ``` 代码块（无 json 标签）
    m = re.search(r'```\s*(.*?)\s*```', response, re.DOTALL)
    if m:
        try:
            return _safe_json_loads(m.group(1))
        except Exception:
            pass

    # 3) 裸 JSON 对象/数组
    m = re.search(r'\{.*\}|\[\s*\{.*\}\s*\]', response, re.DOTALL)
    if m:
        try:
            return _safe_json_loads(m.group(0))
        except Exception:
            pass

    return None


def _safe_json_loads(text: str) -> Any:
    """安全 JSON 解析：容忍单引号、尾随逗号"""
    cleaned = text.strip()
    # 单引号 → 双引号（VLM 偶尔会输出 Python 字典字面量）
    # 注意：只在引号成对出现时替换，避免误伤字符串内容
    # 简单实现：先用 json.loads，失败再尝试替换
    try:
        return json.loads(cleaned)
    except json.JSONDecodeError:
        pass
    # 容忍尾随逗号
    cleaned2 = re.sub(r',\s*([}\]])', r'\1', cleaned)
    try:
        return json.loads(cleaned2)
    except json.JSONDecodeError:
        pass
    # 单引号 → 双引号（最暴力的方案，最后才用）
    cleaned3 = cleaned2.replace("'", '"')
    return json.loads(cleaned3)


# ---------------------------------------------------------------------------
# 码垛专用客户端类（封装一次完整调用）
# ---------------------------------------------------------------------------
class PalletVLMClient:
    """码垛 VLM 客户端：封装 VLM 调用 + JSON 解析

    用法：
        client = PalletVLMClient(model='glm-4.6v-flash')
        plan = client.plan_palletizing(marked_image_bgr, scene_info_dict)
    """

    def __init__(
        self,
        model: str = DEFAULT_MODEL,
        temperature: float = 0.01,
        max_tokens: int = 2048,
        timeout: int = DEFAULT_TIMEOUT,
        api_key: Optional[str] = None,
        api_base: Optional[str] = None,
    ):
        self.model = model
        self.temperature = temperature
        self.max_tokens = max_tokens
        self.timeout = timeout
        self.api_key = api_key
        self.api_base = api_base
        # 单步规划上下文：首轮固定规则作为稳定前缀，后续只增加动态状态。
        # Chat Completions 仍需随请求提交 messages；智谱的重复前缀缓存可复用
        # 该稳定部分。历史图像不保存，避免 base64 令上下文快速膨胀。
        self._single_step_context: List[Dict[str, Any]] = []
        self._single_step_turn = 0
        self._single_step_recent_turns: List[Dict[str, Any]] = []
        self._single_step_max_recent_turns = 4
        self._single_step_pending: Optional[Dict[str, Any]] = None
        # Top-K 候选选择历史只保存已执行的最小结果，不保存旧候选表或图像。
        self._candidate_recent_results: List[Dict[str, Any]] = []

    def select_candidate(
        self,
        candidate_set: Dict[str, Any],
        placed_list: List[Dict[str, Any]],
        remaining_boxes: List[Dict[str, Any]],
        place_area: Dict[str, Any],
        images: Optional[List[np.ndarray]] = None,
    ) -> Dict[str, Any]:
        """Ask the VLM to select one immutable geometry candidate.

        The response cannot supply a pick ID or continuous pose.  The caller
        must resolve ``candidate_id`` against its local CandidateSet.
        """
        candidates = candidate_set.get('candidates', [])
        if not candidates:
            raise ValueError('candidate_set contains no candidates')

        visible_candidates = []
        for candidate in candidates:
            visible_candidates.append({
                key: candidate.get(key) for key in (
                    'candidate_id', 'pick_id', 'x', 'y', 'yaw',
                    'contact_edges', 'contact_length_mm',
                    'predicted_final_bbox_area',
                    'predicted_final_bbox_size',
                    'predicted_final_compactness', 'anchor_gap_mm',
                    'anchored_boundary_coverage_mm', 'bbox_unused_area',
                    'motion_cost', 'predicted_pick_order')
            })
        dynamic = {
            'schema_version': candidate_set.get('schema_version'),
            'request_id': candidate_set.get('request_id'),
            'plan_revision': candidate_set.get('plan_revision'),
            'state_hash': candidate_set.get('state_hash'),
            'selected_pick_id': candidate_set.get('selected_pick_id'),
            'geometry_best_candidate_id': candidate_set.get(
                'geometry_best_candidate_id'),
            'placed_actual': placed_list,
            'remaining': remaining_boxes,
            'place_area': place_area,
            'candidates': visible_candidates,
            'recent_executed_results': self._candidate_recent_results[-2:],
        }
        prompt = (
            '系统已经联合优化抓取顺序，并锁定 selected_pick_id；几何层已经'
            '生成全部满足边界、碰撞、连通性和完整可放性的近优候选。'
            '请结合本轮 PLACE_AREA RGB-D 和候选俯视图，选择视觉上最合理的'
            'candidate_id。禁止更换 pick_id，禁止生成或修改 x/y/z/yaw。'
            '若图像未显示明显漂移、倾斜或未知障碍，优先选择预测最终紧凑率高、'
            '空洞小、接触充分的候选。只输出严格 JSON。\n'
            f'动态状态：{json.dumps(dynamic, ensure_ascii=False, separators=(",", ":"))}\n'
            '输出格式：'
            '{"schema_version":"topk_candidate_v1",'
            '"request_id":"...","plan_revision":1,"state_hash":"...",'
            '"candidate_id":"c01","confidence":0.9,'
            '"visual_assessment":{"scene_consistent":true,'
            '"placed_drift":false,"tilt_or_stack_anomaly":false,'
            '"unknown_obstacle":false},"reason":"..."}')
        system_prompt = (
            '你是工业码垛候选审查器。连续几何坐标由确定性规划器负责；'
            '你只能从输入 candidates 中选择一个 candidate_id。'
            '不得输出新的 pick_id 或放置坐标，所有输出必须是 JSON。')

        rgb_images = []
        for image in images or []:
            if image is None:
                continue
            converted = image
            if converted.ndim == 3 and converted.shape[2] == 3:
                converted = converted[:, :, ::-1].copy()
            rgb_images.append(converted)
        user_message = _build_user_prompt(rgb_images, prompt)
        messages = [
            {'role': 'system', 'content': system_prompt},
            user_message,
        ]

        import sys
        print('\n' + '=' * 80, file=sys.stderr)
        print('[VLM TopK 输入] candidate selection prompt:', file=sys.stderr)
        print(prompt, file=sys.stderr)
        print('=' * 80 + '\n', file=sys.stderr)
        sys.stderr.flush()

        content = request_vlm_messages(
            messages=messages,
            model=self.model,
            temperature=self.temperature,
            max_tokens=min(max(self.max_tokens, 1024), 2048),
            timeout=self.timeout,
            api_key=self.api_key,
            api_base=self.api_base,
            thinking={'type': 'disabled'},
        )
        print('\n' + '=' * 80, file=sys.stderr)
        print('[VLM TopK 输出] 原始响应:', file=sys.stderr)
        print(content, file=sys.stderr)
        print('=' * 80 + '\n', file=sys.stderr)
        sys.stderr.flush()

        selection = parse_response_json(content)
        if not isinstance(selection, dict):
            raise RuntimeError('VLM candidate response is not a JSON object')
        for key in ('request_id', 'state_hash', 'candidate_id'):
            if key not in selection:
                raise RuntimeError(
                    f'VLM candidate response missing {key}: {selection}')
        if selection.get('request_id') != candidate_set.get('request_id'):
            raise RuntimeError('VLM candidate request_id mismatch')
        if selection.get('state_hash') != candidate_set.get('state_hash'):
            raise RuntimeError('VLM candidate state_hash mismatch')
        if int(selection.get('plan_revision', -1)) != int(
                candidate_set.get('plan_revision', -2)):
            raise RuntimeError('VLM candidate plan_revision mismatch')
        valid_ids = {c.get('candidate_id') for c in candidates}
        if selection.get('candidate_id') not in valid_ids:
            raise RuntimeError(
                f'VLM selected unknown candidate_id: {selection}')
        if any(key in selection for key in ('pick_id', 'x', 'y', 'z', 'yaw')):
            raise RuntimeError(
                'VLM candidate response attempted to override geometry fields')
        return selection

    def commit_candidate_result(
        self,
        candidate_set: Dict[str, Any],
        selected_candidate: Dict[str, Any],
        outcome: str = 'published',
    ) -> None:
        """Keep only a compact authoritative result for future context."""
        self._candidate_recent_results.append({
            'plan_revision': candidate_set.get('plan_revision'),
            'candidate_id': selected_candidate.get('candidate_id'),
            'pick_id': selected_candidate.get('pick_id'),
            'executed_pose': {
                'x': selected_candidate.get('x'),
                'y': selected_candidate.get('y'),
                'yaw': selected_candidate.get('yaw'),
            },
            'outcome': outcome,
        })
        self._candidate_recent_results = self._candidate_recent_results[-2:]

    def plan_palletizing(
        self,
        marked_image: np.ndarray,
        scene_info: Dict[str, Any],
    ) -> Dict[str, Any]:
        """调用 VLM 生成码放计划

        Args:
            marked_image: SoM 标注图（BGR ndarray）
            scene_info: 视觉节点发布的场景信息 dict

        Returns:
            VLM 输出的码放计划 dict（包含 strategy / placement / pick_order）
            若 VLM 输出无法解析，抛出 RuntimeError

        Raises:
            RuntimeError: VLM 调用失败或响应无法解析
        """
        prompt = self._build_prompt(scene_info)
        system_prompt = self._build_system_prompt()

        # BGR → RGB（PIL 需要 RGB）
        if marked_image.ndim == 3 and marked_image.shape[2] == 3:
            rgb = marked_image[:, :, ::-1].copy()
        else:
            rgb = marked_image

        content = request_vlm(
            images=[rgb],
            prompt=prompt,
            system_prompt=system_prompt,
            model=self.model,
            temperature=self.temperature,
            max_tokens=self.max_tokens,
            timeout=self.timeout,
            api_key=self.api_key,
            api_base=self.api_base,
        )

        plan = parse_response_json(content)
        if plan is None:
            raise RuntimeError(
                f'VLM 响应无法解析为 JSON。原始响应前 500 字符: '
                f'{content[:500]!r}')
        if not isinstance(plan, dict):
            # 兼容 VLM 输出纯 placement 列表的情况
            if isinstance(plan, list):
                plan = {'placement': plan, 'pick_order': [
                    p.get('id') for p in plan if p.get('id')]}
            else:
                raise RuntimeError(f'VLM 输出类型异常: {type(plan).__name__}')
        return plan

    # ---------- Prompt 构造 ----------
    @staticmethod
    def _build_system_prompt() -> str:
        return (
            '你是一个工业码垛（palletizing）策略规划器，擅长多 SKU 物料块'
            '的紧凑单层码放。你能从带数字 ID 标注的俯视图中识别每个物料块，'
            '并根据其精确尺寸在指定码放区域内规划紧凑、稳定、利用率高的'
            '码放方案。所有输出严格使用 JSON 格式，不要输出多余文本。'
        )

    @staticmethod
    def _build_prompt(scene_info: Dict[str, Any]) -> str:
        """构造 user prompt（含码放区域约束 + 物料块尺寸 + 输出格式约束）"""
        area = scene_info.get('place_area', {})
        cx, cy = area.get('center', [0.45, 0.20])
        aw, ah = area.get('size', [0.24, 0.24])
        place_z = area.get('z', 0.03)

        # 物料块信息表
        box_lines = []
        for sb in scene_info.get('scene_boxes', []):
            bid = sb.get('id', '?')
            L = sb.get('length', 0.06)
            W = sb.get('width', 0.06)
            H = sb.get('height', 0.06)
            sku = sb.get('sku_id') or 'unknown'
            px, py, pz = sb.get('pick_position', [0, 0, 0])
            box_lines.append(
                f'  - id="{bid}", length={L}, width={W}, height={H}, '
                f'sku="{sku}", pick_position=({px:.3f},{py:.3f},{pz:.3f})')
        boxes_text = '\n'.join(box_lines) if box_lines else '  (无物料块)'

        # 码放区域四角
        x_min = cx - aw / 2
        x_max = cx + aw / 2
        y_min = cy - ah / 2
        y_max = cy + ah / 2

        return f"""任务：将所有物料块码放到指定码放区域内，单层紧密排列，空间利用率最大化。

码放区域（世界坐标系，单位米）：
- 中心: ({cx}, {cy})
- 区域尺寸: {aw}m × {ah}m
- x 范围: [{x_min:.3f}, {x_max:.3f}]
- y 范围: [{y_min:.3f}, {y_max:.3f}]
- 码放高度 z: {place_z}m（物料块中心高度）

物料块信息（含精确尺寸）：
{boxes_text}

码放规则：
1. 物料块可绕 Z 轴旋转 0° 或 90°（yaw 取值 0.0 或 1.5708 弧度）。
   - yaw=0: length 方向沿 X 轴，width 方向沿 Y 轴
   - yaw=π/2(1.5708): length 方向沿 Y 轴，width 方向沿 X 轴
2. 物料块之间不得重叠（含旋转后），允许紧贴放置（间隙 ≤ 2mm）。
3. 所有物料块的旋转后包围盒必须完全位于码放区域内（含上述 x/y 范围）。
4. 优先码放大面积物料块作为基础，小面积物料块填充剩余空间。
5. 垛堆几何中心（所有 placement 的 x/y 均值）应尽可能靠近码放区域中心
   ({cx}, {cy})，偏移量 ≤ 3cm。
6. 输出严格 JSON 格式，不要输出其他内容。

输出格式：
```json
{{
  "strategy": "策略简要说明（1-2 句话）",
  "placement": [
    {{
      "id": "box_0",
      "x": 0.35,
      "y": 0.15,
      "z": 0.03,
      "yaw": 0.0,
      "length": 0.06,
      "width": 0.06,
      "reason": "最小方块填充角落"
    }}
  ],
  "pick_order": ["box_0", "box_1", "box_2", "box_3", "box_4", "box_5"]
}}
```

请基于图中标注的 ID 与上方物料块尺寸表，给出码放策略。"""

    # ==================================================================
    # 逐块闭环规划（Step 5+ 改造）：每次只规划下一个 box 的拾取+码放
    # ==================================================================
    def plan_next_action(
        self,
        placed_list: List[Dict[str, Any]],
        remaining_boxes: List[Dict[str, Any]],
        place_area: Dict[str, Any],
        placed_rgbd_image: Optional[np.ndarray] = None,
        required_pick_id: Optional[str] = None,
    ) -> Dict[str, Any]:
        """调用 VLM 生成单步码放动作（逐块闭环规划）

        每次摆放完一个物料块后调用，VLM 根据当前已放置状态决定下一个
        拾取哪个 box 以及放在哪个位置。

        Args:
            placed_list: 已放置的 box 列表
                [{"id":"box_0","x":0.35,"y":0.15,"yaw":0.0,
                  "length":0.06,"width":0.06}, ...]
            remaining_boxes: 剩余可拿的 box 列表
                [{"id":"box_1","length":0.10,"width":0.06}, ...]
            place_area: 码放区域 {"center":[x,y],"size":[w,h],"z":z}

        Returns:
            单步动作 dict: {"pick_id":"box_1","x":0.45,"y":0.20,
                            "yaw":0.0,"reason":"..."}

        Raises:
            RuntimeError: VLM 调用失败或响应无法解析
        """
        # placed 为空代表一个新任务；清除上次任务的对话状态。
        if not placed_list and self._single_step_turn > 0:
            self.reset_single_step_context()

        first_turn = self._single_step_turn == 0
        if first_turn:
            prompt = self._build_single_step_prompt(
                placed_list, remaining_boxes, place_area,
                required_pick_id=required_pick_id)
            prompt += (
                '\n\n本轮附有 PLACE_AREA 的 RGB-D 组合图：左侧是 RGB，'
                '右侧是由深度换算的世界高度图。请同时建立视觉基线。')
        else:
            prompt = self._build_single_step_update_prompt(
                placed_list, remaining_boxes, place_area,
                required_pick_id=required_pick_id)
        system_prompt = self._build_single_step_system_prompt()

        images = []
        if placed_rgbd_image is not None:
            image = placed_rgbd_image
            # ROS/cv_bridge 图像为 BGR；PIL 编码前转换成 RGB。
            if image.ndim == 3 and image.shape[2] == 3:
                image = image[:, :, ::-1].copy()
            images.append(image)

        user_message = _build_user_prompt(images, prompt)
        if first_turn:
            messages = [
                {'role': 'system', 'content': system_prompt},
                user_message,
            ]
        else:
            messages = (
                list(self._single_step_context) +
                list(self._single_step_recent_turns) +
                [user_message]
            )

        # ===== [DEBUG] 打印传给 VLM 的完整 prompt =====
        import sys
        print('\n' + '=' * 80, file=sys.stderr)
        print('[VLM 输入] system_prompt:', file=sys.stderr)
        print(system_prompt, file=sys.stderr)
        print('-' * 80, file=sys.stderr)
        print('[VLM 输入] user prompt:', file=sys.stderr)
        print(prompt, file=sys.stderr)
        print('=' * 80 + '\n', file=sys.stderr)
        sys.stderr.flush()
        # =============================================

        content = request_vlm_messages(
            messages=messages,
            model=self.model,
            temperature=self.temperature,
            max_tokens=max(self.max_tokens, 2048),
            timeout=self.timeout,
            api_key=self.api_key,
            api_base=self.api_base,
            # 关闭 GLM-4.6V 思维链，避免 reasoning_content 占满 token
            # 导致最终 JSON 未生成；单步规划任务简单，无需深度思考
            thinking={'type': 'disabled'},
        )

        # ===== [DEBUG] 打印 VLM 完整原始响应 =====
        print('\n' + '=' * 80, file=sys.stderr)
        print('[VLM 输出] 原始响应 (完整):', file=sys.stderr)
        print(content, file=sys.stderr)
        print('=' * 80 + '\n', file=sys.stderr)
        sys.stderr.flush()
        # =========================================

        action = parse_response_json(content)
        if action is None:
            raise RuntimeError(
                f'VLM 单步规划响应无法解析为 JSON。原始响应前 500 字符: '
                f'{content[:500]!r}')
        # 兼容 VLM 输出列表的情况
        if isinstance(action, list) and len(action) > 0:
            action = action[0]
        if not isinstance(action, dict) or 'pick_id' not in action:
            raise RuntimeError(
                f'VLM 单步规划输出缺少 pick_id 字段: {action}')

        # 等几何校验/修正/fallback 完成后再提交历史，避免上下文记住一个
        # 实际未执行的原始 VLM 坐标。
        self._single_step_pending = {
            'first_turn': first_turn,
            'system_prompt': system_prompt,
            'prompt': prompt,
        }

        # ===== [DEBUG] 打印解析后的 action =====
        print('\n' + '-' * 80, file=sys.stderr)
        print('[VLM 输出] 解析后 action dict:', file=sys.stderr)
        import json as _dbg_json
        print(_dbg_json.dumps(action, ensure_ascii=False, indent=2),
              file=sys.stderr)
        print('-' * 80 + '\n', file=sys.stderr)
        sys.stderr.flush()
        # =======================================

        return action

    def commit_single_step_result(self, action: Dict[str, Any]) -> None:
        """把几何监督后的最终动作提交到多轮上下文。"""
        pending = self._single_step_pending
        if pending is None:
            return

        history_user = {'role': 'user', 'content': pending['prompt']}
        history_assistant = {
            'role': 'assistant',
            'content': json.dumps(action, ensure_ascii=False),
        }
        if pending['first_turn']:
            self._single_step_context = [
                {'role': 'system', 'content': pending['system_prompt']},
                history_user,
                history_assistant,
            ]
        else:
            self._single_step_recent_turns.extend(
                [history_user, history_assistant])
            max_messages = self._single_step_max_recent_turns * 2
            self._single_step_recent_turns = \
                self._single_step_recent_turns[-max_messages:]
        self._single_step_turn += 1
        self._single_step_pending = None

    def reset_single_step_context(self) -> None:
        """清除逐箱规划会话，在新任务开始时重新注入固定规则。"""
        self._single_step_context = []
        self._single_step_recent_turns = []
        self._single_step_turn = 0
        self._single_step_pending = None

    @staticmethod
    def _build_single_step_system_prompt() -> str:
        return (
            '你是一个工业码垛（palletizing）单步决策器。'
            '根据当前已放置物料块的位置和剩余物料块的尺寸，'
            '为机器人可达性监督器指定的 required_pick_id 给出其在码放区域内'
            '的放置位置，不得自行更改抓取物料。'
            '单层码垛，无需考虑上层堆叠。'
            '所有输出严格使用 JSON 格式，不要输出多余文本。'
        )

    @staticmethod
    def _build_single_step_update_prompt(
        placed_list: List[Dict[str, Any]],
        remaining_boxes: List[Dict[str, Any]],
        place_area: Dict[str, Any],
        required_pick_id: Optional[str] = None,
    ) -> str:
        """构造后续轮次的紧凑动态上下文，不重复首轮固定规则。"""
        fill = PalletVLMClient._compute_fill_state(
            placed_list, place_area, remaining_boxes)
        dynamic_state = {
            'placed': placed_list,
            'remaining': remaining_boxes,
            'required_pick_id': required_pick_id,
            'place_area': place_area,
            'fill_state': {
                'stage': fill['stage'],
                'stage_desc': fill['stage_desc'],
                'bottom_free': fill['bottom_free'],
                'left_free': fill['left_free'],
                'bottom_row_top': round(fill['bottom_row_top'], 4),
                'compactness': round(fill['compactness'], 4),
                'compactness_hint': fill['compactness_hint'],
            },
        }
        state_json = json.dumps(
            dynamic_state, ensure_ascii=False, separators=(',', ':'))
        return (
            f'这是第一个决策之后的状态更新。沿用首轮全部决策规则，'
            f'不要要求我重发规则。\n动态状态：{state_json}\n'
            f'本轮必须规划 required_pick_id="{required_pick_id}"，不得更换物料。\n'
            '本轮附图左侧为 PLACE_AREA RGB，右侧为深度换算的世界高度图；'
            '暖色代表更高、冷色代表更低、黑色代表无有效深度。请比较图像与'
            'placed 数值，判断实际码放是否紧凑、是否出现明显偏移或异常，再调整'
            '下一物料位置。只输出 pick_id/x/y/yaw/reason JSON。')

    @staticmethod
    def _compute_fill_state(
        placed_list: List[Dict[str, Any]],
        place_area: Dict[str, Any],
        remaining_boxes: List[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """计算当前码放区域的边界填充状态，用于指导 VLM 决策。

        判断逻辑：
          - 下边界行（bottom row）：有效包围盒下边贴 y_min 的物料集合
            计算 [x_min, x_max] 减去这些物料 x 占据后的 free interval
            并过滤掉"放不下任何剩余物料"的窄区间（考虑旋转）
          - 左边界列（left col）：有效包围盒左边贴 x_min 的物料集合
            计算 [下边界行顶, y_max] 减去这些物料 y 占据后的 free interval
          - 当前阶段：
            A=填下边界行（bottom free 非空）
            B=填左边界列（bottom 已满，left free 非空）
            C=填中间（两边都满）

        Returns:
            dict 含 stage / bottom_free / left_free / bottom_row_top 等
        """
        cx, cy = place_area.get('center', [0.45, 0.21])
        aw, ah = place_area.get('size', [0.28, 0.30])
        x_min, x_max = cx - aw / 2, cx + aw / 2
        y_min, y_max = cy - ah / 2, cy + ah / 2
        tol = 0.004  # 4mm 容差判断"贴边"

        def eff_dim(p):
            p_yaw = float(p.get('yaw', 0.0))
            L = float(p.get('length', 0.06))
            W = float(p.get('width', 0.06))
            if abs(p_yaw - math.pi / 2) < 1e-3:
                return W, L  # eff_L, eff_W
            return L, W

        # 下边界行：y_lo 贴 y_min
        bottom_boxes = []
        for p in placed_list:
            eL, eW = eff_dim(p)
            py = float(p.get('y', 0.0))
            if abs((py - eW / 2) - y_min) <= tol:
                px = float(p.get('x', 0.0))
                bottom_boxes.append({
                    'id': p.get('id'),
                    'x_lo': px - eL / 2, 'x_hi': px + eL / 2,
                    'y_hi': py + eW / 2,
                })

        # 合并下边界行的 x 占据区间
        def merge_intervals(intervals):
            if not intervals:
                return []
            intervals.sort()
            merged = [list(intervals[0])]
            for lo, hi in intervals[1:]:
                if lo <= merged[-1][1] + 1e-6:
                    merged[-1][1] = max(merged[-1][1], hi)
                else:
                    merged.append([lo, hi])
            return merged

        bottom_occupied = merge_intervals(
            [(b['x_lo'], b['x_hi']) for b in bottom_boxes])
        # free interval = [x_min, x_max] 减去 occupied
        bottom_free = []
        cursor = x_min
        for lo, hi in bottom_occupied:
            if lo > cursor + 1e-6:
                bottom_free.append([cursor, lo])
            cursor = max(cursor, hi)
        if cursor < x_max - 1e-6:
            bottom_free.append([cursor, x_max])

        bottom_row_top = max(
            (b['y_hi'] for b in bottom_boxes), default=y_min)

        # 左边界列：x_lo 贴 x_min（且在 bottom 行之上）
        left_boxes = []
        for p in placed_list:
            eL, eW = eff_dim(p)
            px = float(p.get('x', 0.0))
            if abs((px - eL / 2) - x_min) <= tol:
                py = float(p.get('y', 0.0))
                left_boxes.append({
                    'id': p.get('id'),
                    'y_lo': py - eW / 2, 'y_hi': py + eW / 2,
                })
        # 左边界列的 free interval 在 [bottom_row_top, y_max] 范围内
        left_base = max(bottom_row_top, y_min)
        left_occupied = merge_intervals(
            [(b['y_lo'], b['y_hi']) for b in left_boxes
             if b['y_hi'] > left_base - 1e-6])
        left_free = []
        cursor = left_base
        for lo, hi in left_occupied:
            if lo > cursor + 1e-6:
                left_free.append([cursor, lo])
            cursor = max(cursor, hi)
        if cursor < y_max - 1e-6:
            left_free.append([cursor, y_max])

        # 过滤掉"放不下任何剩余物料"的窄 free interval（考虑旋转）
        # 避免系统仍判阶段A 但实际无法继续填，导致 VLM 困惑
        def filter_feasible(intervals):
            """过滤掉长度 < 剩余物料最小边长的窄 interval
            允许 2mm 紧贴容差（prompt 中明确物料间可紧贴≤2mm）"""
            if not intervals or not remaining_boxes:
                return intervals
            # 剩余物料的最小边长（考虑旋转，取 min(L,W)）
            min_dim = min(
                min(float(r.get('length', 0.06)),
                    float(r.get('width', 0.06)))
                for r in remaining_boxes)
            TOLERANCE = 0.002  # 2mm 紧贴容差
            return [[a, b] for a, b in intervals
                    if (b - a) >= min_dim - TOLERANCE]

        bottom_free = filter_feasible(bottom_free)
        left_free = filter_feasible(left_free)

        # 判断阶段
        if bottom_free:
            stage = 'A_bottom'
            stage_desc = '阶段A：填满下边界行（沿 +x 方向紧贴排列，铺满 [x_min, x_max] 下边）'
        elif left_free:
            stage = 'B_left'
            stage_desc = '阶段B：填满左边界列（沿 +y 方向紧贴排列，铺满左边列）'
        else:
            stage = 'C_middle'
            stage_desc = '阶段C：填充中间剩余空间（紧贴已放物料向内填充）'

        def fmt_intervals(intervals):
            if not intervals:
                return '无（已填满）'
            return ', '.join(f'[{a:.3f},{b:.3f}]' for a, b in intervals)

        # 计算全局紧凑性指标：已放物料总面积 / 已放物料最小包围盒面积
        # 用于提示 VLM 是否需要紧凑填充
        compactness = 1.0
        compactness_hint = ''
        if placed_list:
            total_area = 0.0
            xs_lo, xs_hi, ys_lo, ys_hi = [], [], [], []
            for p in placed_list:
                p_yaw = float(p.get('yaw', 0.0))
                p_L = float(p.get('length', 0.06))
                p_W = float(p.get('width', 0.06))
                if abs(p_yaw - math.pi / 2) < 1e-3:
                    p_eff_L, p_eff_W = p_W, p_L
                else:
                    p_eff_L, p_eff_W = p_L, p_W
                p_x = float(p.get('x', 0.0))
                p_y = float(p.get('y', 0.0))
                total_area += p_eff_L * p_eff_W
                xs_lo.append(p_x - p_eff_L / 2)
                xs_hi.append(p_x + p_eff_L / 2)
                ys_lo.append(p_y - p_eff_W / 2)
                ys_hi.append(p_y + p_eff_W / 2)
            bbox_w = max(xs_hi) - min(xs_lo)
            bbox_h = max(ys_hi) - min(ys_lo)
            bbox_area = max(bbox_w * bbox_h, 1e-6)
            compactness = total_area / bbox_area
            if compactness < 0.7 and len(placed_list) >= 2:
                compactness_hint = (
                    f'⚠ 当前布局稀疏（紧凑度={compactness:.2f}），'
                    f'已放物料包围盒内有大量空隙，'
                    f'本步必须贴已放物料填充空隙，禁止在空旷处孤立放置。'
                )

        return {
            'stage': stage,
            'stage_desc': stage_desc,
            'bottom_free': bottom_free,
            'bottom_free_text': fmt_intervals(bottom_free),
            'left_free': left_free,
            'left_free_text': fmt_intervals(left_free),
            'bottom_row_top': bottom_row_top,
            'bottom_row_top_text': f'{bottom_row_top:.3f}',
            'compactness': compactness,
            'compactness_hint': compactness_hint,
        }

    @staticmethod
    def _build_single_step_prompt(
        placed_list: List[Dict[str, Any]],
        remaining_boxes: List[Dict[str, Any]],
        place_area: Dict[str, Any],
        required_pick_id: Optional[str] = None,
    ) -> str:
        """构造单步规划 prompt（纯文本，不依赖图像）"""
        cx, cy = place_area.get('center', [0.45, 0.21])
        aw, ah = place_area.get('size', [0.28, 0.30])
        place_z = place_area.get('z', 0.03)

        x_min = cx - aw / 2
        x_max = cx + aw / 2
        y_min = cy - ah / 2
        y_max = cy + ah / 2

        # 已放置物料块（含实际占据范围，便于 VLM 直接判断禁区）
        if placed_list:
            placed_lines = []
            for p in placed_list:
                p_yaw = float(p.get('yaw', 0.0))
                p_L = float(p.get('length', 0.06))
                p_W = float(p.get('width', 0.06))
                # 旋转后有效长宽
                if abs(p_yaw - math.pi / 2) < 1e-3:
                    eff_L, eff_W = p_W, p_L
                else:
                    eff_L, eff_W = p_L, p_W
                p_x = float(p.get('x', 0.0))
                p_y = float(p.get('y', 0.0))
                placed_lines.append(
                    f'  - id="{p["id"]}", 中心(x={p_x:.3f}, y={p_y:.3f}), '
                    f'yaw={p_yaw:.4f}, length={p_L}, width={p_W}, '
                    f'占据范围 x=[{p_x-eff_L/2:.3f},{p_x+eff_L/2:.3f}], '
                    f'y=[{p_y-eff_W/2:.3f},{p_y+eff_W/2:.3f}]')
            placed_text = '\n'.join(placed_lines)
        else:
            placed_text = '  (空，尚未放置任何物料块)'

        # 剩余物料块
        remaining_lines = []
        for r in remaining_boxes:
            remaining_lines.append(
                f'  - id="{r["id"]}", length={r["length"]}, '
                f'width={r["width"]}')
        remaining_text = '\n'.join(remaining_lines)

        # 计算边界填充状态（free interval + 当前阶段）
        fill = PalletVLMClient._compute_fill_state(
            placed_list, place_area, remaining_boxes)

        return f"""任务：为系统指定的物料块 required_pick_id="{required_pick_id}" 规划码放位置，遵循"边界填充优先"策略。抓取顺序由机器人可达性监督器确定，不得改选其他物料。

码放区域（世界坐标系，单位米）：
- 中心: ({cx}, {cy})
- 区域尺寸: {aw}m × {ah}m
- x 范围: [{x_min:.3f}, {x_max:.3f}]
- y 范围: [{y_min:.3f}, {y_max:.3f}]
- 码放高度 z: {place_z}m

已放置的物料块（占据空间，不可重叠）：
{placed_text}

剩余可选物料块：
{remaining_text}

【当前填充状态】（由系统计算，直接采用，不要推翻）：
- 当前阶段: {fill['stage_desc']}
- 下边界行（贴 y={y_min:.3f} 的物料）剩余 free interval (x 方向): {fill['bottom_free_text']}
- 下边界行顶 y = {fill['bottom_row_top_text']}
- 左边界列（贴 x={x_min:.3f} 的物料）剩余 free interval (y 方向，自下边界行顶起): {fill['left_free_text']}
- 全局紧凑度: {fill['compactness']:.2f}（已放物料面积/包围盒面积，1.0=完全实心，<0.7=稀疏）
{fill['compactness_hint']}

【决策规则】
1. 阶段优先级（当前阶段未填满不得跳到下一阶段，避免边界空间浪费）：
   - 阶段A 下边界行未填满（free interval 非空）时，必须在下边界行的某个 free interval 内放置，
     把下边一整行尽量铺满，而不是放一块就往中间挪。
   - 阶段A 填满后进入阶段B：在左边界列的 free interval 内沿 +y 紧贴排列，铺满左边一整列。
   - 阶段B 填满后进入阶段C：紧贴已放物料向中间填充剩余空间。
2. 末端可水平旋转，应主动选择更利于填满当前 free interval 的朝向：
   - yaw=0: length 沿 X 轴，width 沿 Y 轴
   - yaw=π/2(1.5708): length 沿 Y 轴，width 沿 X 轴
   - 原则：让物料沿"要填充的方向"的有效长度尽量匹配 free interval 长度，长条料长边沿填充方向可铺得更长、行高更矮，更有利于把一整行/列铺满。
3. 接触意图（必须满足，不得悬空留大间隙）：
   - 阶段A：物料下边贴 y={y_min:.3f}（即 y - eff_W/2 = {y_min:.3f}）；左边贴 x={x_min:.3f}（首个）或贴前一块物料右边（后续），即放进某个 free interval [a,b] 时让其左端紧贴 a。
   - 阶段B：物料左边贴 x={x_min:.3f}；下边贴下边界行顶 y={fill['bottom_row_top_text']} 或贴前一块物料上边。
   - 阶段C：物料至少两边紧贴已放物料或区域边界。
   【精确坐标计算公式】（务必按公式计算，不要凭感觉估坐标）：
   - 贴区域下边界: y = {y_min:.3f} + eff_W/2
   - 贴区域左边界: x = {x_min:.3f} + eff_L/2
   - 贴区域右边界: x = {x_max:.3f} - eff_L/2
   - 贴区域上边界: y = {y_max:.3f} - eff_W/2
   - 贴前块右边（本块左边贴前块右边 x_right）: x = x_right + eff_L/2
   - 贴前块上边（本块下边贴前块上边 y_top）: y = y_top + eff_W/2
   - 贴前块左边（本块右边贴前块左边 x_left）: x = x_left - eff_L/2
   - 贴前块下边（本块上边贴前块下边 y_bot）: y = y_bot - eff_W/2
   其中 eff_L/eff_W 为本块在当前 yaw 下的有效尺寸（yaw=0 时 eff_L=L, eff_W=W; yaw=π/2 时 eff_L=W, eff_W=L）。
4. 【禁止孤岛放置】重要：物料不得在空旷区域孤立放置（周围无已放物料或边界相邻）。
   - 放置位置必须至少有一边紧贴已放物料或区域边界，否则会形成中心空隙，影响多层码垛稳定性。
   - 特别禁止：小物料块放在区域中间、四周都是空隙的情况。
   - 正确做法：沿已放物料的边缘紧贴排列，让物料互相靠拢，保证中心区域是实心填充。
5. 输出的 (x, y) 是物料块中心点坐标。物料块旋转后包围盒必须【完全】位于码放区域内（严禁越界）：
   - yaw=0 时: x - L/2 >= {x_min:.3f}, x + L/2 <= {x_max:.3f}, y - W/2 >= {y_min:.3f}, y + W/2 <= {y_max:.3f}
   - yaw=π/2 时: x - W/2 >= {x_min:.3f}, x + W/2 <= {x_max:.3f}, y - L/2 >= {y_min:.3f}, y + L/2 <= {y_max:.3f}
6. 严禁越界、严禁与已放置物料重叠（否则会炸开已放物料）：
   - 与每个已放置物料的中心距须满足 dx >= (eff_L+p_eff_L)/2 或 dy >= (eff_W+p_eff_W)/2。
7. 物料块之间可紧贴放置，间隙≤2mm。优先选择能紧凑填满当前 free interval 的物料块。

【输出要求】先在 reason 中说明：当前阶段、选择的 free interval、为何选此物料与朝向、接触意图；再给出坐标。
输出严格 JSON 格式，不要输出其他内容：
```json
{{
  "pick_id": "box_1",
  "x": 0.343,
  "y": 0.090,
  "yaw": 0.0,
  "reason": "阶段A填下边界行free[0.310,0.370]；选 box_1(0.12×0.06) yaw=0 沿x铺，长边0.12匹配区间；下边贴y=0.060，左边贴x=0.310"
}}
```"""
