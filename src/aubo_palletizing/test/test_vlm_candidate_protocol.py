import json

import pytest

import aubo_palletizing.vlm_client as vlm_module
from aubo_palletizing.vlm_client import PalletVLMClient


def candidate_set():
    return {
        'schema_version': 'topk_candidate_v1',
        'request_id': 'step_01_deadbeef',
        'plan_revision': 1,
        'state_hash': 'deadbeef12345678',
        'selected_pick_id': 'box_4',
        'geometry_best_candidate_id': 'c01',
        'candidates': [
            {
                'candidate_id': 'c01', 'pick_id': 'box_4',
                'x': 0.36, 'y': 0.11, 'z': 0.03, 'yaw': 0.0,
                'predicted_final_bbox_area': 0.045632,
                'predicted_final_compactness': 0.9379,
            },
            {
                'candidate_id': 'c02', 'pick_id': 'box_4',
                'x': 0.36, 'y': 0.11, 'z': 0.03, 'yaw': 1.5708,
                'predicted_final_bbox_area': 0.046,
                'predicted_final_compactness': 0.9304,
            },
        ],
    }


def valid_response(candidate_id='c02'):
    return json.dumps({
        'schema_version': 'topk_candidate_v1',
        'request_id': 'step_01_deadbeef',
        'plan_revision': 1,
        'state_hash': 'deadbeef12345678',
        'candidate_id': candidate_id,
        'confidence': 0.9,
        'visual_assessment': {'scene_consistent': True},
        'reason': 'candidate geometry matches the RGB-D scene',
    })


def test_candidate_protocol_accepts_only_known_id(monkeypatch):
    monkeypatch.setattr(
        vlm_module, 'request_vlm_messages',
        lambda **_kwargs: valid_response('c02'))
    client = PalletVLMClient(api_key='test-key')
    result = client.select_candidate(
        candidate_set(), [], [], {}, images=[])
    assert result['candidate_id'] == 'c02'


def test_candidate_protocol_rejects_unknown_id(monkeypatch):
    monkeypatch.setattr(
        vlm_module, 'request_vlm_messages',
        lambda **_kwargs: valid_response('c99'))
    client = PalletVLMClient(api_key='test-key')
    with pytest.raises(RuntimeError, match='unknown candidate_id'):
        client.select_candidate(candidate_set(), [], [], {}, images=[])


def test_candidate_protocol_rejects_coordinate_override(monkeypatch):
    payload = json.loads(valid_response('c01'))
    payload['x'] = 0.45
    monkeypatch.setattr(
        vlm_module, 'request_vlm_messages',
        lambda **_kwargs: json.dumps(payload))
    client = PalletVLMClient(api_key='test-key')
    with pytest.raises(RuntimeError, match='override geometry'):
        client.select_candidate(candidate_set(), [], [], {}, images=[])
