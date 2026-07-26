import math

from aubo_palletizing.geometry_candidate_planner import (
    SingleLayerCandidatePlanner,
)


PLACE_AREA = {'center': [0.45, 0.21], 'size': [0.28, 0.30], 'z': 0.03}


def current_six_skus():
    return [
        {'id': 'box_0', 'length': 0.06, 'width': 0.06,
         'pick_x': 0.35, 'pick_y': -0.30},
        {'id': 'box_1', 'length': 0.10, 'width': 0.06,
         'pick_x': 0.35, 'pick_y': -0.18},
        {'id': 'box_2', 'length': 0.12, 'width': 0.06,
         'pick_x': 0.45, 'pick_y': -0.30},
        {'id': 'box_3', 'length': 0.08, 'width': 0.08,
         'pick_x': 0.45, 'pick_y': -0.18},
        {'id': 'box_4', 'length': 0.10, 'width': 0.10,
         'pick_x': 0.55, 'pick_y': -0.30},
        {'id': 'box_5', 'length': 0.12, 'width': 0.08,
         'pick_x': 0.55, 'pick_y': -0.18},
    ]


def test_joint_order_reaches_compact_reference_and_anchors_first_box():
    planner = SingleLayerCandidatePlanner()
    result = planner.plan([], current_six_skus(), PLACE_AREA)

    best = result['candidates'][0]
    assert result['selected_pick_id'] == 'box_4'
    assert best['predicted_final_bbox_area'] <= 0.045632 + 1e-9
    assert best['predicted_final_compactness'] >= 0.9379
    assert math.isclose(best['x'], 0.36, abs_tol=1e-6)
    assert math.isclose(best['y'], 0.11, abs_tol=1e-6)
    assert len(best['predicted_pick_order']) == 6


def test_excluding_immediate_root_changes_pick_without_dropping_future_sku():
    planner = SingleLayerCandidatePlanner()
    result = planner.plan(
        [], current_six_skus(), PLACE_AREA,
        excluded_root_ids={'box_4'})

    assert result['selected_pick_id'] != 'box_4'
    order = result['candidates'][0]['predicted_pick_order']
    assert sorted(order) == [f'box_{index}' for index in range(6)]


def test_locked_pick_candidates_cannot_change_pick_id():
    planner = SingleLayerCandidatePlanner(beam_width=80)
    remaining = current_six_skus()[:3]
    result = planner.plan(
        [], remaining, PLACE_AREA, selected_pick_id='box_2')

    assert result['selected_pick_id'] == 'box_2'
    assert result['candidates']
    assert all(c['pick_id'] == 'box_2' for c in result['candidates'])
    assert all(
        c['predicted_final_bbox_area'] <=
        result['candidates'][0]['predicted_final_bbox_area'] * 1.03 + 1e-12
        for c in result['candidates'])
