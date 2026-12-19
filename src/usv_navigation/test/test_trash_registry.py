"""Unit tests bằng Python thuần cho usv_navigation.trash_registry (Sổ 1 & Sổ 2)."""

import ast
import math
from pathlib import Path

from usv_navigation.iaco_solver import (
    solve_stage1_closed_tour,
    solve_stage2_open_path,
    stage1_default_params,
    stage2_default_params,
)
from usv_navigation.trash_registry import (
    APPROACH_CAUTION_NEAR_BANK,
    APPROACH_LETHAL_BANK,
    APPROACH_OPEN_WATER,
    TRASH_COLLECTED,
    TRASH_IGNORED_NEAR_BANK,
    TRASH_OVERSIZED_OBSTACLE,
    TRASH_PENDING,
    ActiveTrashConfig,
    ActiveTrashRegistry,
    TrashHotspotHeatmap,
    camera_flu_to_base,
    camera_flu_to_map,
    map_to_base,
)


def test_camera_flu_to_map_and_inverse_transforms() -> None:
    # Camera gắn ở x_mount = 0.14 m, cổ servo quay TRÁI +90 độ (+pi/2), nhìn vật cách 2.0 m thẳng mặt
    xb, yb = camera_flu_to_base(2.0, 0.0, math.pi / 2.0, cam_x_mount_m=0.14)
    assert math.isclose(xb, 0.14, abs_tol=1e-9)
    assert math.isclose(yb, 2.0, abs_tol=1e-9)

    # Tàu đứng tại (10.0, 1.0), mũi hướng dọc +X (yaw = 0)
    xm, ym = camera_flu_to_map(2.0, 0.0, math.pi / 2.0, (10.0, 1.0, 0.0), cam_x_mount_m=0.14)
    assert math.isclose(xm, 10.14, abs_tol=1e-9)
    assert math.isclose(ym, 3.0, abs_tol=1e-9)

    xb_back, yb_back = map_to_base(xm, ym, (10.0, 1.0, 0.0))
    assert math.isclose(xb_back, xb, abs_tol=1e-9)
    assert math.isclose(yb_back, yb, abs_tol=1e-9)


def test_deduplication_and_single_frequency_increment_across_50_frames() -> None:
    reg = ActiveTrashRegistry(ActiveTrashConfig(merge_radius_m=0.30))
    heatmap = TrashHotspotHeatmap(cell_size_m=1.0)

    # Nhìn cùng 1 chai nhựa trong 50 frame liên tiếp (kể cả khi mất track_id ở một vài frame)
    for k in range(50):
        tid = 7 if k % 5 != 0 else -1
        jitter_x = 3.20 + 0.03 * math.sin(k)
        jitter_y = -0.40 + 0.02 * math.cos(k)
        res = reg.observe_trash(
            jitter_x,
            jitter_y,
            timestamp_sec=10.0 + 0.1 * k,
            track_id=tid,
            confidence=0.85,
            width_m=0.10,
            size_valid=True,
            costmap_val=20,
            range_valid=True,
            heatmap=heatmap,
        )
        assert res is not None
        rec, is_new = res
        assert is_new is (k == 0)
        assert rec.trash_uid == 1

    assert len(reg.get_collectible_records()) == 1
    assert reg.records[1].observation_count == 50
    # Sổ 2 bắt buộc chỉ cộng tần suất đúng 1 lần duy nhất!
    assert heatmap.total_unique_trash_logged() == 1
    hs = heatmap.get_hotspots()[0]
    assert hs.frequency_w == 1


def test_size_gating_and_costmap_bank_safety_filtering() -> None:
    reg = ActiveTrashRegistry(ActiveTrashConfig(max_collectible_width_m=0.18))
    heatmap = TrashHotspotHeatmap(cell_size_m=1.0)

    # 1. Rác hợp lệ giữa kênh (cost=10, width=0.12m)
    r1, _ = reg.observe_trash(
        2.0, 0.0, 1.0, track_id=1, width_m=0.12, size_valid=True, costmap_val=10, heatmap=heatmap
    )
    assert r1.state == TRASH_PENDING
    assert r1.approach_zone() == APPROACH_OPEN_WATER

    # 2. Rác gần vùng đệm bờ (cost=160) -> vẫn vớt được nhưng gắn vùng CAUTION
    r2, _ = reg.observe_trash(
        4.0, 1.4, 1.1, track_id=2, width_m=0.10, size_valid=True, costmap_val=160, heatmap=heatmap
    )
    assert r2.state == TRASH_PENDING
    assert r2.approach_zone() == APPROACH_CAUTION_NEAR_BANK

    # 3. Rác kẹt hẳn trên bờ cạn (cost=254 >= 253) -> bỏ qua tránh mắc cạn
    r3, _ = reg.observe_trash(
        6.0, 1.98, 1.2, track_id=3, width_m=0.10, size_valid=True, costmap_val=254, heatmap=heatmap
    )
    assert r3.state == TRASH_IGNORED_NEAR_BANK
    assert r3.approach_zone() == APPROACH_LETHAL_BANK

    # 4. Rác quá khổ (cành cây/thùng xốp to 0.40m > 0.18m) -> chuyển thành vật cản cần né!
    r4, _ = reg.observe_trash(
        8.0, -0.2, 1.3, track_id=4, width_m=0.40, size_valid=True, costmap_val=0, heatmap=heatmap
    )
    assert r4.state == TRASH_OVERSIZED_OBSTACLE

    uids, pts = reg.get_stage2_targets()
    assert uids == [r1.trash_uid, r2.trash_uid]
    assert len(pts) == 2
    assert [o.trash_uid for o in reg.get_oversized_obstacles()] == [r4.trash_uid]
    # Rác quá khổ không tính vào tần suất rác vớt được của Sổ 2
    assert heatmap.total_unique_trash_logged() == 3


def test_bow_capture_and_360_scan_reconciliation() -> None:
    reg = ActiveTrashRegistry()

    # Phát hiện 3 mảnh rác tại t = 5.0s
    r1, _ = reg.observe_trash(1.25, 0.02, timestamp_sec=5.0, track_id=10)
    r2, _ = reg.observe_trash(2.20, 0.30, timestamp_sec=5.0, track_id=11)
    r3, _ = reg.observe_trash(2.50, -0.40, timestamp_sec=5.0, track_id=12)

    # Tàu tiến tới (1.0, 0.0, yaw=0.0) -> r1 nằm ở x_base=0.25m, y_base=0.02m (lọt rổ mũi tàu!)
    captured = reg.check_bow_capture((1.0, 0.0, 0.0), timestamp_sec=7.0)
    assert captured == [r1.trash_uid]
    assert r1.state == TRASH_COLLECTED

    # Sau khi vớt r2, tàu dừng tại (2.2, 0.3) từ t_scan = 12.0s để quét 360 độ:
    # Trong lúc quét (t = 13.5s), camera KHÔNG thấy r2 nữa nhưng VẪN thấy r3 (và phát hiện thêm r4!)
    reg.observe_trash(2.52, -0.38, timestamp_sec=13.5, track_id=12)
    r4, is_new4 = reg.observe_trash(1.90, 0.85, timestamp_sec=14.0, track_id=15)
    assert is_new4 is True

    closed = reg.reconcile_after_360_scan(
        scan_start_sec=12.0,
        robot_xy=(2.2, 0.3),
        scan_radius_m=4.0,
    )
    assert closed == [r2.trash_uid]
    assert r2.state == TRASH_COLLECTED

    # Còn lại đúng r3 và r4 để gọi IACO Stage 2 vớt tiếp tại chỗ!
    rem_uids, _ = reg.get_stage2_targets()
    assert rem_uids == [r3.trash_uid, r4.trash_uid]


def test_heatmap_json_persistence_and_iaco_stage1_stage2_integration(tmp_path: Path) -> None:
    reg = ActiveTrashRegistry()
    heatmap = TrashHotspotHeatmap(cell_size_m=1.5)

    # Giả lập dữ liệu thu được sau Pha 1 (C* Coverage): 4 ổ rác với tần suất khác nhau
    samples = [
        (2.0, 0.5, 1.0),
        (2.2, 0.4, 2.0),
        (2.1, 0.6, 3.0),  # Ô 1: W = 3
        (8.0, -0.8, 5.0),
        (8.2, -0.7, 6.0),  # Ô 2: W = 2
        (14.0, 0.9, 9.0),  # Ô 3: W = 1
        (20.0, -0.3, 12.0),
        (20.2, -0.2, 13.0),
        (19.9, -0.4, 14.0),
        (20.1, -0.1, 15.0),  # Ô 4: W = 4
    ]
    for idx, (x, y, t) in enumerate(samples):
        # Đẩy trực tiếp các mảnh độc lập cách xa hoặc qua record_unique_trash
        heatmap.record_unique_trash(x, y, t)
        if idx < 4:
            reg.observe_trash(x + idx * 0.5, y, timestamp_sec=t, track_id=100 + idx)

    json_file = tmp_path / "trash_heatmap.json"
    heatmap.save_json(json_file)
    reloaded = TrashHotspotHeatmap.load_json(json_file)

    pts_s1, weights_s1 = reloaded.export_for_stage1(min_frequency=1)
    assert len(pts_s1) == 4
    assert sorted(int(round(w)) for w in weights_s1) == [1, 2, 3, 4]

    # Tích hợp trực tiếp vào IACO Stage 1
    tour_s1 = solve_stage1_closed_tour(
        pts_s1, weights=weights_s1, start_xy=(0.0, 0.0), params=stage1_default_params(seed=1)
    )
    assert len(tour_s1.order) == 4

    # Tích hợp trực tiếp Sổ 1 vào IACO Stage 2
    uids_s2, pts_s2 = reg.get_stage2_targets()
    assert len(pts_s2) >= 3
    path_s2 = solve_stage2_open_path(
        (0.0, 0.0, 0.0), pts_s2, params=stage2_default_params(seed=1)
    )
    ordered_uids = [uids_s2[idx] for idx in path_s2.order]
    assert sorted(ordered_uids) == sorted(uids_s2)


def test_heatmap_merge_from_weighted_centroid_and_timestamp_cap() -> None:
    base_hm = TrashHotspotHeatmap(cell_size_m=1.0, origin_xy=(0.0, 0.0), max_timestamps_per_cell=4)
    base_hm.record_unique_trash(1.20, 0.40, timestamp_sec=10.0)
    base_hm.record_unique_trash(1.20, 0.40, timestamp_sec=20.0)  # w1=2, tâm=(1.20, 0.40)

    loaded_hm = TrashHotspotHeatmap(cell_size_m=1.0, origin_xy=(-2.0, -2.0), max_timestamps_per_cell=10)
    # 3 mẫu rơi vào cùng ô (1, 0) của base_hm tại tâm (1.70, 0.90) với mốc thời gian xen kẽ
    loaded_hm.record_unique_trash(1.70, 0.90, timestamp_sec=5.0)
    loaded_hm.record_unique_trash(1.70, 0.90, timestamp_sec=15.0)
    loaded_hm.record_unique_trash(1.70, 0.90, timestamp_sec=25.0)
    # 1 mẫu ở ô hoàn toàn mới (4, -1)
    loaded_hm.record_unique_trash(4.30, -0.50, timestamp_sec=30.0)

    merged_count = base_hm.merge_from(loaded_hm)
    assert merged_count == 4
    assert base_hm.total_unique_trash_logged() == 6

    cell_overlap = base_hm.cells[(1, 0)]
    assert cell_overlap.frequency_w == 5
    # Tâm trọng số gộp: (2*1.20 + 3*1.70)/5 = 1.50; (2*0.40 + 3*0.90)/5 = 0.70
    assert math.isclose(cell_overlap.hotspot_x, 1.50, abs_tol=1.0e-9)
    assert math.isclose(cell_overlap.hotspot_y, 0.70, abs_tol=1.0e-9)
    assert math.isclose(cell_overlap.first_seen_sec, 5.0, abs_tol=1.0e-9)
    assert math.isclose(cell_overlap.last_seen_sec, 25.0, abs_tol=1.0e-9)
    # 5 mốc [5, 10, 15, 20, 25] được sắp xếp tăng dần và cắt giữ 4 mốc mới nhất
    assert cell_overlap.timestamps == [10.0, 15.0, 20.0, 25.0]

    cell_new = base_hm.cells[(4, -1)]
    assert cell_new.frequency_w == 1
    assert math.isclose(cell_new.hotspot_x, 4.30, abs_tol=1.0e-9)
    assert math.isclose(cell_new.hotspot_y, -0.50, abs_tol=1.0e-9)

    assert base_hm.merge_from(TrashHotspotHeatmap(cell_size_m=1.0)) == 0


def test_trash_registry_is_pure_python() -> None:
    pkg_dir = Path(__file__).resolve().parent.parent / "usv_navigation"
    tree = ast.parse((pkg_dir / "trash_registry.py").read_text(encoding="utf-8"))
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imported.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module.split(".")[0])
    assert "numpy" not in imported
    assert "rclpy" not in imported


def test_spatial_unreachable_60s_blocks_new_track_id_and_force_remove_after_scoop() -> None:
    """Kiểm chứng vùng cấm không gian 60s chặn cả track_id mới & force_remove_after_scoop."""
    reg = ActiveTrashRegistry()
    reg.observe_trash(3.0, 1.0, timestamp_sec=10.0, track_id=101)
    reg.mark_unreachable_around((3.0, 1.0), radius_m=0.60, duration_sec=60.0, now_sec=10.0)
    assert reg.get_stage2_targets()[0] == []

    # Camera quay lại thấy đúng chỗ đó với track_id mới tinh (999) ở t=40s -> vẫn bị chặn!
    assert reg.observe_trash(3.15, 1.05, timestamp_sec=40.0, track_id=999) is None
    assert reg.get_stage2_targets()[0] == []

    # Quá 60s (t=71.0s) -> vùng cấm hết hạn, cho phép nhận lại
    res_ok = reg.observe_trash(3.15, 1.05, timestamp_sec=71.0, track_id=999)
    assert res_ok is not None and len(reg.get_stage2_targets()[0]) == 1

    # force_remove_after_scoop xóa luôn bản ghi trùng trong bán kính 0.25 m
    r1 = reg.observe_trash(5.0, 0.0, timestamp_sec=72.0, track_id=201)
    r2 = reg.observe_trash(5.15, 0.05, timestamp_sec=72.1, track_id=202)
    assert r1 is not None and r2 is not None
    removed = reg.force_remove_after_scoop(r1[0].trash_uid, xy=(5.0, 0.0), radius_m=0.25)
    assert removed >= 1
    assert r1[0].trash_uid not in reg.records
    assert r2[0].trash_uid not in reg.records
