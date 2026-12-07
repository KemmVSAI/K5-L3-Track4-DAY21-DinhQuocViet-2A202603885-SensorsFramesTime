"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)

    # 1. Tâm cọc từ LiDAR: giữ các vòng quét có scan_stamp thuộc đoạn, trung bình theo pole_id
    cen = scan_centers(log.lidar, calib["pole_radius"])
    m_l = (log.lidar["scan_stamp"][cen["scan_id"]] >= t0) & (log.lidar["scan_stamp"][cen["scan_id"]] <= t1)
    lidar_mean = {}
    for pid in np.unique(cen["pole_id"][m_l]):
        rows = cen["c_L"][m_l & (cen["pole_id"] == pid)]
        lidar_mean[int(pid)] = rows.mean(axis=0)

    # 2. Vị trí cọc trên ảnh từ camera: t_meas thuộc đoạn, trung bình theo pole_id
    cam = log.camera
    m_c = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cam_mean = {}
    for pid in np.unique(cam["pole_id"][m_c]):
        rows = m_c & (cam["pole_id"] == pid)
        cam_mean[int(pid)] = np.array([cam["u"][rows].mean(), cam["v"][rows].mean()])

    # 3+4. Ghép theo cọc có ở cả hai nguồn, đưa sang {C} rồi chiếu lên ảnh
    ids = sorted(set(lidar_mean) & set(cam_mean))
    c_L = np.array([lidar_mean[i] for i in ids])
    uv_cam = np.array([cam_mean[i] for i in ids])
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    p_C = frames.transform(T_C_L, c_L)
    uv, valid = camera.project(calib["K"], p_C)

    keep = np.flatnonzero(valid)
    return {
        "pole_id": np.asarray(ids, int)[keep],
        "Z": p_C[keep, 2],
        "du": uv[keep, 0] - uv_cam[keep, 0],
        "dv": uv[keep, 1] - uv_cam[keep, 1],
        "c_L": c_L[keep],
        "uv_cam": uv_cam[keep],
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, float)
    du = np.asarray(du, float)
    if np.unique(Z).size < 2:
        raise ValueError("cần ít nhất 2 khoảng cách khác nhau để tách xoay khỏi tịnh tiến")
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])
    (a, b), *_ = np.linalg.lstsq(A, du, rcond=None)
    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": theta_deg, "d_m": d_m, "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    if init is None:
        r = pole_residuals(log, calib)
        init = classify_offset(r["Z"], r["du"], calib["K"][0, 0])

    def cost(theta_deg: float, d: float) -> float:
        """RMS pixel khi dựng ᴮT_L với (theta, d) theo quy ước đầu tệp."""
        R_old = np.asarray(calib["T_B_L"], float)[:3, :3]
        t_old = np.asarray(calib["T_B_L"], float)[:3, 3]
        T_B_L = frames.make_T(frames.rot_z(np.radians(theta_deg)) @ R_old, t_old + np.array([0.0, d, 0.0]))
        res = pole_residuals(log, {**calib, "T_B_L": T_B_L})
        err = np.sum((res["du"] ** 2 + res["dv"] ** 2))
        return float(np.sqrt(err / res["du"].size)) if res["du"].size else float("inf")

    rms_before = cost(0.0, 0.0)

    # Lưới thô 31×31 quanh ước lượng gần đúng của classify_offset
    theta_c, d_c = init["theta_deg"], init["d_m"]
    grid = np.linspace(-span_deg, span_deg, 31)
    grid_d = np.linspace(-span_m, span_m, 31)
    best = None
    for dth, dd in [(t, d) for t in grid for d in grid_d]:
        rms = cost(theta_c + dth, d_c + dd)
        if best is None or rms < best[2]:
            best = (theta_c + dth, d_c + dd, rms)

    # Lưới mịn 31×31 quanh điểm tốt nhất, bước bằng 1/10 bước lưới thô
    step_t, step_d = grid[1] - grid[0], grid_d[1] - grid_d[0]
    fine_t = np.linspace(best[0] - step_t, best[0] + step_t, 31)
    fine_d = np.linspace(best[1] - step_d, best[1] + step_d, 31)
    for dth, dd in [(t, d) for t in fine_t for d in fine_d]:
        rms = cost(dth, dd)
        if rms < best[2]:
            best = (dth, dd, rms)

    theta_deg, d_m, rms_after = best
    R_old = np.asarray(calib["T_B_L"], float)[:3, :3]
    t_old = np.asarray(calib["T_B_L"], float)[:3, 3]
    new = dict(calib)
    new["T_B_L"] = frames.make_T(frames.rot_z(np.radians(theta_deg)) @ R_old, t_old + np.array([0.0, d_m, 0.0]))
    return new, {"theta_deg": float(theta_deg), "d_m": float(d_m),
                 "rms_before_px": float(rms_before), "rms_after_px": float(rms_after)}
