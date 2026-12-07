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

    # 1) tâm cọc từ LiDAR, chỉ giữ vòng quét có scan_stamp thuộc đoạn
    cen = scan_centers(log.lidar, calib["pole_radius"])
    stamps = log.lidar["scan_stamp"][cen["scan_id"]]
    m = (stamps >= t0) & (stamps <= t1)
    pids = cen["pole_id"][m].astype(int)

    # 2) phát hiện camera, chỉ giữ khung có t_meas thuộc đoạn
    cam = log.camera
    mc = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cpids = cam["pole_id"][mc].astype(int)
    uv_all = np.column_stack([cam["u"][mc], cam["v"][mc]])

    # chỉ giữ cọc có ở cả hai nguồn, sắp theo pole_id tăng dần
    common = np.intersect1d(np.unique(pids), np.unique(cpids))
    c_L, uv_cam = [], []
    for p in common:
        c_L.append(cen["c_L"][m][pids == p].mean(axis=0))     # trung bình theo từng cọc
        uv_cam.append(uv_all[cpids == p].mean(axis=0))
    c_L = np.asarray(c_L, float)
    uv_cam = np.asarray(uv_cam, float)

    # 3) {L} → {C} bằng calib hiện tại, 4) chiếu lên ảnh
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    p_C = frames.transform(T_C_L, c_L)
    uv_hat, valid = camera.project(calib["K"], p_C)

    keep = valid & np.all(np.isfinite(uv_cam), axis=1)
    return {
        "pole_id": common[keep],
        "Z": p_C[keep, 2],
        "du": uv_hat[keep, 0] - uv_cam[keep, 0],   # LiDAR − camera
        "dv": uv_hat[keep, 1] - uv_cam[keep, 1],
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
        raise ValueError("classify_offset cần ít nhất 2 khoảng cách Z khác nhau")
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])   # du ≈ a·1 + b·(1/Z)
    (a, b), *_ = np.linalg.lstsq(A, du, rcond=None)
    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)
    if abs(d_m) < 0.01:
        kind = "rotation"        # gần như không có thành phần 1/Z
    elif abs(a) < 1.0:
        kind = "translation"     # gần như không có số hạng hằng số
    else:
        kind = "both"
    return {"a_px": float(a), "b_px_m": float(b),
            "theta_deg": theta_deg, "d_m": d_m, "kind": kind}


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

    T_old = np.asarray(calib["T_B_L"], float)

    def corrected_T(theta_deg: float, d_m: float) -> np.ndarray:
        # quy ước lab (đầu tệp + docs/FRAMES.md): xoay thêm θ quanh trục đứng, dịch thêm d theo +y của {B}
        return frames.make_T(frames.rot_z(np.radians(theta_deg)) @ T_old[:3, :3],
                             T_old[:3, 3] + np.array([0.0, d_m, 0.0]))

    def cost(theta_deg: float, d_m: float) -> float:
        cal = dict(calib)                       # bản sao — không đụng calib gốc
        cal["T_B_L"] = corrected_T(theta_deg, d_m)
        r = pole_residuals(log, cal)
        return float(np.sqrt(np.mean(r["du"] ** 2 + r["dv"] ** 2)))

    def grid_search(thetas, ds):
        best = (np.inf, 0.0, 0.0)
        for th in thetas:
            for d in ds:
                c = cost(th, d)
                if c < best[0]:
                    best = (c, th, d)
        return best

    # lưới thô 31×31 quanh ước lượng của classify_offset
    thetas = np.linspace(init["theta_deg"] - span_deg, init["theta_deg"] + span_deg, 31)
    ds = np.linspace(init["d_m"] - span_m, init["d_m"] + span_m, 31)
    _, th1, d1 = grid_search(thetas, ds)

    # lưới mịn 31×31 quanh điểm tốt nhất, bước bằng 1/10 bước lưới thô
    step_th = (thetas[1] - thetas[0]) / 10.0
    step_d = (ds[1] - ds[0]) / 10.0
    thetas_f = np.linspace(th1 - 15 * step_th, th1 + 15 * step_th, 31)
    ds_f = np.linspace(d1 - 15 * step_d, d1 + 15 * step_d, 31)
    rms_after, th_best, d_best = grid_search(thetas_f, ds_f)

    new = dict(calib)
    new["T_B_L"] = corrected_T(th_best, d_best)
    info = {
        "theta_deg": float(th_best),
        "d_m": float(d_best),
        "rms_before_px": cost(0.0, 0.0),   # RMS với calib khai báo ban đầu (θ = 0, d = 0)
        "rms_after_px": float(rms_after),
    }
    return new, info
