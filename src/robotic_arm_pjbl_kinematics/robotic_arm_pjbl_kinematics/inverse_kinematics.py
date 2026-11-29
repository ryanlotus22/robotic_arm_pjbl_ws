"""
Inverse kinematics numerik: posisi TCP (+ pitch gripper, opsional) -> sudut joint.

Metode damped least squares (Levenberg-Marquardt) dengan Jacobian numerik. Sudut
selalu dijaga di dalam batas joint; joint yang sudah mentok di batas dibekukan
selama langkah itu. Tebakan awal sudut base dihitung secara geometris (lengan ini
punya joint base vertikal dan joint shoulder/elbow/wrist yang sejajar), sisanya
acak tetapi deterministik: hasil selalu sama untuk input yang sama.
"""

# =============================================================================
# CATATAN UNTUK YANG INGIN MENGUBAH
# -----------------------------------------------------------------------------
# Cara kerja singkat:
#   1. Tebak sudut awal q0 (dari q_seed, atau acak + sudut base geometris).
#   2. Hitung error = target - posisi TCP hasil forward kinematics.
#   3. Hitung Jacobian J (seberapa besar TCP bergeser jika tiap joint diputar).
#   4. Perbaiki sudut: q = q + dq, dengan dq dari damped least squares.
#   5. Ulangi sampai error < toleransi, atau iterasi habis.
#   6. Jika gagal, ulangi dari tebakan awal lain (sebanyak `attempts`).
#
# Parameter yang paling sering diubah (lihat tanda "BISA DIUBAH"):
#   PITCH_WEIGHT, MAX_STEP (di bawah), serta argumen inverse_kinematics():
#   tol_position, tol_pitch, max_iterations, attempts, rng_seed, damping.
# =============================================================================

from dataclasses import dataclass

import numpy as np

from .forward_kinematics import forward_kinematics, joint_frames, tcp_pitch

# --- BISA DIUBAH -------------------------------------------------------------
# PITCH_WEIGHT: bobot error pitch dibanding error posisi.
#   Lebih besar -> IK lebih mementingkan sudut gripper tepat.
#   Lebih kecil -> IK lebih mementingkan posisi tepat.
#   0.1 artinya error pitch 1 rad dianggap setara error posisi 0.1 m (10 cm).
# MAX_STEP: perubahan sudut maksimum per iterasi (rad).
#   Lebih kecil -> lebih stabil tetapi butuh lebih banyak iterasi.
PITCH_WEIGHT = 0.1  # meter per radian: menyetarakan error pitch dengan error posisi
MAX_STEP = 0.5      # rad, perubahan sudut maksimum per iterasi
# -----------------------------------------------------------------------------


@dataclass(frozen=True, eq=False)
class IKResult:
    """Hasil inverse kinematics."""

    q: np.ndarray          # sudut joint (rad)
    success: bool          # True jika error posisi dan pitch di bawah toleransi
    position_error: float  # jarak TCP ke target (m)
    pitch_error: float     # selisih pitch (rad), 0 jika pitch tidak diminta
    iterations: int        # total iterasi dari semua percobaan


def wrap_angle(angle):
    """Bungkus sudut ke rentang [-pi, pi)."""
    # contoh: 270 derajat -> -90 derajat (dalam radian)
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def base_angle_candidates(chain, target):
    """
    Sudut joint pertama (base) yang membuat bidang gerak lengan melewati target.

    Berlaku untuk lengan dengan joint pertama tegak lurus terhadap joint-joint lain
    yang saling sejajar. Karena joint sejajar tidak mengubah jarak TCP sepanjang
    sumbunya, syaratnya cukup satu persamaan: a(base) . (target - p_base) = d.
    Mengembalikan 0-2 sudut di dalam batas joint (list kosong jika tidak berlaku).
    """
    # arah sumbu tiap joint saat semua sudut = 0, dinyatakan di frame base_link
    frames = joint_frames(chain, np.zeros(len(chain.joints)))
    axes = [T[:3, :3] @ joint.axis for T, joint in zip(frames, chain.joints)]
    # syarat 1: sumbu base harus tegak lurus sumbu shoulder
    if len(axes) < 2 or abs(axes[0] @ axes[1]) > 1e-6:
        return []
    # syarat 2: sumbu shoulder, elbow, wrist harus sejajar
    if any(np.linalg.norm(np.cross(a, axes[1])) > 1e-6 for a in axes[2:]):
        return []
    base_axis, plane_normal = axes[0], axes[1]
    p_base = frames[0][:3, 3]
    # d = jarak (offset) bidang gerak lengan dari sumbu base saat base = 0
    d = plane_normal @ (frames[-1][:3, 3] - p_base)
    # posisi target relatif ke base, diproyeksikan ke bidang horizontal
    u = np.asarray(target, dtype=float) - p_base
    ux, uy = u @ plane_normal, u @ np.cross(base_axis, plane_normal)
    r = np.hypot(ux, uy)
    if r <= abs(d):
        return []  # target terlalu dekat sumbu base, tidak ada solusi geometris
    phi, delta = np.arctan2(uy, ux), np.arccos(d / r)
    lower, upper = chain.joints[0].lower, chain.joints[0].upper
    candidates = []
    # ada dua kemungkinan sudut base (lengan menghadap target, atau berbalik)
    for theta in (phi + delta, phi - delta):
        if np.isfinite(lower):
            theta = lower + (theta - lower) % (2.0 * np.pi)  # geser ke >= batas bawah
        else:
            theta = wrap_angle(theta)
        if theta <= upper + 1e-9:  # simpan hanya yang masih di dalam batas atas
            candidates.append(min(theta, upper))
    return candidates


def _residual(chain, q, target, pitch):
    # error yang ingin dibuat nol: [dx, dy, dz] (+ error pitch berbobot jika diminta)
    T = forward_kinematics(chain, q)
    r = target - T[:3, 3]
    if pitch is None:
        return r
    return np.append(r, PITCH_WEIGHT * wrap_angle(pitch - tcp_pitch(T)))


def _jacobian(chain, q, target, pitch, h=1e-6):
    """Turunan residual terhadap q dengan beda pusat."""
    # h = besar putaran kecil (rad) untuk turunan numerik
    J = np.empty((3 if pitch is None else 4, len(q)))
    for i in range(len(q)):
        # putar joint ke-i sedikit ke + dan ke -, lihat perubahan error-nya
        dq = np.zeros(len(q))
        dq[i] = h
        diff = _residual(chain, q + dq, target, pitch) - _residual(chain, q - dq, target, pitch)
        if pitch is not None:
            # cegah lompatan +-pi pada selisih sudut pitch
            diff[3] = PITCH_WEIGHT * wrap_angle(diff[3] / PITCH_WEIGHT)
        J[:, i] = diff / (2.0 * h)
    return J


def _step(chain, q, J, r, damping):
    """Langkah damped least squares; joint yang mentok di batas dibekukan."""
    free = np.ones(len(q), dtype=bool)  # True = joint boleh digerakkan pada langkah ini
    while free.any():
        Jf = J[:, free]
        dq = np.zeros(len(q))
        # minimalkan |r + J dq|^2 + damping^2 |dq|^2
        dq[free] = -Jf.T @ np.linalg.solve(Jf @ Jf.T + damping ** 2 * np.eye(len(r)), r)
        # joint yang sudah di batas dan ingin keluar batas -> dibekukan
        blocked = free & (((q <= chain.lower) & (dq < 0)) | ((q >= chain.upper) & (dq > 0)))
        if not blocked.any():
            # batasi besar langkah agar tidak melompat terlalu jauh
            norm = np.linalg.norm(dq)
            return dq * (MAX_STEP / norm) if norm > MAX_STEP else dq
        free &= ~blocked  # hitung ulang tanpa joint yang dibekukan
    return np.zeros(len(q))


def _errors(r, pitch):
    # ubah residual menjadi error posisi (m) dan error pitch (rad, tanpa bobot)
    position_error = float(np.linalg.norm(r[:3]))
    pitch_error = 0.0 if pitch is None else float(abs(r[3]) / PITCH_WEIGHT)
    return position_error, pitch_error


def _solve_from(chain, q0, target, pitch, tol_position, tol_pitch, max_iterations, damping):
    # satu percobaan IK dari tebakan awal q0
    q = chain.clip(np.array(q0, dtype=float))
    for step in range(max_iterations + 1):
        r = _residual(chain, q, target, pitch)
        position_error, pitch_error = _errors(r, pitch)
        success = position_error <= tol_position and pitch_error <= tol_pitch
        if success or step == max_iterations:
            break
        # perbarui sudut lalu jaga tetap di dalam batas joint
        q_next = chain.clip(q + _step(chain, q, _jacobian(chain, q, target, pitch), r, damping))
        if np.allclose(q_next, q, rtol=0.0, atol=1e-12):
            break  # tidak bisa bergerak lagi (minimum lokal di batas joint)
        q = q_next
    return IKResult(q, success, position_error, pitch_error, step)


# --- BISA DIUBAH: nilai default argumen di bawah ini -------------------------
# tol_position   : toleransi posisi (m). 1e-4 = 0.1 mm.
# tol_pitch      : toleransi pitch (rad). np.radians(0.1) = 0.1 derajat.
# max_iterations : iterasi maksimum per percobaan.
# attempts       : jumlah percobaan dari tebakan awal berbeda.
#                  Lebih banyak -> peluang berhasil lebih besar, tetapi lebih lambat.
# rng_seed       : seed angka acak; ganti untuk mendapat tebakan acak berbeda.
# damping        : redaman. Lebih besar -> lebih stabil dekat singularitas,
#                  tetapi konvergensi lebih lambat.
# -----------------------------------------------------------------------------
def inverse_kinematics(chain, target, pitch=None, q_seed=None, *, tol_position=1e-4,
                       tol_pitch=np.radians(0.1), max_iterations=100, attempts=20,
                       rng_seed=0, damping=1e-2):
    """
    Cari sudut joint agar TCP berada di target.

    target   : posisi TCP [x, y, z] (m) di frame base_link.
    pitch    : sudut pitch gripper (rad, lihat tcp_pitch); None = bebas.
    q_seed   : tebakan awal sudut (rad), misalnya posisi joint saat ini. Percobaan
               pertama dimulai dari sini, sehingga solusi terdekat ditemukan lebih dulu.
    attempts : jumlah percobaan maksimum; pakai 1 bila hanya ingin solusi dekat q_seed.

    Mengembalikan IKResult; periksa result.success sebelum sudutnya dipakai.
    """
    target = np.asarray(target, dtype=float)
    # rentang tebakan acak = batas joint (joint tanpa batas pakai -pi..pi)
    low = np.where(np.isfinite(chain.lower), chain.lower, -np.pi)
    high = np.where(np.isfinite(chain.upper), chain.upper, np.pi)
    bases = base_angle_candidates(chain, target)
    rng = np.random.default_rng(rng_seed)
    best, best_score, total = None, np.inf, 0
    for attempt in range(attempts):
        if attempt == 0 and q_seed is not None:
            q0 = q_seed  # percobaan pertama: mulai dari posisi yang diberikan
        else:
            q0 = rng.uniform(low, high)  # percobaan lain: tebakan acak
            if bases:
                q0[0] = bases[attempt % len(bases)]  # sudut base dari hitungan geometris
        result = _solve_from(chain, q0, target, pitch, tol_position, tol_pitch,
                             max_iterations, damping)
        total += result.iterations
        # simpan hasil terbaik (error paling kecil), berhenti jika sudah berhasil
        score = result.position_error + PITCH_WEIGHT * result.pitch_error
        if score < best_score:
            best, best_score = result, score
        if result.success:
            break
    return IKResult(best.q, best.success, best.position_error, best.pitch_error, total)
