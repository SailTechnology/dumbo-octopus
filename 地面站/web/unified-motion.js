/* Archived R66 A/B gait kinematics. This previews mechanical joint angles,
 * not the force allocator or hydrodynamic response. */
(function(root) {
  'use strict';
  const DEG = Math.PI / 180;
  function strokeRatio(q, warp, limit) {
    if (!(limit > 1)) return 1;
    const yaw = Math.min(1, Math.max(0, (Math.abs(q[5]) - 3.75) / 2.25));
    const strength = Math.min(1, Math.abs(warp) / .12, Math.abs(q[1]) / .12 + yaw);
    const base = 1 + Math.abs(warp);
    return Math.min(1 + (limit - 1) * strength, 2 * base / (base + 2 * Math.abs(q[4])));
  }
  function angles(q, phase, limit = 1) {
    const out = [0, 0, 0, 0];
    for (let side = 0; side < 2; side++) {
      const sign = side ? -1 : 1;
      const warp = q[1] + sign * q[3], p = phase + warp * Math.sin(phase);
      let b = p + q[2] * Math.sin(2 * phase);
      const ratio = strokeRatio(q, warp, limit);
      if (ratio > 1) {
        const k = Math.sign(warp) * (ratio - 1) / (ratio + 1);
        b += 2 * Math.atan2(k * Math.sin(b), 1 - k * Math.cos(b));
      }
      const a = limit > 1 ? b + q[9] * DEG : p + q[9] * DEG + q[4] * Math.sin(2 * phase);
      out[2 * side] = q[5] - sign * q[6] + sign * (q[8] - sign * q[11]) * Math.cos(a);
      out[2 * side + 1] = sign * q[7] + sign * q[10] * Math.sin(b);
    }
    return out;
  }
  function seed(config) {
    return [Math.min(0.87, Math.max(0.05, config.unified_frequency_max_hz || 0.87)),
      0, 0, 0, 0, 0, 0, 0, 45, -30, 40, 0];
  }
  const value = {angles, seed, strokeRatio};
  root.UnifiedMotion = value;
  if (typeof module !== 'undefined') module.exports = value;
})(typeof window === 'undefined' ? globalThis : window);
