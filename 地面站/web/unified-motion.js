/* Archived R66 A/B gait kinematics. This previews mechanical joint angles,
 * not the force allocator or hydrodynamic response. */
(function(root) {
  'use strict';
  const DEG = Math.PI / 180;
  function angles(q, phase) {
    const out = [0, 0, 0, 0];
    for (let side = 0; side < 2; side++) {
      const sign = side ? -1 : 1;
      const p = phase + (q[1] + sign * q[3]) * Math.sin(phase);
      const a = p + q[9] * DEG + q[4] * Math.sin(2 * phase);
      const b = p + q[2] * Math.sin(2 * phase);
      out[2 * side] = q[5] - sign * q[6] + sign * (q[8] - sign * q[11]) * Math.cos(a);
      out[2 * side + 1] = sign * q[7] + sign * q[10] * Math.sin(b);
    }
    return out;
  }
  function seed(config) {
    return [Math.min(0.87, Math.max(0.05, config.unified_frequency_max_hz || 0.87)),
      0, 0, 0, 0, 0, 0, 0, 45, -30, 40, 0];
  }
  const value = {angles, seed};
  root.UnifiedMotion = value;
  if (typeof module !== 'undefined') module.exports = value;
})(typeof window === 'undefined' ? globalThis : window);
