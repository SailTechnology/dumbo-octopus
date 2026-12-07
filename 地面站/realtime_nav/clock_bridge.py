import math

class ClockBridgeError(ValueError):
    pass

class ClockBridge:
    """Latest HTTP snapshot bound, conditional on stable clock rate after observation."""
    def __init__(self):
        self.valid = False
        self._failed = False
        self.boot_id = None
        self._last_board = self._last_response = None

    def observe(self, board_now_us, host_request_s, host_response_s, boot_id):
        try:
            if self._failed: raise ClockBridgeError('bridge invalidated; create a new bridge')
            if boot_id is None or type(board_now_us) is not int or board_now_us < 0:
                raise ClockBridgeError('invalid board clock or boot')
            if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in (host_request_s, host_response_s)) or host_response_s < host_request_s:
                raise ClockBridgeError('invalid host interval')
            if self.boot_id is not None and boot_id != self.boot_id:
                raise ClockBridgeError('boot changed; create a new bridge')
            if self._last_board is not None and (board_now_us < self._last_board or host_request_s < self._last_response):
                raise ClockBridgeError('clock reversed or overlapping observation')
            self.boot_id = boot_id
            self._last_board, self._last_response = board_now_us, host_response_s
            self._low = board_now_us - host_response_s * 1e6
            self._high = board_now_us - host_request_s * 1e6
            self.valid = True
        except (ValueError, TypeError):
            self.valid = False
            self._failed = True
            raise

    def now(self, host_s, max_observation_age_s=None):
        if not self.valid: raise ClockBridgeError('clock bridge invalid')
        if isinstance(host_s, bool) or not isinstance(host_s, (int,float)) or not math.isfinite(host_s) or host_s < self._last_response:
            raise ClockBridgeError('host time precedes latest response or invalid')
        if max_observation_age_s is not None:
            if isinstance(max_observation_age_s, bool) or not isinstance(max_observation_age_s, (int, float)) or not math.isfinite(max_observation_age_s) or max_observation_age_s < 0:
                raise ClockBridgeError('invalid maximum observation age')
            if host_s - self._last_response > max_observation_age_s:
                raise ClockBridgeError('clock observation stale')
        low, high = host_s * 1e6 + self._low, host_s * 1e6 + self._high
        return {'lower_us': low, 'upper_us': high, 'mid_us': (low+high)/2,
                'uncertainty_us': (high-low)/2, 'observation_age_s': host_s-self._last_response,
                'assumption': 'constant clock rate since snapshot; drift not bounded'}


