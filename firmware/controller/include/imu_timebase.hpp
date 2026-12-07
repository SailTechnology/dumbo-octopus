#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>

/* Relative sensor-tick/ESP32 clock fit. Motion is irrelevant to this fit.
 * Samples use FIFO SPI-transfer completion, not analog aperture timestamps.
 * Per-frame processing time is exported separately as a diagnostic control.
 * Caller freezes the applied scale for every navigation/calibration session. */
class ImuTimebase {
public:
    static constexpr unsigned int capacity = 121;
    static constexpr uint64_t spacing_us = 250000;
    void clear() { next = count = 0; valid = false; scale = 1; rms_us = max_us = span_s = 0; anchor_sensor = 0; anchor_host = 0; }
    bool observe(uint64_t sensor_us, uint64_t host_us, uint64_t processed_host_us = 0) {
        if (count) {
            const Point &last = points[(next + capacity - 1)%capacity];
            if (sensor_us < last.sensor || host_us < last.host) clear();
            else if (sensor_us - last.sensor < spacing_us) return false;
        }
        points[next] = {sensor_us, host_us, processed_host_us};
        next = (next + 1)%capacity;
        if (count < capacity) ++count;
        valid = false;
        if (count < 2) return true;
        const unsigned int first = count == capacity ? next : 0;
        const Point origin = points[first];
        double mx = 0, my = 0;
        for (unsigned int i = 0; i < count; ++i) {
            const Point &p = points[(first+i)%capacity];
            mx += double(p.sensor-origin.sensor); my += double(p.host-origin.host);
        }
        mx /= count; my /= count;
        double xx = 0, xy = 0;
        for (unsigned int i = 0; i < count; ++i) {
            const Point &p = points[(first+i)%capacity];
            const double x = double(p.sensor-origin.sensor)-mx;
            const double y = double(p.host-origin.host)-my;
            xx += x*x; xy += x*y;
        }
        if (xx <= 0) return true;
        scale = xy/xx;
        anchor_sensor = origin.sensor;
        anchor_host = double(origin.host) + my - scale*mx;
        double square = 0; max_us = 0;
        for (unsigned int i = 0; i < count; ++i) {
            const Point &p = points[(first+i)%capacity];
            const double e = double(p.host-origin.host)-my-scale*(double(p.sensor-origin.sensor)-mx);
            square += e*e; max_us = std::max(max_us, std::fabs(e));
        }
        rms_us = std::sqrt(square/count);
        span_s = double(points[(next+capacity-1)%capacity].sensor-origin.sensor)*1e-6;
        valid = count == capacity && span_s >= 30 && std::isfinite(scale) &&
                scale >= .95 && scale <= 1.05 && rms_us <= 2000 && max_us <= 6000;
        return true;
    }
    bool ready() const { return valid; }
    double estimatedScale() const { return scale; }
    double relativeRateHz() const { return 800/scale; }
    double residualRmsUs() const { return rms_us; }
    double residualMaxUs() const { return max_us; }
    double windowSeconds() const { return span_s; }
    unsigned int pointCount() const { return count; }
    // Affine mapping to ESP32 monotonic time. This estimates FIFO read time,
    // NOT the analog aperture; fit residual excludes fixed sensor/group delay.
    double mapToHostUs(uint64_t sensor_us) const {
        return anchor_host + scale*(double(sensor_us)-double(anchor_sensor));
    }
    // Chronological copies for read-only diagnostics. Exporting a prefix does
    // not change the fit, ring position or readiness.
    unsigned int copyObservations(uint64_t *sensor_us, uint64_t *host_us,
                                  unsigned int limit, uint64_t *processed_host_us = nullptr) const {
        if (!sensor_us || !host_us || !limit) return 0;
        const unsigned int amount = std::min(count, limit);
        const unsigned int first = count == capacity ? next : 0;
        for (unsigned int i = 0; i < amount; ++i) {
            const Point &p = points[(first+i)%capacity];
            sensor_us[i] = p.sensor;
            host_us[i] = p.host;
            if (processed_host_us) processed_host_us[i] = p.processed_host;
        }
        return amount;
    }
private:
    struct Point { uint64_t sensor, host, processed_host; };
    Point points[capacity] = {};
    unsigned int next = 0, count = 0;
    bool valid = false;
    double scale = 1, rms_us = 0, max_us = 0, span_s = 0;
    uint64_t anchor_sensor = 0;
    double anchor_host = 0;
};

inline bool imu_timebase_selftest() {
    ImuTimebase t;
    constexpr double scale = 1.0081543008;
    for (unsigned int i = 0; i <= 150; ++i) {
        const uint64_t raw = 1000000 + uint64_t(i)*250000;
        const uint64_t host = uint64_t(std::llround(2000000 + i*250000*scale + 100*std::sin(i*.13)));
        t.observe(raw, host, host + 500);
        if (i < 120 && t.ready()) return false;
    }
    if (!t.ready() || std::fabs(t.estimatedScale()-scale) > 5e-6 ||
        std::fabs(t.mapToHostUs(38500000) - (2000000+37500000*scale)) > 100) return false;
    uint64_t sensor[3], host[3], processed[3];
    const double before_copy = t.estimatedScale();
    if (t.copyObservations(sensor, host, 3, processed) != 3 || processed[0]-host[0] != 500 || sensor[0] != 8500000 ||
        sensor[2] != 9000000 || host[2] <= host[0] ||
        !t.ready() || t.estimatedScale() != before_copy ||
        t.copyObservations(nullptr, host, 3) != 0 ||
        t.copyObservations(sensor, host, 0) != 0) return false;
    t.clear();
    if (t.copyObservations(sensor, host, 3) != 0) return false;
    for (unsigned int i = 0; i <= 120; ++i)
        t.observe(uint64_t(i)*250000, uint64_t(i)*300000);
    if (t.ready()) return false;
    t.clear();
    for (unsigned int i = 0; i <= 120; ++i)
        t.observe(uint64_t(i)*250000, uint64_t(i)*250000 + (i == 110 ? 20000 : 0));
    if (t.ready()) return false;
    t.observe(1, 1);
    return !t.ready() && t.pointCount() == 1;
}
