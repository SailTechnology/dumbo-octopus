// Display samples only. Full numerical outputs remain in the service logs.
export const MAX_TRACE_POINTS = 6000;

function extendBounds(bounds, x, y) {
  if (!bounds) {
    bounds = {xmin:Math.floor(x/20)*20, xmax:Math.floor(x/20)*20+20,
      ymin:Math.floor(y/20)*20, ymax:Math.floor(y/20)*20+20};
  }
  bounds.xmin = Math.min(bounds.xmin, Math.floor(x/20)*20);
  bounds.xmax = Math.max(bounds.xmax, Math.ceil(x/20)*20);
  bounds.ymin = Math.min(bounds.ymin, Math.floor(y/20)*20);
  bounds.ymax = Math.max(bounds.ymax, Math.ceil(y/20)*20);
  return bounds;
}

export class TraceHistory {
  constructor(xkey, ykey, limit=MAX_TRACE_POINTS) {
    if (!Number.isInteger(limit) || limit < 2) throw new RangeError('trace limit must be at least 2');
    this.xkey = xkey;
    this.ykey = ykey;
    this.limit = limit;
    this.revision = 0;
    this.clear();
  }

  clear() {
    this.points = [];
    this.bounds = null;
    this.count = 0;
    this.stride = 1;
    this.lastTime = null;
    this.lastKind = null;
    this.lastColor = null;
    this.broken = true;
    this.segment = 0;
    this.revision++;
  }

  observe(point) {
    if (!point || ![point.t, point[this.xkey], point[this.ykey]].every(Number.isFinite)) {
      this.broken = true;
      return false;
    }
    // Remember transitions even if no new position/pressure timestamp arrived.
    if (point.breakBefore || point.kind !== this.lastKind || point.color !== this.lastColor) this.broken = true;
    this.lastKind = point.kind;
    this.lastColor = point.color;
    if (this.lastTime !== null && point.t <= this.lastTime) {
      if (point.t < this.lastTime) this.broken = true;
      return false;
    }
    this.lastTime = point.t;
    if (this.broken) this.segment++;
    this.broken = false;
    // Extend once per incoming sample, before thinning; omitted extrema still
    // contribute to the session bounds. Timer-only draws never rescan history.
    this.bounds = extendBounds(this.bounds, point[this.xkey], point[this.ykey]);
    const sample = {...point, index:this.count++, segment:this.segment};

    // Keep a uniform ordinal grid over the WHOLE session, plus the newest tail.
    // When full, double its stride. This never degenerates into a recent-only
    // rolling window, and both the first and latest sample always survive.
    const tail = this.points.at(-1);
    if (tail && tail.index % this.stride !== 0) this.points.pop();
    while (this.points.length >= this.limit) {
      this.stride *= 2;
      this.points = this.points.filter(p => p.index % this.stride === 0);
      for (let i=0; i<this.points.length; i++) {
        this.points[i].breakBefore = i === 0 || this.points[i-1].segment !== this.points[i].segment;
      }
    }
    // A gap or qualification transition can itself be thinned out. Segment
    // identity preserves that break even if both surviving points are blue.
    sample.breakBefore = !this.points.length || this.points.at(-1).segment !== sample.segment;
    this.points.push(sample);
    this.revision++;
    return true;
  }
}
