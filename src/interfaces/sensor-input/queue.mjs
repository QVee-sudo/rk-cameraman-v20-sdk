// Arrival-order queue shared by simulated inputs and future hardware adapters.
export class SensorInputQueue {
  constructor({capacity, overflow = 'drop-oldest', retention = 'fifo'}) {
    if (!Number.isSafeInteger(capacity) || capacity < 1) throw new TypeError('capacity must be a positive integer');
    if (!['drop-oldest', 'drop-newest'].includes(overflow)) throw new TypeError('invalid overflow policy');
    if (!['fifo','latest-sample'].includes(retention) || retention === 'latest-sample' && (capacity !== 1 || overflow !== 'drop-oldest')) throw new TypeError('latest-sample requires capacity 1 and drop-oldest');
    this.capacity = capacity;
    this.overflow = overflow;
    this.retention = retention;
    this.newestSample = null;
    this.items = [];
    this.lastTimeMs = -Infinity;
  }

  checkTime(nowMs) {
    if (!Number.isFinite(nowMs) || nowMs < this.lastTimeMs) throw new RangeError('queue time must be finite and monotonic');
    this.lastTimeMs = nowMs;
  }

  expire(nowMs) {
    this.checkTime(nowMs);
    const removed = this.items.filter(item => item.expiresAtMs <= nowMs);
    this.items = this.items.filter(item => item.expiresAtMs > nowMs);
    return removed.map(message => ({message, reason: 'expired-in-queue'}));
  }

  enqueue(message, nowMs) {
    if (!Number.isSafeInteger(message.seq) || message.seq < 1 || !Number.isFinite(message.sampledAtMs) || message.sampledAtMs < 0 || !Number.isFinite(message.receivedAtMs) ||
        !Number.isFinite(message.expiresAtMs) || message.sampledAtMs > message.receivedAtMs ||
        message.receivedAtMs > nowMs || message.expiresAtMs <= message.sampledAtMs) {
      throw new TypeError('invalid measurement timestamps');
    }
    const dropped = this.expire(nowMs);
    if (message.expiresAtMs <= nowMs) return {accepted: false, dropped: [...dropped, {message, reason: 'expired-on-arrival'}]};
    if (this.retention === 'latest-sample' && this.newestSample &&
        (message.sampledAtMs < this.newestSample.time || message.sampledAtMs === this.newestSample.time && message.seq <= this.newestSample.seq)) {
      return {accepted: false, dropped: [...dropped, {message, reason: 'late-on-arrival'}]};
    }
    if (this.items.length === this.capacity) {
      if (this.overflow === 'drop-newest') return {accepted: false, dropped: [...dropped, {message, reason: 'queue-drop-newest'}]};
      dropped.push({message: this.items.shift(), reason: 'queue-drop-oldest'});
    }
    // Ownership transfer: later producer mutations must not rewrite queued data.
    this.items.push(structuredClone(message));
    this.newestSample = {time: message.sampledAtMs, seq: message.seq};
    return {accepted: true, dropped};
  }

  dequeue(nowMs) {
    const dropped = this.expire(nowMs);
    return {message: this.items.shift() ?? null, dropped};
  }

  snapshot() { return structuredClone(this.items); }
}
