// Input freshness/ownership only: no filtering, prediction, pose estimation or truth access.
export class InputStateStore {
  #context;
  #channels;
  #latest = new Map();
  #lastTime = 0;
  #counts = {accepted:0, rejected:{}};

  constructor({sessionId, epoch, channels}) {
    if (!Array.isArray(channels) || !channels.length) throw new TypeError('channels required');
    this.#channels = new Map();
    for (const spec of channels) {
      if (typeof spec.id !== 'string' || !spec.id || this.#channels.has(spec.id) || !Number.isFinite(spec.maxAgeMs) || spec.maxAgeMs <= 0 || typeof spec.validatePayload !== 'function') throw new TypeError('invalid channel specification');
      this.#channels.set(spec.id, {...spec});
    }
    this.#setContext(sessionId, epoch);
  }
  #setContext(sessionId, epoch) {
    if (typeof sessionId !== 'string' || !sessionId || !Number.isSafeInteger(epoch) || epoch < 1) throw new TypeError('invalid session context');
    this.#context = {sessionId, epoch, clockDomain:'simulation-ms'};
  }
  #time(nowMs) {
    if (!Number.isFinite(nowMs) || nowMs < this.#lastTime) throw new RangeError('state clock must be monotonic within an epoch');
    this.#lastTime = nowMs;
  }
  reset({sessionId, epoch}) {
    if (sessionId === this.#context.sessionId && epoch <= this.#context.epoch) throw new RangeError('reset must advance epoch or change sessionId');
    this.#setContext(sessionId, epoch);
    this.#latest.clear(); this.#lastTime = 0; this.#counts = {accepted:0,rejected:{}};
  }
  accept(message, nowMs) {
    const reject = reason => {
      this.#counts.rejected[reason] = (this.#counts.rejected[reason] ?? 0) + 1;
      return {accepted:false,reason};
    };
    if (!message || message.sessionId !== this.#context.sessionId || message.epoch !== this.#context.epoch) return reject('wrong-session-or-epoch');
    // An old callback must not move the new epoch's clock, even if it carries an old nowMs.
    this.#time(nowMs);
    if (message.clockDomain !== this.#context.clockDomain || message.schema !== 'cameraman.sensor-input/1' || message.sourceKind !== 'simulated') return reject('wrong-clock-or-source');
    const spec = this.#channels.get(message.channelId);
    if (!spec) return reject('unknown-channel');
    const times = ['sampledAtMs','reportedAtMs','receivedAtMs','consumedAtMs','expiresAtMs'];
    if (!Number.isSafeInteger(message.seq) || message.seq < 1 || times.some(key => !Number.isFinite(message[key])) ||
        message.sampledAtMs < 0 || message.reportedAtMs < message.sampledAtMs || message.receivedAtMs < message.reportedAtMs ||
        message.consumedAtMs < message.receivedAtMs || message.consumedAtMs > nowMs || message.expiresAtMs <= message.sampledAtMs ||
        message.expiresAtMs > message.sampledAtMs + spec.maxAgeMs) return reject('invalid-timestamps-or-expiry');
    if (message.expiresAtMs <= nowMs) return reject('expired');
    const previous = this.#latest.get(message.channelId);
    if (previous && (message.seq <= previous.seq || message.sampledAtMs < previous.sampledAtMs)) return reject('out-of-order-or-duplicate');
    if (!spec.validatePayload(message.payload)) return reject('invalid-payload');
    this.#latest.set(message.channelId, structuredClone(message));
    this.#counts.accepted++;
    return {accepted:true,reason:null};
  }
  snapshot(nowMs) {
    this.#time(nowMs);
    const fields = Object.create(null);
    for (const id of this.#channels.keys()) {
      const m = this.#latest.get(id);
      if (!m) fields[id] = {status:'unknown',valid:false,value:null,lastKnownValue:null,seq:null,
        sampledAtMs:null,reportedAtMs:null,receivedAtMs:null,consumedAtMs:null,expiresAtMs:null,ageMs:null};
      else {
        const valid = nowMs < m.expiresAtMs;
        fields[id] = {status:valid?'valid':'stale',valid,value:valid?m.payload:null,lastKnownValue:m.payload,
          seq:m.seq,sampledAtMs:m.sampledAtMs,reportedAtMs:m.reportedAtMs,receivedAtMs:m.receivedAtMs,
          consumedAtMs:m.consumedAtMs,expiresAtMs:m.expiresAtMs,ageMs:nowMs-m.sampledAtMs};
      }
    }
    return structuredClone({schema:'cameraman.input-state/1',...this.#context,createdAtMs:nowMs,
      fields,counts:this.#counts,localization:{status:'not-provided',pose:null},
      semantics:'asynchronous-last-valid-observations-not-time-aligned-or-fused'});
  }
}
