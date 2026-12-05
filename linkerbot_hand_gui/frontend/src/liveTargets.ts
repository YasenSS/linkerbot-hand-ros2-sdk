/** One in-flight request and one replaceable, unsent target. No retries. */
export class LiveTargets<T> {
  private latest: T | undefined;
  private flight: Promise<void> | undefined;
  private closed = false;
  constructor(private transmit: (target: T) => Promise<boolean>) {}
  offer(target: T) {
    if (this.closed) return;
    this.latest = target;
    this.schedule();
  }
  clear() { this.latest = undefined; }
  close() { this.closed = true; this.clear(); }
  async drain() { this.clear(); await this.flight; }
  private schedule() {
    if (this.closed || this.flight || this.latest === undefined) return;
    this.flight = Promise.resolve().then(() => {
      const target = this.latest;
      this.latest = undefined;
      return target === undefined || this.transmit(target);
    })
      .then(ok => { if (!ok) this.clear(); }, () => this.clear())
      .finally(() => {
        this.flight = undefined;
        this.schedule();
      });
  }
}
