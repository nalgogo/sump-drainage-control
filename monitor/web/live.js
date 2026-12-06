/* Network transport is separate from the view. No generated/example readings. */
(() => {
  let lastPacket = null;
  let polling = false;
  async function poll() {
    if (polling) return;
    polling = true;
    const abort = new AbortController();
    const timeout = setTimeout(() => abort.abort(), 3500);
    try {
      const minutes = window.DrainageMonitor.minutes();
      const response = await fetch('/api/state?minutes=' + minutes,
        { cache: 'no-store', signal: abort.signal });
      if (!response.ok) throw new Error('server response');
      const packet = await response.json();
      if (!packet || !Array.isArray(packet.history)) throw new Error('invalid response');
      lastPacket = packet;
      window.DrainageMonitor.render(packet, false);
    } catch (_) {
      window.DrainageMonitor.render(lastPacket, true);
    } finally {
      clearTimeout(timeout);
      polling = false;
    }
  }
  window.DrainageMonitor.onRangeChange = poll;
  poll();
  setInterval(poll, 1000);
})();
