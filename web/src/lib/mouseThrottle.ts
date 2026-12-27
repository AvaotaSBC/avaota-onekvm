// Keep the last absolute position or accumulated relative deltas between
// sends. Four milliseconds allows 250 Hz input without flooding USB HID.
export const DEFAULT_MOUSE_MOVE_SEND_INTERVAL_MS = 4

export function clampMouseMoveSendIntervalMs(ms: number): number {
  if (!Number.isFinite(ms)) return DEFAULT_MOUSE_MOVE_SEND_INTERVAL_MS
  return Math.max(0, Math.min(1000, Math.floor(ms)))
}

export function loadMouseMoveSendIntervalFromStorage(): number {
  const raw = localStorage.getItem('hidMouseThrottle')
  return clampMouseMoveSendIntervalMs(raw === null ? NaN : Number(raw))
}
