import { ref, watch, type Ref } from 'vue'

// Chromium may still expose a SwiftShader context with the caveat flag set.
// Keep this check local. Browsers that hide the renderer use the playback test.
function hasAcceleratedCanvas() {
  try {
    const canvas = document.createElement('canvas')
    const gl = canvas.getContext('webgl2', { failIfMajorPerformanceCaveat: true })
    if (!gl) return false
    try {
      const info = gl.getExtension('WEBGL_debug_renderer_info')
      if (!info) return true
      const renderer = gl.getParameter(info.UNMASKED_RENDERER_WEBGL)
      return !/swiftshader|llvmpipe|softpipe|lavapipe|software rasterizer|microsoft basic render/i.test(renderer)
    } finally {
      gl.getExtension('WEBGL_lose_context')?.loseContext()
    }
  } catch {
    return false
  }
}

// Compare compositor throughput with and without the downscale filter.
// A fast static desktop can become expensive once a window starts scrolling.
export function useVideoDetail(
  video: Ref<HTMLVideoElement | null>,
  downscaled: Readonly<Ref<boolean>>,
) {
  const enabled = ref(false)
  let accelerated: boolean | undefined
  let tooSlow = false

  watch([video, downscaled], ([element, scaled], _, onCleanup) => {
    enabled.value = false
    if (!element || !scaled || tooSlow || !element.requestVideoFrameCallback) return
    accelerated ??= hasAcceleratedCanvas()
    if (!accelerated) return

    let id: number
    let monitor: number | undefined
    let first = 0
    let count = 0
    let baseline = 0

    function disable() {
      tooSlow = true
      enabled.value = false
      window.clearInterval(monitor)
    }

    // Poll counters only. No pixel readbacks or continuous rendering loop.
    function monitorPlayback(el: HTMLVideoElement) {
      if (!el.getVideoPlaybackQuality) return
      let previous = el.getVideoPlaybackQuality()
      let slowWindows = 0
      monitor = window.setInterval(() => {
        const current = el.getVideoPlaybackQuality()
        const frames = current.totalVideoFrames - previous.totalVideoFrames
        const dropped = current.droppedVideoFrames - previous.droppedVideoFrames
        previous = current
        if (document.hidden || el.paused || !el.isConnected || frames < 8 || dropped < 0) {
          slowWindows = 0
          return
        }
        slowWindows = dropped > frames * 0.15 ? slowWindows + 1 : 0
        if (dropped >= frames * 0.5 || slowWindows >= 2) disable()
      }, 500)
    }

    function measure(now: number) {
      if (!element || !element.isConnected) return
      if (document.hidden || element.paused) {
        first = 0
        count = 0
      } else if (!first) {
        first = now
        count = 0
      } else if (++count >= 12 || now - first >= 800) {
        const fps = count * 1000 / (now - first)
        if (enabled.value) {
          if (fps < baseline * 0.85) disable()
          else monitorPlayback(element)
          return
        }
        // Do not use a stalled startup as the reference for smooth playback.
        if (count >= 12) {
          baseline = fps
          enabled.value = true
        }
        first = 0
      }
      id = element.requestVideoFrameCallback(measure)
    }
    id = element.requestVideoFrameCallback(measure)
    onCleanup(() => {
      element.cancelVideoFrameCallback(id)
      window.clearInterval(monitor)
    })
  }, { flush: 'post', immediate: true })
  return enabled
}
