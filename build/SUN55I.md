# Sun55i Cedar encoder

Build the ARM64 binary and package

```sh
cross build --release --target aarch64-unknown-linux-gnu --features rkmpp
ONE_KVM_SUN55I_CEDAR=1 ./build/package-deb.sh arm64
```

The `one-kvm-sun55i` package depends on `avaota-cedar-encoder`. One-KVM lists
`Cedar (Sun55i)` for H.264 when the Cedar bridge and `/dev/cedar_dev` are present.
`Auto` selects Cedar for H.264 and retains the available encoders for other formats.

## LT6911C T527 integration

The T527 target uses the in-kernel LT6911C driver from the companion vendor
kernel tree. It does not use DKMS. This One-KVM build is the userspace half of
the same capture path and keeps the HDMI source mode selected by the bridge.

The capture worker uses the latest completed VIN buffer, avoids frame-rate
conversion requests for source-following CSI input, and reopens the stream
after the LT6911C post-`STREAMOFF` timing guard. The Cedar DMA and copy paths
share the same recovery delay. The RustDesk writer drains queued video frames
before each socket write so network jitter does not add stale frames to the
interactive display. The web console coalesces mouse motion over 4 ms by
default and preserves a saved interval. The HID worker keeps the latest
consecutive absolute position during bursts. Buttons, keys, scrolls,
relative movement and confirmed events end a batch.

Absolute mouse mode uses a native crosshair. On secure origins, browsers
that support `pointerrawupdate` can send the position before the next
display refresh. The console deduplicates matching mouse events in either
order. Plain HTTP on a LAN uses regular mouse events. Touch and pointer
lock retain their software crosshair.

Cedar 0.4.4 adds full-range BT.601 signalling for LT6911C NV12 when VIN
reports JPEG colour space. Other formats keep their existing metadata.
H.264 uses negotiated WebRTC playout delay and colour space extensions.
The H.264 parser uses vectorized Annex B start-code search on ARM64.
The console sharpens downscaled video on fast clients. It skips known
software renderers and turns off the filter if playback falls behind.
These checks leave the encoded video and its colour metadata intact.

Tested on Avaota A1 with the 32-pin J2 LT6911C and an Apple M1 Mac mini.
The J2 driver advertises 1080p60 by default. The source can also select
2560×1440 at 30/50/60 Hz, 2560×1600 at 40 Hz and 3840×2160 at 24/25/30 Hz.
UHD uses explicit reduced-blanking timings. Source support for these
timings varies. The driver leaves custom EDIDs intact.

The J2 capture EDID keeps the D65 white point and gamma 2.2. It leaves
panel primaries unspecified because the M1 HDMI output clipped mixed
colours when the bridge advertised an sRGB panel. This change applies to
the known J2 profiles only. One-KVM applies no global colour correction.

The HDMI input mode and Cedar output size are independent. The console's
encoded output resolution can reduce bandwidth and decode time without
changing the source desktop. After a timing change the capture worker
renegotiates the frame rate and colour information with VIN.

With the default output setting, the known LT6911C J2 2560×1440 and
3840×2160 EDID modes automatically use a 1920×1080 VIN/Cedar output for
interactive latency. 1080p, 720p, 2560×1600 and other timings stay native.

For H.264 on the A1, VIN can scale UHD to 1080p, 720p, 540p or 360p,
1440p to 720p or 360p, and 1080p to 720p, 540p or 360p before exporting
NV12 DMA-BUFs to Cedar. Native output keeps the full frame. Other sizes
use the encoder's scaler. One-KVM copies only the compressed payload out
of the Cedar scratch buffer so WebRTC
retransmission history cannot retain an entire frame allocation per packet.

The A1 kernel builds G2D as a module. Loading `g2d_sunxi` exposes the
rotator through `/dev/g2d`. One-KVM leaves it unloaded. A separate
1080p NV12 rotation took 2.3–2.5 ms per frame on this board. One-KVM keeps
rotation in the browser so viewers can choose their own orientation without
adding a second frame buffer before encoding. G2D mixer jobs timed out with
both vendor drivers. The tested kernel disables the mixer and reports
`EOPNOTSUPP` for unsupported operations. One-KVM does not require G2D.

On Linux the console's **Power** menu includes **Shut down One-KVM device**.
Confirming this shuts down the device running One-KVM. The connected
computer has separate ATX controls. Power must be restored locally.

Install a changed kernel LT6911C module before rebooting the target. Do not
use `modprobe -r lt6911c_mipi` on a running VIN graph. The vendor VIN media
stack can retain subdevice references after an online detach, so a reboot is
the supported activation path.

The vendor VIN node delivers NV12 and follows the active HDMI input.
No One-KVM argument is required to select a timing or latency mode.

The T527 32-pin LT6911C connection is a fixed four-lane CSI-2 link. The
kernel driver keeps the receiver at four lanes for every source timing, with no
userspace lane or timing setting. This avoids changing the VIN PHY configuration
after the pipeline has been opened and keeps low-rate and UHD modes on the same
stable link.

Push a `sun55i-v<package-version>` tag to build an ARM64 deb and attach it to a
GitHub Release. For example: `sun55i-v0.2.9+sun55i20261124.8`.
