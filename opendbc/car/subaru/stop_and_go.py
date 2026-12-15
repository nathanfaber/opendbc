"""
Subaru Stop and Go: auto-resume from a standstill with the stock ACC.

Ported from sunnypilot's Subaru stop-and-go (MIT, Haibin Wen, sunnypilot and contributors),
reduced to the electric-parking-brake case on gen1 Global platforms.

While openpilot is engaged, stopped behind a lead car that starts pulling away, we briefly
re-send the Throttle message to the camera with a tiny pedal value. EyeSight reads that as the
driver resuming and releases the hold. Opt-in via the SubaruStopAndGo param.
"""
import copy

from opendbc.car import structs
from opendbc.car.subaru.values import CanBus, SubaruFlags

# ES_Distance.Close_Distance window (stock units) in which the lead car is "pulling away"
SNG_ACC_MIN_DIST = 3
SNG_ACC_MAX_DIST = 4.5
# number of control frames to hold the spoofed throttle once triggered
SNG_RESUME_FRAMES = 15
SNG_SPOOFED_THROTTLE_PEDAL = 5


class SnGCarState:
  def __init__(self):
    self.throttle_msg: dict[str, float] = {}

  def update_sng(self, cp) -> None:
    self.throttle_msg = copy.copy(cp.vl["Throttle"])


class SnGCarController:
  def __init__(self, CP: structs.CarParams):
    self.CP = CP
    self.resume_frames_remaining = 0
    self.prev_close_distance: float | None = None

  def enabled(self) -> bool:
    # evaluated lazily: the flag is set by openpilot after the CarInterface is created
    return bool(self.CP.flags & SubaruFlags.STOP_AND_GO) and not (self.CP.flags & (SubaruFlags.GLOBAL_GEN2 | SubaruFlags.HYBRID | SubaruFlags.PREGLOBAL))

  def should_resume(self, CC: structs.CarControl, CS) -> bool:
    if not CC.enabled or not CC.hudControl.leadVisible:
      self.prev_close_distance = None
      return False

    close_distance = CS.es_distance_msg["Close_Distance"]
    in_resume_distance = SNG_ACC_MIN_DIST < close_distance < SNG_ACC_MAX_DIST
    # needs a previous sample: a lead that is merely there (e.g. at engagement) is not pulling away
    distance_increasing = self.prev_close_distance is not None and close_distance > self.prev_close_distance
    self.prev_close_distance = close_distance

    return CS.out.standstill and in_resume_distance and distance_increasing

  def update(self, packer, CC: structs.CarControl, CS) -> list:
    if not self.enabled():
      return []

    if self.should_resume(CC, CS):
      self.resume_frames_remaining = SNG_RESUME_FRAMES

    send_resume = self.resume_frames_remaining > 0
    if send_resume:
      self.resume_frames_remaining -= 1

    return [create_throttle(packer, CS.sng.throttle_msg, send_resume)]


def create_throttle(packer, throttle_msg, send_resume):
  # re-send the stock Throttle message (same values, next counter), optionally with a tiny pedal value
  values = {s: throttle_msg[s] for s in [
    "CHECKSUM",
    "Signal1",
    "Engine_RPM",
    "Neutral",
    "Throttle_Pedal",
    "Throttle_Cruise",
    "Throttle_Combo",
    "Signal3",
    "Off_Accel",
  ]}
  values["COUNTER"] = (throttle_msg["COUNTER"] + 1) % 0x10

  if send_resume:
    values["Throttle_Pedal"] = SNG_SPOOFED_THROTTLE_PEDAL

  return packer.make_can_msg("Throttle", CanBus.camera, values)
