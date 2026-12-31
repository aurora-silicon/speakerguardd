#!/usr/bin/python3 -I
"""Safe speaker sample-rate switching for speakerguardd v2.

Implements the fail-closed stop -> new graph -> start transition:

  1. Preflight (non-disruptive): refuse unproved rates, rates not bound in
     selfcheck.bind, corrupt/mismatched parameter blobs, or active sleep /
     self-check holds without touching the running speaker graph.
  2. Stop: assert SWITCH_HOLD, wait for speakerguardd-session to unlink the
     amps and sense (amps=0), wait for both ALSA PCMs to close, wait for
     kernel "Speaker Protection" == 0, and stop the supervisor.
  3. New graph: verify and atomically publish the target rate's parameter blob
     (/run/speakerguardd/params.bin), atomically regenerate sgv2-<m>.conf for
     the target rate and quantum, and reload the PipeWire speaker graph.
  4. Start & verify: start the supervisor bound to the target blob, clear
     SWITCH_HOLD, and verify engine heartbeat CRC/rate/health, graph node
     rates, session report links/carrier/wiring, and kernel grant == 1 with
     no speaker node error.
  5. Automatic rollback to 48 kHz: if any step in phases 2-4 fails or times
     out, immediately re-assert SWITCH_HOLD, withdraw protection to the kernel
     floor, restore the mandatory 48000 Hz baseline blob and graph, verify
     48000 Hz protection resumes cleanly, and record the failed rate so it is
     not retried in a loop. Never silent (falls back to 48 kHz), never
     unprotected (amps remain unlinked and at the kernel floor throughout
     every transition and failure).
"""

import dataclasses
import hashlib
import json
import os
import struct
import time
import zlib

import gen

PROVED_RATES = gen.PROVED_SPEAKER_RATES
BASELINE_RATE = gen.BASELINE_SPEAKER_RATE
BLOB_MAGIC = b"SGV2PRM\0"
BLOB_VERSION = 2
BLOB_HEADER_LEN = 48

SWITCH_DIR = "/run/speakerguardd-switch"
SWITCH_HOLD = os.path.join(SWITCH_DIR, "hold")
SWITCH_STATE = os.path.join(SWITCH_DIR, "state.json")

DEFAULT_STOP_WAIT_S = 2.0
DEFAULT_START_WAIT_S = 3.0
DEFAULT_POLL_S = 0.01


class SwitchError(Exception):
    """A failed phase of a speaker sample-rate switch."""

    def __init__(self, phase, reason):
        super().__init__(f"{phase}: {reason}")
        self.phase = phase
        self.reason = reason


@dataclasses.dataclass(frozen=True)
class BlobHeader:
    version: int
    unit: bytes
    channels: int
    sense_channels: int
    sample_rate: int
    payload_len: int
    payload_crc: int
    machine: str
    full_scale_mv: int
    sha256: str


@dataclasses.dataclass(frozen=True)
class EngineSnapshot:
    valid: bool
    params_crc: int
    sample_rate: int
    seq: int
    health: int


@dataclasses.dataclass(frozen=True)
class SessionSnapshot:
    present: bool
    links: bool
    carrier: bool
    amps: bool
    play: bool
    wiring: str


@dataclasses.dataclass(frozen=True)
class SwitchOutcome:
    ok: bool
    active_rate: int
    requested_rate: int
    rolled_back: bool
    protected: bool
    phase_failed: str | None = None
    reason: str | None = None


def parse_blob_header(data):
    """Parse and validate an sgv2 parameter blob header + payload CRC."""
    if len(data) < BLOB_HEADER_LEN:
        raise ValueError("parameter blob shorter than 48-byte header")
    if data[:8] != BLOB_MAGIC:
        raise ValueError("bad parameter blob magic")
    version, unit, channels, sense_channels, sample_rate, payload_len, payload_crc = struct.unpack_from(
        "<I4sIIIII", data, 8
    )
    machine_raw = data[36:44]
    (full_scale_mv,) = struct.unpack_from("<I", data, 44)
    if version != BLOB_VERSION:
        raise ValueError(f"unsupported blob version {version}")
    if channels == 0:
        raise ValueError("blob declares 0 channels")
    if full_scale_mv == 0:
        raise ValueError("blob declares no operating point (full_scale_mv=0)")
    if payload_crc == 0:
        raise ValueError("blob declares payload_crc=0")
    if len(data) < BLOB_HEADER_LEN + payload_len:
        raise ValueError("blob truncated before end of payload")
    payload = data[BLOB_HEADER_LEN : BLOB_HEADER_LEN + payload_len]
    actual_crc = zlib.crc32(payload) & 0xFFFFFFFF
    if actual_crc != payload_crc:
        raise ValueError(f"payload CRC mismatch: header {payload_crc:#010x} != actual {actual_crc:#010x}")
    machine = machine_raw.split(b"\0", 1)[0].decode("ascii", errors="strict")
    if not machine:
        raise ValueError("blob names no machine")
    return BlobHeader(
        version=version,
        unit=unit,
        channels=channels,
        sense_channels=sense_channels,
        sample_rate=sample_rate,
        payload_len=payload_len,
        payload_crc=payload_crc,
        machine=machine,
        full_scale_mv=full_scale_mv,
        sha256=hashlib.sha256(data).hexdigest(),
    )


def params_path_for_rate(state_dir, rate):
    """Path of the compiled blob for `rate`. 48 kHz uses params.bin if
    params-48000.bin is not present so existing single-rate installs keep
    working unchanged."""
    tagged = os.path.join(state_dir, f"params-{rate}.bin")
    if rate == BASELINE_RATE and not os.path.exists(tagged):
        return os.path.join(state_dir, "params.bin")
    return tagged


def bind_hash_for_rate(bind, rate):
    """Expected SHA-256 in selfcheck.bind for `rate`, or None if unbound."""
    if rate == BASELINE_RATE:
        return bind.get("params_sha256")
    return bind.get(f"params_sha256_{rate}")


def verify_rate_blob(state_dir, bind, rate):
    """Validate that `rate` is proved, bound by selfcheck.bind, and backed by
    a matching, intact parameter blob. Returns (path, bytes, BlobHeader)."""
    if rate not in PROVED_RATES:
        raise SwitchError("preflight", f"sample rate {rate} Hz has no simulation proof")
    if bind.get("result") != "pass":
        raise SwitchError("preflight", "self-check has not passed")
    expected_sha = bind_hash_for_rate(bind, rate)
    if not expected_sha:
        raise SwitchError("preflight", f"self-check did not bind sample rate {rate} Hz")
    path = params_path_for_rate(state_dir, rate)
    try:
        with open(path, "rb") as f:
            data = f.read()
    except OSError as e:
        raise SwitchError("preflight", f"cannot read {path}: {e}") from e
    try:
        hdr = parse_blob_header(data)
    except ValueError as e:
        raise SwitchError("preflight", f"invalid blob {path}: {e}") from e
    if hdr.sample_rate != rate:
        raise SwitchError("preflight", f"{path} compiled for {hdr.sample_rate} Hz, want {rate} Hz")
    if hdr.unit == b"atsp" and rate != BASELINE_RATE:
        raise SwitchError("preflight", f"atsp unit is locked to {BASELINE_RATE} Hz")
    if bind.get("board") and hdr.machine != bind["board"]:
        raise SwitchError("preflight", f"{path} compiled for {hdr.machine}, board is {bind['board']}")
    if bind.get("amps") and hdr.channels != int(bind["amps"]):
        raise SwitchError("preflight", f"{path} has {hdr.channels} channels, board has {bind['amps']}")
    if hdr.sha256 != expected_sha:
        raise SwitchError(
            "preflight",
            f"{path} sha256 {hdr.sha256[:12]} does not match selfcheck.bind {expected_sha[:12]}",
        )
    return path, data, hdr


def write_bytes_atomic(path, data, mode=0o644):
    os.makedirs(os.path.dirname(path), mode=0o755, exist_ok=True)
    tmp = f"{path}.{os.getpid()}.new"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_CLOEXEC | os.O_NOFOLLOW, mode)
    try:
        os.fchmod(fd, mode)
        os.write(fd, data)
        os.fsync(fd)
    finally:
        os.close(fd)
    os.replace(tmp, path)


class RateSwitchCoordinator:
    """Executes safe stop -> new graph -> start speaker rate switches with
    automatic rollback to 48000 Hz on any fault.

    All side-effecting platform boundaries are provided via `ops` so the
    state machine can be verified identically under fault injection and live
    PipeWire sessions.
    """

    def __init__(
        self,
        ops,
        state_dir="/var/lib/speakerguardd",
        published_params="/run/speakerguardd/params.bin",
        hold_path=SWITCH_HOLD,
        state_path=SWITCH_STATE,
        stop_wait_s=DEFAULT_STOP_WAIT_S,
        start_wait_s=DEFAULT_START_WAIT_S,
        poll_s=DEFAULT_POLL_S,
        monotonic=time.monotonic,
        sleep=time.sleep,
    ):
        self.ops = ops
        self.state_dir = state_dir
        self.published_params = published_params
        self.hold_path = hold_path
        self.state_path = state_path
        self.stop_wait_s = stop_wait_s
        self.start_wait_s = start_wait_s
        self.poll_s = poll_s
        self.monotonic = monotonic
        self.sleep = sleep
        self.active_rate = BASELINE_RATE
        self.failed_rates = {}

    def _set_hold(self, reason):
        write_bytes_atomic(
            self.hold_path,
            f"since_ns={int(self.monotonic() * 1e9)}\nreason={reason}\n".encode(),
            0o644,
        )

    def _clear_hold(self):
        try:
            os.unlink(self.hold_path)
        except FileNotFoundError:
            pass

    def _save_state(self, status, last_error=None):
        rec = {
            "active_rate": self.active_rate,
            "status": status,
            "failed_rates": dict(self.failed_rates),
            "last_error": last_error,
        }
        write_bytes_atomic(self.state_path, (json.dumps(rec, sort_keys=True) + "\n").encode(), 0o644)

    def _wait_until(self, timeout_s, predicate):
        deadline = self.monotonic() + timeout_s
        while True:
            val = predicate()
            if val:
                return True
            if self.monotonic() >= deadline:
                return False
            self.sleep(self.poll_s)

    def _phase_stop(self, reason):
        """Phase 1: withdraw amps/sense, close PCMs, verify grant == 0, stop
        supervisor. Even if session or PCM teardown times out, supervisor is
        stopped unconditionally so the kernel floor is always reached."""
        self._set_hold(reason)
        amps_down = self._wait_until(self.stop_wait_s, lambda: not self.ops.read_session().amps)
        pcms_closed = self._wait_until(self.stop_wait_s, lambda: not self.ops.open_pcms())
        self.ops.stop_supervisor()
        grant_down = self._wait_until(self.stop_wait_s, lambda: not self.ops.read_grant())
        if not grant_down:
            raise SwitchError("stop", "kernel Speaker Protection grant did not drop to 0")
        if not amps_down:
            raise SwitchError("stop", "session helper did not unlink amps before timeout")
        if not pcms_closed:
            raise SwitchError("stop", f"speaker/sense PCMs still open: {self.ops.open_pcms()}")

    def _phase_new_graph(self, rate, blob_data):
        """Phase 2: assert floor still holds, publish target blob atomically,
        regenerate PipeWire graph at `rate`, and reload the speaker graph."""
        if self.ops.read_grant():
            raise SwitchError("new_graph", "refusing swap while Speaker Protection grant is active")
        if self.ops.read_session().amps:
            raise SwitchError("new_graph", "refusing swap while amps are still linked")
        try:
            write_bytes_atomic(self.published_params, blob_data, 0o644)
        except OSError as e:
            raise SwitchError("new_graph", f"publishing params.bin failed: {e}") from e
        try:
            self.ops.generate_graph(rate)
        except Exception as e:  # noqa: BLE001
            raise SwitchError("new_graph", f"graph generation for {rate} Hz failed: {e}") from e
        try:
            self.ops.reload_pipewire_graph(rate)
        except Exception as e:  # noqa: BLE001
            raise SwitchError("new_graph", f"PipeWire graph reload for {rate} Hz failed: {e}") from e

    def _phase_start_verify(self, rate, params_path, hdr, bind):
        """Phase 3: start supervisor on `params_path`, clear hold, and verify
        heartbeat CRC/rate/health, graph node rates, session wiring, and
        kernel grant == 1 with no speaker node error."""
        try:
            self.ops.start_supervisor(params_path, rate)
        except Exception as e:  # noqa: BLE001
            raise SwitchError("start", f"supervisor failed to start for {rate} Hz: {e}") from e
        self._clear_hold()
        expected_wiring = bind.get("wiring")
        last_why = ["timed out waiting for protection readiness"]

        def ready():
            if self.ops.speaker_failed():
                last_why[0] = "speaker sink entered error state"
                return False
            eng = self.ops.read_engine()
            if not eng.valid:
                last_why[0] = "engine heartbeat invalid or absent (LV2 refused rate?)"
                return False
            if eng.params_crc != hdr.payload_crc:
                last_why[0] = f"engine CRC {eng.params_crc:#010x} != expected {hdr.payload_crc:#010x}"
                return False
            if eng.sample_rate != rate:
                last_why[0] = f"engine sample rate {eng.sample_rate} != expected {rate}"
                return False
            if eng.health != 0:
                last_why[0] = f"engine health fault {eng.health:#x}"
                return False
            node_rates = self.ops.graph_node_rates()
            if not node_rates or any(r != rate for r in node_rates.values()):
                last_why[0] = f"graph node rates {node_rates} != {rate}"
                return False
            sess = self.ops.read_session()
            if not sess.present or not sess.links or not sess.carrier:
                last_why[0] = f"session not healthy (present={sess.present} links={sess.links} carrier={sess.carrier})"
                return False
            if expected_wiring and sess.wiring != expected_wiring:
                last_why[0] = f"session wiring {sess.wiring!r} != {expected_wiring!r}"
                return False
            if not self.ops.read_grant():
                last_why[0] = "kernel Speaker Protection grant not issued"
                return False
            return True

        if not self._wait_until(self.start_wait_s, ready):
            raise SwitchError("verify", last_why[0])
        if self.ops.speaker_failed():
            raise SwitchError("verify", "speaker sink entered error state after grant")

    def _rollback_to_48k(self, bind, cause):
        """Phase 4: unconditional fail-closed rollback to 48000 Hz baseline.
        If even 48 kHz cannot be restored (double fault), keeps SWITCH_HOLD
        asserted and supervisor stopped so the kernel floor stays in force."""
        self._set_hold(f"rollback-48000:{cause.phase}")
        try:
            self._wait_until(self.stop_wait_s, lambda: not self.ops.read_session().amps)
            self._wait_until(self.stop_wait_s, lambda: not self.ops.open_pcms())
            self.ops.stop_supervisor()
            self._wait_until(self.stop_wait_s, lambda: not self.ops.read_grant())
            path48, data48, hdr48 = verify_rate_blob(self.state_dir, bind, BASELINE_RATE)
            self._phase_new_graph(BASELINE_RATE, data48)
            self._phase_start_verify(BASELINE_RATE, path48, hdr48, bind)
            self.active_rate = BASELINE_RATE
            self._save_state("rolled_back_48000", last_error=str(cause))
            return True
        except Exception as rb_err:  # noqa: BLE001
            # Double fault: stay fail-closed at kernel floor, hold asserted.
            self._set_hold(f"double-fault:{rb_err}")
            try:
                self.ops.stop_supervisor()
            except Exception:  # noqa: BLE001
                pass
            self._save_state("fail_closed", last_error=f"{cause}; rollback failed: {rb_err}")
            return False

    def switch_rate(self, target_rate):
        """Switch the speaker protection graph to `target_rate` Hz."""
        if self.ops.external_hold_active():
            return SwitchOutcome(
                ok=False,
                active_rate=self.active_rate,
                requested_rate=target_rate,
                rolled_back=False,
                protected=True,
                phase_failed="preflight",
                reason="sleep or self-check hold active",
            )
        if target_rate == self.active_rate and self.ops.read_grant():
            return SwitchOutcome(
                ok=True,
                active_rate=self.active_rate,
                requested_rate=target_rate,
                rolled_back=False,
                protected=True,
            )
        if target_rate != BASELINE_RATE and target_rate in self.failed_rates:
            return SwitchOutcome(
                ok=False,
                active_rate=self.active_rate,
                requested_rate=target_rate,
                rolled_back=False,
                protected=True,
                phase_failed="preflight",
                reason=f"rate {target_rate} Hz previously failed on this boot ({self.failed_rates[target_rate]})",
            )
        bind = self.ops.read_bind()
        try:
            params_path, blob_data, hdr = verify_rate_blob(self.state_dir, bind, target_rate)
        except SwitchError as e:
            # Preflight refusal: running graph was never touched.
            return SwitchOutcome(
                ok=False,
                active_rate=self.active_rate,
                requested_rate=target_rate,
                rolled_back=False,
                protected=True,
                phase_failed=e.phase,
                reason=e.reason,
            )

        try:
            self._phase_stop(f"switch-{target_rate}")
            self._phase_new_graph(target_rate, blob_data)
            self._phase_start_verify(target_rate, params_path, hdr, bind)
            self.active_rate = target_rate
            self._save_state("active")
            return SwitchOutcome(
                ok=True,
                active_rate=target_rate,
                requested_rate=target_rate,
                rolled_back=False,
                protected=True,
            )
        except SwitchError as e:
            if target_rate != BASELINE_RATE:
                self.failed_rates[target_rate] = str(e)
            recovered = self._rollback_to_48k(bind, e)
            return SwitchOutcome(
                ok=False,
                active_rate=BASELINE_RATE if recovered else 0,
                requested_rate=target_rate,
                rolled_back=recovered,
                protected=True,
                phase_failed=e.phase,
                reason=e.reason,
            )
