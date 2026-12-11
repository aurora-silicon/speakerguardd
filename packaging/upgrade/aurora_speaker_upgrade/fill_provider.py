# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Aurora Silicon Contributors
"""Linux-side lsm2 parameter fill provider.

Short lsm2 presets in the pinned macOS 27.2 restore image omit base-schema
parameters that AudioDSP supplies at load time. This module derives
`lsm2-param-fill.bin` directly on Linux from the staged restore image files
(the AudioDSP component's declarative parameter forest via `lsm2_schema` and
the selected AID/Common tunings) with no macOS runtime and no installer
readback.

No Apple values, offsets, symbols or tables live here: everything is derived
structurally from the staged restore image passed at runtime.
"""
import hashlib
import json
import struct

from . import lsm2_schema
from .asahi_firmware import audio_tuning, lsm2_fill


class FillError(ValueError):
    """A Linux fill provider could not produce a valid lsm2 parameter fill."""


class FillUnavailable(FillError):
    """No Linux fill derivation backend is wired for this preset."""


class FillProvider:
    """Base interface for deriving lsm2-param-fill.bin on Linux from the IPSW."""

    name = "ipsw"

    def read_parameters(self, strip_path, effect, files, audiodsp_path, component_sha256):
        """Return {'unit_version': int, 'component_sha256': str, 'published': [...]}
        for one short lsm2 preset, using only `files` and `audiodsp_path`."""
        raise NotImplementedError

    def derive(self, bundle, audiodsp_path, component_sha256):
        """Derive validated `lsm2-param-fill.bin` bytes for `bundle`, or None
        when the bundle carries no short lsm2 presets."""
        if not lsm2_fill.needs_fill(bundle):
            return None
        if not audiodsp_path:
            raise FillError("staged AudioDSP path is required for Linux lsm2 fill derivation")
        m = json.loads(bundle[audio_tuning.MANIFEST])
        aid = m.get("aid")
        build = m.get("macos_build")
        unit_id = m.get("unit_id")
        if not aid or not build or not unit_id:
            raise FillError("bundle manifest is missing aid, macos_build or unit_id")
        files = {k: v for k, v in bundle.items() if k != audio_tuning.MANIFEST}

        def _readback(strip_path, effect, bundle_files):
            result = self.read_parameters(strip_path, effect, bundle_files, audiodsp_path, component_sha256)
            if not isinstance(result, dict):
                raise FillError("fill provider returned a non-dict parameter record")
            if result.get("component_sha256") != component_sha256:
                raise FillError("fill provider component_sha256 does not match the staged AudioDSP")
            return result

        try:
            data = lsm2_fill.collect(files, aid, build, unit_id, readback=_readback)
            if data is not None:
                lsm2_fill.validate_configuration(data, bundle, aid)
        except FillError:
            raise
        except (ValueError, KeyError, TypeError) as e:
            raise FillError(str(e)) from None
        return data


def _saved_param_bits(data):
    """Decode {id: f32_bits} from an lsm2 global parameter section."""
    lsm2_fill.preset_ids(data)
    _, _, count = struct.unpack_from(">III", data)
    return dict(struct.unpack_from(">II", data, 12 + 8 * i) for i in range(count))


class IpswFillProvider(FillProvider):
    """Derives lsm2-param-fill.bin on Linux from the staged AudioDSP binary."""

    name = "ipsw"

    def __init__(self):
        self._cache_key = None
        self._cache_schema = None

    def _schema(self, audiodsp_path, component_sha256):
        key = (audiodsp_path, component_sha256)
        if self._cache_key != key:
            try:
                self._cache_schema = lsm2_schema.read(audiodsp_path)
            except lsm2_schema.SchemaError as e:
                raise FillError(f"cannot extract lsm2 parameter schema from AudioDSP: {e}") from None
            self._cache_key = key
        return self._cache_schema

    def read_parameters(self, strip_path, effect, files, audiodsp_path, component_sha256):
        schema = self._schema(audiodsp_path, component_sha256)
        saved = _saved_param_bits(effect["aupreset"]["data"])
        unknown = set(saved) - lsm2_schema.ADMITTED_IDS
        if unknown:
            raise FillError(f"short lsm2 preset carries {len(unknown)} unknown saved ID(s)")
        published = [
            {"id": pid, "name": label, "bits": saved.get(pid, default_bits)}
            for pid, (label, default_bits) in sorted(schema.items())
        ]
        return {"unit_version": 0, "component_sha256": component_sha256, "published": published}


class CallableFillProvider(FillProvider):
    """Adapts a plain read_parameters callable into a FillProvider."""

    def __init__(self, fn, name="ipsw"):
        self._fn = fn
        self.name = name

    def read_parameters(self, strip_path, effect, files, audiodsp_path, component_sha256):
        return self._fn(strip_path, effect, files, audiodsp_path, component_sha256)


class UnavailableFillProvider(FillProvider):
    """Provider that always reports no Linux derivation backend."""

    name = "unavailable"

    def read_parameters(self, strip_path, effect, files, audiodsp_path, component_sha256):
        raise FillUnavailable("Linux lsm2 fill derivation from the pinned restore image is unavailable")


_DEFAULT_PROVIDER = IpswFillProvider()


def default_provider():
    """Return the active Linux fill provider."""
    return _DEFAULT_PROVIDER


def has_linux_provider(provider=None):
    """Whether an active Linux fill derivation backend is wired."""
    active = _DEFAULT_PROVIDER if provider is None else provider
    return not isinstance(active, UnavailableFillProvider)


def derive(bundle, audiodsp_path, component_sha256, provider=None):
    """Derive `lsm2-param-fill.bin` using `provider` (or the default provider)."""
    active = _DEFAULT_PROVIDER if provider is None else provider
    return active.derive(bundle, audiodsp_path, component_sha256)


def digest_matches(fill_bytes, expected_hex):
    """True when sha256(fill_bytes) matches `expected_hex` (full or prefix)."""
    if not isinstance(fill_bytes, (bytes, bytearray)) or not isinstance(expected_hex, str):
        return False
    want = expected_hex.strip().lower()
    if not want or len(want) > 64 or any(c not in "0123456789abcdef" for c in want):
        return False
    return hashlib.sha256(fill_bytes).hexdigest().startswith(want)
