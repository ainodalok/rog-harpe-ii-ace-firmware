#!/usr/bin/env python3
"""
Standalone pure-Python Nordic RFC 9124 SUIT packer, unpacker, and verifier
for ASUS ROG Harpe II Ace (P723, nRF54H20 dual-core cpurad + cpuapp).

Synthesizes the complete 2,118-byte Nordic NCS v3.0.0-preview1 RFC 9124 SUIT
CBOR envelope from scratch (requiring no reference binary template), computes
all 19 SHA-256 digests across outer / #radio / #application manifests,
zero-pads to 0x09CFFC, and appends the little-endian sum32le footer at
0x09CFFC (total image size 0x09D000 = 643,072 bytes).
"""

from __future__ import annotations

import argparse
import hashlib
import pathlib
import struct
import sys
from typing import Any, Dict, List, Tuple

TOTAL_FW_SIZE = 0x9D000
SUM32_OFFSET = 0x9CFFC

CPURAD_MRAM_BASE = 0x0E066000
CPURAD_CMEM_LIMIT = 0x6F000   # 454,656 bytes
CPUAPP_MRAM_BASE = 0x0E0D5000
CPUAPP_CMEM_LIMIT = 0x29000   # 167,936 bytes

# Standard Nordic NCS v3.0.0-preview1 suit-generator UUIDs for nRF54H20
VENDOR_UUID = bytes.fromhex("7617daa571fd5a858f94e28d735ce9f4")
ROOT_CLASS_UUID = bytes.fromhex("3f6a3a4dcdfa58c5accef9f584c41124")
RADIO_CLASS_UUID = bytes.fromhex("816aa0a0af115ef2858afeb668b2e9c9")
APP_CLASS_UUID = bytes.fromhex("08c1b59955e85fbc9e767bc29ce1b04d")
SYS_CLASS_UUID = bytes.fromhex("f03d385ea7315605b15d037f6da6097f")

CborNode = Tuple[str, Any]


# ---------------------------------------------------------------------------
# Minimal, lossless, canonical CBOR AST encoder / decoder
# ---------------------------------------------------------------------------


def _decode_head(buf: bytes, off: int) -> Tuple[int, int, int]:
    ib = buf[off]
    off += 1
    major = ib >> 5
    ai = ib & 0x1F
    if ai < 24:
        val = ai
    elif ai == 24:
        val = buf[off]
        off += 1
    elif ai == 25:
        val = struct.unpack_from(">H", buf, off)[0]
        off += 2
    elif ai == 26:
        val = struct.unpack_from(">I", buf, off)[0]
        off += 4
    elif ai == 27:
        val = struct.unpack_from(">Q", buf, off)[0]
        off += 8
    else:
        raise ValueError(f"Unsupported CBOR additional info {ai} at offset 0x{off - 1:X}")
    return major, val, off


def cbor_decode(buf: bytes, off: int = 0) -> Tuple[CborNode, int]:
    major, val, off = _decode_head(buf, off)
    if major == 0:
        return ("uint", val), off
    if major == 1:
        return ("nint", -1 - val), off
    if major == 2:
        end = off + val
        if end > len(buf):
            raise ValueError(f"CBOR bstr truncated at 0x{off:X} (len={val})")
        return ("bstr", buf[off:end]), end
    if major == 3:
        end = off + val
        if end > len(buf):
            raise ValueError(f"CBOR tstr truncated at 0x{off:X} (len={val})")
        return ("tstr", buf[off:end].decode("utf-8")), end
    if major == 4:
        items = []
        for _ in range(val):
            item, off = cbor_decode(buf, off)
            items.append(item)
        return ("array", items), off
    if major == 5:
        pairs = []
        for _ in range(val):
            k, off = cbor_decode(buf, off)
            v, off = cbor_decode(buf, off)
            pairs.append((k, v))
        return ("map", pairs), off
    if major == 6:
        inner, off = cbor_decode(buf, off)
        return ("tag", (val, inner)), off
    if major == 7:
        return ("simple", val), off
    raise ValueError(f"Unknown CBOR major type {major}")


def cbor_decode_exact(buf: bytes) -> CborNode:
    node, end = cbor_decode(buf, 0)
    if end != len(buf):
        raise ValueError(f"Trailing bytes after CBOR object: parsed {end} of {len(buf)}")
    return node


def _encode_head(major: int, val: int) -> bytes:
    prefix = major << 5
    if val < 24:
        return bytes([prefix | val])
    if val < 0x100:
        return bytes([prefix | 24, val])
    if val < 0x10000:
        return struct.pack(">BH", prefix | 25, val)
    if val < 0x100000000:
        return struct.pack(">BI", prefix | 26, val)
    return struct.pack(">BQ", prefix | 27, val)


def cbor_encode(node: CborNode) -> bytes:
    kind, val = node
    if kind == "uint":
        return _encode_head(0, val)
    if kind == "nint":
        return _encode_head(1, -1 - val)
    if kind == "bstr":
        return _encode_head(2, len(val)) + val
    if kind == "tstr":
        raw = val.encode("utf-8")
        return _encode_head(3, len(raw)) + raw
    if kind == "array":
        return _encode_head(4, len(val)) + b"".join(cbor_encode(x) for x in val)
    if kind == "map":
        parts = [_encode_head(5, len(val))]
        for k, v in val:
            parts.append(cbor_encode(k))
            parts.append(cbor_encode(v))
        return b"".join(parts)
    if kind == "tag":
        tag_num, inner = val
        return _encode_head(6, tag_num) + cbor_encode(inner)
    if kind == "simple":
        return _encode_head(7, val)
    raise ValueError(f"Unknown CBOR node kind: {kind}")


def _bstr_cbor(node: CborNode) -> CborNode:
    return ("bstr", cbor_encode(node))


def _map_get(map_node: CborNode, target_key: CborNode) -> CborNode:
    assert map_node[0] == "map"
    for k, v in map_node[1]:
        if k == target_key:
            return v
    raise KeyError(f"CBOR map key {target_key!r} not found")


def _make_suit_digest(digest_bytes: bytes) -> CborNode:
    assert len(digest_bytes) == 32
    return ("array", [("nint", -16), ("bstr", digest_bytes)])


def _make_auth_wrapper_bstr(manifest_sha256: bytes) -> CborNode:
    """SUIT auth wrapper: bstr(array([bstr(array([-16, bstr(sha256)]))]))"""
    return _bstr_cbor(("array", [_bstr_cbor(_make_suit_digest(manifest_sha256))]))


def _extract_auth_digest(auth_bstr_node: CborNode) -> bytes:
    assert auth_bstr_node[0] == "bstr"
    auth_arr = cbor_decode_exact(auth_bstr_node[1])
    assert auth_arr[0] == "array" and len(auth_arr[1]) == 1
    inner_bstr = auth_arr[1][0]
    assert inner_bstr[0] == "bstr"
    digest_arr = cbor_decode_exact(inner_bstr[1])
    assert digest_arr[0] == "array" and len(digest_arr[1]) == 2
    assert digest_arr[1][0] == ("nint", -16)
    assert digest_arr[1][1][0] == "bstr" and len(digest_arr[1][1][1]) == 32
    return digest_arr[1][1][1]


def _extract_suit_digest_bstr(bstr_node: CborNode) -> bytes:
    assert bstr_node[0] == "bstr"
    arr = cbor_decode_exact(bstr_node[1])
    assert arr[0] == "array" and len(arr[1]) == 2
    assert arr[1][0] == ("nint", -16)
    assert arr[1][1][0] == "bstr" and len(arr[1][1][1]) == 32
    return arr[1][1][1]


def compute_sum32le(buf: bytes) -> int:
    """Compute 32-bit little-endian word sum over buf (length must be multiple of 4)."""
    if len(buf) % 4 != 0:
        raise ValueError(f"Buffer length 0x{len(buf):X} not a multiple of 4")
    nwords = len(buf) // 4
    return sum(struct.unpack(f"<{nwords}I", buf)) & 0xFFFFFFFF


# ---------------------------------------------------------------------------
# Synthetic Nordic RFC 9124 SUIT Container Builder
# ---------------------------------------------------------------------------


def _cid_mem(core_id: int, base_addr: int, max_size: int) -> CborNode:
    return (
        "array",
        [
            _bstr_cbor(("tstr", "MEM")),
            _bstr_cbor(("uint", core_id)),
            _bstr_cbor(("uint", base_addr)),
            _bstr_cbor(("uint", max_size)),
        ],
    )


def _cid_cand_mfst() -> CborNode:
    return ("array", [_bstr_cbor(("tstr", "CAND_MFST")), _bstr_cbor(("uint", 0))])


def _cid_cand_img() -> CborNode:
    return ("array", [_bstr_cbor(("tstr", "CAND_IMG")), _bstr_cbor(("uint", 0))])


def _cid_instld_mfst(class_uuid: bytes) -> CborNode:
    return ("array", [_bstr_cbor(("tstr", "INSTLD_MFST")), ("bstr", class_uuid)])


def _build_component_envelope(
    *,
    uri: str,
    payload: bytes,
    core_id: int,
    mram_base: int,
    cmem_limit: int,
    class_uuid: bytes,
    model_name: str,
    model_info: str,
    update_desc: str,
) -> Tuple[bytes, bytes]:
    """
    Build a complete RFC 9124 SUIT component envelope (#radio or #application).
    Returns (encoded_envelope_bytes, manifest_bstr_sha256).
    """
    if len(payload) > cmem_limit:
        raise ValueError(
            f"{uri} payload size {len(payload)} B (0x{len(payload):X}) exceeds "
            f"MRAM partition limit {cmem_limit} B (0x{cmem_limit:X})"
        )

    mem_cid = _cid_mem(core_id, mram_base, cmem_limit)
    payload_sha = hashlib.sha256(payload).digest()
    payload_digest_bstr = _bstr_cbor(_make_suit_digest(payload_sha))

    # suit-text (key 23 in envelope) — standard Nordic NCS sample metadata
    text_map: CborNode = (
        "map",
        [
            (
                ("tstr", "en"),
                (
                    "map",
                    [
                        (
                            mem_cid,
                            (
                                "map",
                                [
                                    (("uint", 1), ("tstr", "Nordic Semiconductor ASA")),
                                    (("uint", 2), ("tstr", model_name)),
                                    (("uint", 3), ("tstr", "nordicsemi.com")),
                                    (("uint", 4), ("tstr", model_info)),
                                    (("uint", 5), ("tstr", update_desc)),
                                    (("uint", 6), ("tstr", "v1.0.0")),
                                ],
                            ),
                        )
                    ],
                ),
            )
        ],
    )
    text_bstr_node = _bstr_cbor(text_map)
    text_sha = hashlib.sha256(cbor_encode(text_bstr_node)).digest()

    # Reusable RFC 9124 try-each sub-sequences
    cond_img_match = _bstr_cbor(("array", [("uint", 3), ("uint", 15)]))
    try_each_verify: CborNode = ("array", [cond_img_match, cond_img_match])

    dir_copy_verify = _bstr_cbor(
        ("array", [("uint", 22), ("uint", 2), ("uint", 3), ("uint", 15)])
    )
    try_each_copy: CborNode = ("array", [dir_copy_verify, dir_copy_verify])

    # suit-common (key 3)
    shared_seq: CborNode = (
        "array",
        [
            ("uint", 12),
            ("uint", 0),
            ("uint", 20),
            (
                "map",
                [
                    (("uint", 1), ("bstr", VENDOR_UUID)),
                    (("uint", 2), ("bstr", class_uuid)),
                    (("uint", 3), payload_digest_bstr),
                    (("uint", 14), ("uint", len(payload))),
                ],
            ),
            ("uint", 1),
            ("uint", 15),
            ("uint", 2),
            ("uint", 15),
        ],
    )
    common_map: CborNode = (
        "map",
        [
            (("uint", 2), ("array", [mem_cid, _cid_cand_img()])),
            (("uint", 4), _bstr_cbor(shared_seq)),
        ],
    )

    # suit-validate (key 7) & suit-invoke (key 9)
    seq_validate: CborNode = (
        "array",
        [("uint", 12), ("uint", 0), ("uint", 15), try_each_verify],
    )
    seq_invoke: CborNode = (
        "array",
        [("uint", 12), ("uint", 0), ("uint", 23), ("uint", 2)],
    )

    # suit-install (key 20)
    seq_install: CborNode = (
        "array",
        [
            ("uint", 12),
            ("uint", 1),
            ("uint", 20),
            ("map", [(("uint", 21), ("tstr", uri)), (("uint", 3), payload_digest_bstr)]),
            ("uint", 21),
            ("uint", 2),
            ("uint", 15),
            try_each_verify,
            ("uint", 12),
            ("uint", 0),
            ("uint", 20),
            ("map", [(("uint", 22), ("uint", 1))]),
            ("uint", 15),
            try_each_copy,
        ],
    )

    # suit-payload-fetch (key 18)
    seq_fetch: CborNode = (
        "array",
        [
            ("uint", 12),
            ("uint", 1),
            ("uint", 20),
            ("map", [(("uint", 21), ("tstr", uri)), (("uint", 3), payload_digest_bstr)]),
            ("uint", 21),
            ("uint", 2),
            ("uint", 15),
            try_each_verify,
        ],
    )

    mfst_map: CborNode = (
        "map",
        [
            (("uint", 1), ("uint", 1)),
            (("uint", 2), ("uint", 1)),
            (("uint", 3), _bstr_cbor(common_map)),
            (("uint", 7), _bstr_cbor(seq_validate)),
            (("uint", 9), _bstr_cbor(seq_invoke)),
            (("uint", 20), _bstr_cbor(seq_install)),
            (("uint", 23), _make_suit_digest(text_sha)),
            (("uint", 18), _bstr_cbor(seq_fetch)),
            (("uint", 5), _cid_instld_mfst(class_uuid)),
        ],
    )
    mfst_bstr_node = _bstr_cbor(mfst_map)
    mfst_sha = hashlib.sha256(cbor_encode(mfst_bstr_node)).digest()

    comp_env: CborNode = (
        "tag",
        (
            107,
            (
                "map",
                [
                    (("uint", 2), _make_auth_wrapper_bstr(mfst_sha)),
                    (("uint", 3), mfst_bstr_node),
                    (("uint", 23), text_bstr_node),
                    (("tstr", uri), ("bstr", payload)),
                ],
            ),
        ),
    )
    return cbor_encode(comp_env), mfst_sha


def _outer_run_seq(uri: str, mfst_sha: bytes) -> CborNode:
    return _bstr_cbor(
        (
            "array",
            [
                ("uint", 12),
                ("uint", 0),
                ("uint", 20),
                (
                    "map",
                    [
                        (("uint", 21), ("tstr", uri)),
                        (("uint", 3), _bstr_cbor(_make_suit_digest(mfst_sha))),
                        (("uint", 13), ("simple", 21)),
                    ],
                ),
                ("uint", 21),
                ("uint", 2),
                ("uint", 3),
                ("uint", 15),
                ("uint", 20),
                ("map", [(("uint", 13), ("simple", 20))]),
                ("uint", 7),
                ("uint", 15),
                ("uint", 11),
                ("uint", 15),
            ],
        )
    )


def _outer_fetch_items(uri: str, mfst_sha: bytes) -> List[CborNode]:
    return [
        ("uint", 12),
        ("uint", 0),
        ("uint", 20),
        (
            "map",
            [
                (("uint", 21), ("tstr", uri)),
                (("uint", 3), _bstr_cbor(_make_suit_digest(mfst_sha))),
            ],
        ),
        ("uint", 21),
        ("uint", 2),
        ("uint", 3),
        ("uint", 15),
    ]


def pack(cpurad_bin: bytes, cpuapp_bin: bytes) -> bytes:
    """
    Pack compiled cpurad and cpuapp raw binaries into a complete 0x9D000-byte
    nRF54H20 RFC 9124 SUIT firmware image with all 19 SHA-256 digests and
    sum32le footer at 0x9CFFC.
    """
    radio_env, radio_mfst_sha = _build_component_envelope(
        uri="#radio",
        payload=cpurad_bin,
        core_id=3,
        mram_base=CPURAD_MRAM_BASE,
        cmem_limit=CPURAD_CMEM_LIMIT,
        class_uuid=RADIO_CLASS_UUID,
        model_name="nRF54H20_cpurad",
        model_info="The nRF54H20 radio core",
        update_desc="Sample radio core FW",
    )
    app_env, app_mfst_sha = _build_component_envelope(
        uri="#application",
        payload=cpuapp_bin,
        core_id=2,
        mram_base=CPUAPP_MRAM_BASE,
        cmem_limit=CPUAPP_CMEM_LIMIT,
        class_uuid=APP_CLASS_UUID,
        model_name="nRF54H20_cpuapp",
        model_info="The nRF54H20 application core",
        update_desc="Sample application core FW",
    )

    outer_common: CborNode = (
        "map",
        [
            (
                ("uint", 2),
                (
                    "array",
                    [
                        _cid_cand_mfst(),
                        _cid_instld_mfst(APP_CLASS_UUID),
                        _cid_instld_mfst(RADIO_CLASS_UUID),
                        _cid_instld_mfst(SYS_CLASS_UUID),
                    ],
                ),
            ),
            (
                ("uint", 4),
                _bstr_cbor(
                    (
                        "array",
                        [
                            ("uint", 12),
                            ("array", [("uint", 1), ("uint", 2)]),
                            ("uint", 20),
                            (
                                "map",
                                [
                                    (("uint", 1), ("bstr", VENDOR_UUID)),
                                    (("uint", 2), ("bstr", ROOT_CLASS_UUID)),
                                ],
                            ),
                            ("uint", 1),
                            ("uint", 15),
                            ("uint", 2),
                            ("uint", 15),
                            ("uint", 12),
                            ("array", [("uint", 3)]),
                            ("uint", 20),
                            (
                                "map",
                                [
                                    (("uint", 1), ("bstr", VENDOR_UUID)),
                                    (("uint", 2), ("bstr", ROOT_CLASS_UUID)),
                                ],
                            ),
                            ("uint", 1),
                            ("uint", 15),
                            ("uint", 2),
                            ("uint", 15),
                        ],
                    )
                ),
            ),
            (
                ("uint", 1),
                (
                    "map",
                    [
                        (("uint", 0), ("map", [])),
                        (("uint", 1), ("map", [])),
                        (("uint", 2), ("map", [])),
                        (("uint", 3), ("map", [])),
                    ],
                ),
            ),
        ],
    )

    outer_val_invoke = _bstr_cbor(
        (
            "array",
            [
                ("uint", 12),
                ("array", [("uint", 1), ("uint", 2)]),
                ("uint", 7),
                ("uint", 15),
                ("uint", 11),
                ("uint", 15),
            ],
        )
    )

    run_radio = _outer_run_seq("#radio", radio_mfst_sha)
    run_app = _outer_run_seq("#application", app_mfst_sha)

    outer_install = _bstr_cbor(
        (
            "array",
            [
                ("uint", 12),
                ("uint", 0),
                ("uint", 32),
                run_radio,
                ("uint", 32),
                run_app,
            ],
        )
    )

    fetch_radio = _outer_fetch_items("#radio", radio_mfst_sha)
    fetch_app = _outer_fetch_items("#application", app_mfst_sha)
    ver_cond = _bstr_cbor(
        ("array", [("uint", 2), ("array", [("uint", 0), ("uint", 8), ("uint", 0)])])
    )
    outer_fetch = _bstr_cbor(
        (
            "array",
            [
                ("uint", 12),
                ("uint", 3),
                ("uint", 20),
                ("map", [(("uint", 28), ver_cond)]),
                ("uint", 28),
                ("uint", 15),
                ("uint", 15),
                (
                    "array",
                    [
                        _bstr_cbor(("array", fetch_radio + fetch_app)),
                        _bstr_cbor(("array", fetch_radio)),
                        _bstr_cbor(("array", fetch_app)),
                    ],
                ),
                ("uint", 32),
                run_radio,
                ("uint", 32),
                run_app,
            ],
        )
    )

    outer_mfst: CborNode = (
        "map",
        [
            (("uint", 1), ("uint", 1)),
            (("uint", 2), ("uint", 1)),
            (("uint", 3), _bstr_cbor(outer_common)),
            (("uint", 7), outer_val_invoke),
            (("uint", 9), outer_val_invoke),
            (("uint", 20), outer_install),
            (("uint", 18), outer_fetch),
            (("uint", 5), _cid_instld_mfst(ROOT_CLASS_UUID)),
        ],
    )
    outer_mfst_bstr = _bstr_cbor(outer_mfst)
    outer_mfst_sha = hashlib.sha256(cbor_encode(outer_mfst_bstr)).digest()

    outer_env: CborNode = (
        "tag",
        (
            107,
            (
                "map",
                [
                    (("uint", 2), _make_auth_wrapper_bstr(outer_mfst_sha)),
                    (("uint", 3), outer_mfst_bstr),
                    (("tstr", "#radio"), ("bstr", radio_env)),
                    (("tstr", "#application"), ("bstr", app_env)),
                ],
            ),
        ),
    )

    body = cbor_encode(outer_env)
    if len(body) > SUM32_OFFSET:
        raise ValueError(f"Packed SUIT envelope 0x{len(body):X} exceeds 0x{SUM32_OFFSET:X}")

    padded = body + b"\x00" * (SUM32_OFFSET - len(body))
    checksum = compute_sum32le(padded)
    return padded + struct.pack("<I", checksum)


# ---------------------------------------------------------------------------
# Unpacker & Independent 19-Digest Verifier
# ---------------------------------------------------------------------------


def unpack_suit(blob: bytes) -> Tuple[bytes, bytes, Dict[str, Any]]:
    """Extract raw (cpurad_bytes, cpuapp_bytes, metadata) from a 0x9D000 SUIT image."""
    if len(blob) != TOTAL_FW_SIZE:
        raise ValueError(f"Expected 0x{TOTAL_FW_SIZE:X} bytes, got 0x{len(blob):X}")

    outer_tag, root_end = cbor_decode(blob, 0)
    assert outer_tag[0] == "tag" and outer_tag[1][0] == 107
    outer_map = outer_tag[1][1]

    radio_env_bstr = _map_get(outer_map, ("tstr", "#radio"))
    app_env_bstr = _map_get(outer_map, ("tstr", "#application"))
    assert radio_env_bstr[0] == "bstr" and app_env_bstr[0] == "bstr"

    radio_tag = cbor_decode_exact(radio_env_bstr[1])
    assert radio_tag[0] == "tag" and radio_tag[1][0] == 107
    cpurad_node = _map_get(radio_tag[1][1], ("tstr", "#radio"))
    assert cpurad_node[0] == "bstr"

    app_tag = cbor_decode_exact(app_env_bstr[1])
    assert app_tag[0] == "tag" and app_tag[1][0] == 107
    cpuapp_node = _map_get(app_tag[1][1], ("tstr", "#application"))
    assert cpuapp_node[0] == "bstr"

    meta = {
        "root_end": root_end,
        "cpurad_len": len(cpurad_node[1]),
        "cpuapp_len": len(cpuapp_node[1]),
        "sum32le": struct.unpack_from("<I", blob, SUM32_OFFSET)[0],
    }
    return cpurad_node[1], cpuapp_node[1], meta


def verify_suit(blob: bytes) -> Dict[str, Any]:
    """
    Independently verify every structural invariant, all 19 SHA-256 digests,
    image-size fields, partition limits, zero padding, and sum32le footer.
    Raises AssertionError on any mismatch.
    """
    assert len(blob) == TOTAL_FW_SIZE, f"Wrong file size: 0x{len(blob):X}"

    stored_sum = struct.unpack_from("<I", blob, SUM32_OFFSET)[0]
    calc_sum = compute_sum32le(blob[:SUM32_OFFSET])
    assert stored_sum == calc_sum, (
        f"sum32le mismatch: stored=0x{stored_sum:08X} calc=0x{calc_sum:08X}"
    )

    outer_tag, root_end = cbor_decode(blob, 0)
    assert outer_tag[0] == "tag" and outer_tag[1][0] == 107
    assert all(b == 0 for b in blob[root_end:SUM32_OFFSET]), (
        "Non-zero padding after SUIT envelope"
    )
    outer_map = outer_tag[1][1]

    outer_auth_sha = _extract_auth_digest(_map_get(outer_map, ("uint", 2)))
    outer_mfst_bstr_node = _map_get(outer_map, ("uint", 3))
    calc_outer_mfst_sha = hashlib.sha256(cbor_encode(outer_mfst_bstr_node)).digest()
    assert outer_auth_sha == calc_outer_mfst_sha, "Outer auth SHA-256 mismatch"

    verified_digests = 1
    comp_mfst_shas: Dict[str, bytes] = {}
    comp_sizes: Dict[str, int] = {}

    for uri, limit in (("#radio", CPURAD_CMEM_LIMIT), ("#application", CPUAPP_CMEM_LIMIT)):
        env_bstr = _map_get(outer_map, ("tstr", uri))
        assert env_bstr[0] == "bstr"
        comp_tag = cbor_decode_exact(env_bstr[1])
        assert comp_tag[0] == "tag" and comp_tag[1][0] == 107
        comp_map = comp_tag[1][1]

        payload = _map_get(comp_map, ("tstr", uri))[1]
        assert len(payload) <= limit, f"{uri} size 0x{len(payload):X} > 0x{limit:X}"
        comp_sizes[uri] = len(payload)
        payload_sha = hashlib.sha256(payload).digest()

        text_bstr_node = _map_get(comp_map, ("uint", 23))
        text_sha = hashlib.sha256(cbor_encode(text_bstr_node)).digest()

        mfst_bstr_node = _map_get(comp_map, ("uint", 3))
        mfst_sha = hashlib.sha256(cbor_encode(mfst_bstr_node)).digest()
        comp_mfst_shas[uri] = mfst_sha

        auth_sha = _extract_auth_digest(_map_get(comp_map, ("uint", 2)))
        assert auth_sha == mfst_sha, f"{uri} auth SHA-256 mismatch"
        verified_digests += 1

        mfst_map = cbor_decode_exact(mfst_bstr_node[1])
        text_dig = _map_get(mfst_map, ("uint", 23))
        assert text_dig == _make_suit_digest(text_sha), f"{uri} text SHA-256 mismatch"
        verified_digests += 1

        common_map = cbor_decode_exact(_map_get(mfst_map, ("uint", 3))[1])
        shared_seq = cbor_decode_exact(_map_get(common_map, ("uint", 4))[1])
        found_shared_dig = 0
        found_shared_sz = 0

        def check_seq(n: CborNode, expected_uri: str | None) -> int:
            nonlocal found_shared_dig, found_shared_sz
            hits = 0
            kind, val = n
            if kind == "map":
                km = {k: v for k, v in val}
                if ("uint", 3) in km:
                    u = km.get(("uint", 21))
                    if expected_uri is None:
                        got = _extract_suit_digest_bstr(km[("uint", 3)])
                        assert got == payload_sha, f"{uri} shared digest mismatch"
                        found_shared_dig += 1
                        hits += 1
                    elif u == ("tstr", expected_uri):
                        got = _extract_suit_digest_bstr(km[("uint", 3)])
                        assert got == payload_sha, f"{uri} cmd digest mismatch"
                        hits += 1
                if expected_uri is None and ("uint", 14) in km:
                    assert km[("uint", 14)] == ("uint", len(payload)), (
                        f"{uri} image-size mismatch: {km[('uint', 14)]} != {len(payload)}"
                    )
                    found_shared_sz += 1
                for _, v in val:
                    hits += check_seq(v, expected_uri)
            elif kind == "array":
                for it in val:
                    hits += check_seq(it, expected_uri)
            elif kind == "bstr" and len(val) >= 20:
                try:
                    sub = cbor_decode_exact(val)
                    if sub[0] == "array" and len(sub[1]) >= 4:
                        hits += check_seq(sub, expected_uri)
                except Exception:
                    pass
            return hits

        check_seq(shared_seq, None)
        assert found_shared_dig == 1 and found_shared_sz == 1
        verified_digests += 1

        cmd_hits = 0
        for sk in (20, 18):
            cmd_hits += check_seq(cbor_decode_exact(_map_get(mfst_map, ("uint", sk))[1]), uri)
        assert cmd_hits == 2, f"{uri} expected 2 cmd digests, got {cmd_hits}"
        verified_digests += cmd_hits

    outer_mfst_map = cbor_decode_exact(outer_mfst_bstr_node[1])
    outer_hits: Dict[str, int] = {"#radio": 0, "#application": 0}

    def check_outer(n: CborNode) -> None:
        kind, val = n
        if kind == "map":
            km = {k: v for k, v in val}
            if ("uint", 21) in km and ("uint", 3) in km:
                u = km[("uint", 21)][1]
                assert u in comp_mfst_shas, f"Unexpected URI {u}"
                got = _extract_suit_digest_bstr(km[("uint", 3)])
                assert got == comp_mfst_shas[u], f"Outer manifest digest mismatch for {u}"
                outer_hits[u] += 1
            for _, v in val:
                check_outer(v)
        elif kind == "array":
            for it in val:
                check_outer(it)
        elif kind == "bstr" and len(val) >= 20:
            try:
                sub = cbor_decode_exact(val)
                if sub[0] == "array" and len(sub[1]) >= 4:
                    check_outer(sub)
            except Exception:
                pass

    for sk in (20, 18):
        check_outer(cbor_decode_exact(_map_get(outer_mfst_map, ("uint", sk))[1]))

    assert outer_hits["#radio"] == 4, f"Expected 4 outer #radio digests, got {outer_hits}"
    assert outer_hits["#application"] == 4, f"Expected 4 outer #app digests, got {outer_hits}"
    verified_digests += 8

    assert verified_digests == 19, f"Expected 19 total digests, verified {verified_digests}"

    return {
        "total_size": len(blob),
        "envelope_end": root_end,
        "cpurad_size": comp_sizes["#radio"],
        "cpuapp_size": comp_sizes["#application"],
        "verified_digests": verified_digests,
        "sum32le": stored_sum,
        "outer_manifest_sha256": calc_outer_mfst_sha.hex(),
        "radio_manifest_sha256": comp_mfst_shas["#radio"].hex(),
        "app_manifest_sha256": comp_mfst_shas["#application"].hex(),
        "file_sha256": hashlib.sha256(blob).hexdigest(),
    }


def main(argv: List[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Pack or verify dual-core nRF54H20 RFC 9124 SUIT firmware images."
    )
    ap.add_argument("--cpurad", type=pathlib.Path, help="Compiled cpurad zephyr.bin")
    ap.add_argument("--cpuapp", type=pathlib.Path, help="Compiled cpuapp zephyr.bin")
    ap.add_argument("--out", type=pathlib.Path, help="Output 0x9D000 SUIT .bin path")
    ap.add_argument(
        "--verify",
        type=pathlib.Path,
        help="Verify an existing 0x9D000 SUIT .bin image without packing",
    )
    ap.add_argument(
        "--verify-sha256",
        type=str,
        default=None,
        help="Assert output (or verified) file SHA-256 matches this exact hex digest",
    )
    args = ap.parse_args(argv)

    if args.verify is not None:
        blob = args.verify.read_bytes()
        vinfo = verify_suit(blob)
        print(f"[SUIT VERIFY] {args.verify}")
        print(f"  total_size       = {vinfo['total_size']} B (0x{vinfo['total_size']:X})")
        print(
            f"  cpurad_size      = {vinfo['cpurad_size']} B / {CPURAD_CMEM_LIMIT} B "
            f"(free {CPURAD_CMEM_LIMIT - vinfo['cpurad_size']} B)"
        )
        print(
            f"  cpuapp_size      = {vinfo['cpuapp_size']} B / {CPUAPP_CMEM_LIMIT} B "
            f"(free {CPUAPP_CMEM_LIMIT - vinfo['cpuapp_size']} B)"
        )
        print(f"  verified_digests = {vinfo['verified_digests']}/19 PASS")
        print(f"  sum32le          = 0x{vinfo['sum32le']:08X}")
        print(f"  file_sha256      = {vinfo['file_sha256']}")
        if args.verify_sha256:
            exp = args.verify_sha256.strip().lower()
            if vinfo["file_sha256"] != exp:
                print(f"ERROR: SHA-256 mismatch! expected={exp}", file=sys.stderr)
                return 1
            print("  sha256_check     = EXACT MATCH")
        return 0

    if not (args.cpurad and args.cpuapp and args.out):
        ap.error("--cpurad, --cpuapp, and --out are required unless --verify is used")

    rad_bin = args.cpurad.read_bytes()
    app_bin = args.cpuapp.read_bytes()
    packed = pack(rad_bin, app_bin)
    vinfo = verify_suit(packed)

    if args.verify_sha256:
        exp = args.verify_sha256.strip().lower()
        if vinfo["file_sha256"] != exp:
            print(
                f"ERROR: Packed SHA-256 mismatch!\n"
                f"  expected = {exp}\n"
                f"  actual   = {vinfo['file_sha256']}",
                file=sys.stderr,
            )
            return 1

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(packed)

    print(f"[SUIT PACK] {args.out}")
    print(f"  total_size       = {vinfo['total_size']} B (0x{vinfo['total_size']:X})")
    print(
        f"  cpurad_size      = {vinfo['cpurad_size']} B / {CPURAD_CMEM_LIMIT} B "
        f"(free {CPURAD_CMEM_LIMIT - vinfo['cpurad_size']} B)"
    )
    print(
        f"  cpuapp_size      = {vinfo['cpuapp_size']} B / {CPUAPP_CMEM_LIMIT} B "
        f"(free {CPUAPP_CMEM_LIMIT - vinfo['cpuapp_size']} B)"
    )
    print(f"  verified_digests = {vinfo['verified_digests']}/19 PASS")
    print(f"  sum32le          = 0x{vinfo['sum32le']:08X}")
    print(f"  file_sha256      = {vinfo['file_sha256']}")
    print(f"  cpurad_sha256    = {hashlib.sha256(rad_bin).hexdigest()}")
    print(f"  cpuapp_sha256    = {hashlib.sha256(app_bin).hexdigest()}")
    if args.verify_sha256:
        print("  sha256_check     = EXACT MATCH")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
