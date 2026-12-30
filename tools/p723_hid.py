#!/usr/bin/env python3
"""
Shared Windows Win32 ctypes HID transport for ASUS ROG Harpe II Ace (P723).

Platform: Windows only (uses native Win32 setupapi.dll, hid.dll, kernel32.dll
with zero third-party pip dependencies).
Target interface: USB Wired Mode VID 0x0B05, PID 0x1C69, UsagePage 0xFF01.
"""

from __future__ import annotations

import ctypes
import struct
import sys
from typing import Optional, Tuple

VID = 0x0B05
PID_NORMAL = 0x1C69
PID_DFU = 0x1C6A
USAGE_PAGE_CTRL = 0xFF01

if sys.platform != "win32":
    raise RuntimeError(
        "tools/p723_hid.py uses the Windows Win32 HID API (ctypes) and requires Windows."
    )

from ctypes import wintypes  # noqa: E402

kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
hid = ctypes.WinDLL("hid", use_last_error=True)
setupapi = ctypes.WinDLL("setupapi", use_last_error=True)


class GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", wintypes.DWORD),
        ("Data2", wintypes.WORD),
        ("Data3", wintypes.WORD),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
    _fields_ = [
        ("cbSize", wintypes.DWORD),
        ("InterfaceClassGuid", GUID),
        ("Flags", wintypes.DWORD),
        ("Reserved", ctypes.c_void_p),
    ]


class HIDD_ATTRIBUTES(ctypes.Structure):
    _fields_ = [
        ("Size", wintypes.ULONG),
        ("VendorID", wintypes.USHORT),
        ("ProductID", wintypes.USHORT),
        ("VersionNumber", wintypes.USHORT),
    ]


class HIDP_CAPS(ctypes.Structure):
    _fields_ = [
        ("Usage", wintypes.USHORT),
        ("UsagePage", wintypes.USHORT),
        ("InputReportByteLength", wintypes.USHORT),
        ("OutputReportByteLength", wintypes.USHORT),
        ("FeatureReportByteLength", wintypes.USHORT),
        ("Reserved", wintypes.USHORT * 17),
        ("NumberLinkCollectionNodes", wintypes.USHORT),
        ("NumberInputButtonCaps", wintypes.USHORT),
        ("NumberInputValueCaps", wintypes.USHORT),
        ("NumberInputDataIndices", wintypes.USHORT),
        ("NumberOutputButtonCaps", wintypes.USHORT),
        ("NumberOutputValueCaps", wintypes.USHORT),
        ("NumberOutputDataIndices", wintypes.USHORT),
        ("NumberFeatureButtonCaps", wintypes.USHORT),
        ("NumberFeatureValueCaps", wintypes.USHORT),
        ("NumberFeatureDataIndices", wintypes.USHORT),
    ]


class OVERLAPPED(ctypes.Structure):
    _fields_ = [
        ("Internal", ctypes.c_void_p),
        ("InternalHigh", ctypes.c_void_p),
        ("Offset", wintypes.DWORD),
        ("OffsetHigh", wintypes.DWORD),
        ("hEvent", wintypes.HANDLE),
    ]


setupapi.SetupDiGetClassDevsW.restype = ctypes.c_void_p
setupapi.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]
setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
    ctypes.c_void_p,
    ctypes.c_void_p,
    ctypes.POINTER(GUID),
    wintypes.DWORD,
    ctypes.POINTER(SP_DEVICE_INTERFACE_DATA),
]
setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(SP_DEVICE_INTERFACE_DATA),
    ctypes.c_void_p,
    wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD),
    ctypes.c_void_p,
]

kernel32.CreateFileW.restype = wintypes.HANDLE
kernel32.CreateEventW.restype = wintypes.HANDLE
kernel32.CreateEventW.argtypes = [
    ctypes.c_void_p,
    wintypes.BOOL,
    wintypes.BOOL,
    wintypes.LPCWSTR,
]
kernel32.CreateFileW.argtypes = [
    wintypes.LPCWSTR,
    wintypes.DWORD,
    wintypes.DWORD,
    ctypes.c_void_p,
    wintypes.DWORD,
    wintypes.DWORD,
    wintypes.HANDLE,
]
hid.HidD_GetPreparsedData.argtypes = [wintypes.HANDLE, ctypes.POINTER(ctypes.c_void_p)]
hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.POINTER(HIDP_CAPS)]
hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]
hid.HidD_GetAttributes.argtypes = [wintypes.HANDLE, ctypes.POINTER(HIDD_ATTRIBUTES)]
kernel32.WriteFile.argtypes = [
    wintypes.HANDLE,
    ctypes.c_void_p,
    wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD),
    ctypes.POINTER(OVERLAPPED),
]
kernel32.ReadFile.argtypes = [
    wintypes.HANDLE,
    ctypes.c_void_p,
    wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD),
    ctypes.POINTER(OVERLAPPED),
]
kernel32.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
kernel32.GetOverlappedResult.argtypes = [
    wintypes.HANDLE,
    ctypes.POINTER(OVERLAPPED),
    ctypes.POINTER(wintypes.DWORD),
    wintypes.BOOL,
]
kernel32.CancelIo.argtypes = [wintypes.HANDLE]
kernel32.CloseHandle.argtypes = [wintypes.HANDLE]

INVALID_HANDLE = wintypes.HANDLE(-1).value
ERROR_IO_PENDING = 997


def open_mouse_ctrl(
    vid: int = VID,
    pid: int = PID_NORMAL,
    usage_page: int = USAGE_PAGE_CTRL,
) -> Optional[Tuple[int, int, int, str]]:
    """
    Open the P723 vendor control HID interface (VID 0x0B05, PID 0x1C69, UP 0xFF01).
    Returns (handle, input_report_len, output_report_len, device_path) or None.
    """
    guid = GUID()
    hid.HidD_GetHidGuid(ctypes.byref(guid))
    hdev = setupapi.SetupDiGetClassDevsW(ctypes.byref(guid), None, None, 0x12)
    vid_tag = f"vid_{vid:04x}"
    pid_tag = f"pid_{pid:04x}"
    idx = 0
    found = None

    while True:
        did = SP_DEVICE_INTERFACE_DATA()
        did.cbSize = ctypes.sizeof(did)
        if not setupapi.SetupDiEnumDeviceInterfaces(
            hdev, None, ctypes.byref(guid), idx, ctypes.byref(did)
        ):
            break
        idx += 1
        req = wintypes.DWORD(0)
        setupapi.SetupDiGetDeviceInterfaceDetailW(
            hdev, ctypes.byref(did), None, 0, ctypes.byref(req), None
        )
        if req.value == 0:
            continue
        buf = ctypes.create_string_buffer(req.value)
        # cbSize of SP_DEVICE_INTERFACE_DETAIL_DATA_W is 8 on 64-bit Windows, 6 on 32-bit
        cb_size = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
        ctypes.memmove(buf, struct.pack("<I", cb_size), 4)
        if setupapi.SetupDiGetDeviceInterfaceDetailW(
            hdev, ctypes.byref(did), buf, req.value, None, None
        ):
            path = ctypes.wstring_at(ctypes.addressof(buf) + 4)
            low = path.lower()
            if vid_tag in low and pid_tag in low:
                h = kernel32.CreateFileW(
                    path, 0xC0000000, 3, None, 3, 0x40000000, None
                )
                if h != INVALID_HANDLE:
                    pp = ctypes.c_void_p()
                    caps = HIDP_CAPS()
                    if hid.HidD_GetPreparsedData(h, ctypes.byref(pp)):
                        hid.HidP_GetCaps(pp, ctypes.byref(caps))
                        hid.HidD_FreePreparsedData(pp)
                    if caps.UsagePage == usage_page:
                        found = (
                            h,
                            caps.InputReportByteLength,
                            caps.OutputReportByteLength,
                            path,
                        )
                        break
                    kernel32.CloseHandle(h)

    setupapi.SetupDiDestroyDeviceInfoList(hdev)
    return found


def write_report(h: int, out_len: int, payload: bytes, timeout_ms: int = 1200) -> int:
    """Send a single HID output report (auto-prefixes 0x00 Report ID when out_len == 65)."""
    buf = bytearray(out_len)
    if out_len == 65:
        buf[0] = 0x00
        buf[1 : 1 + len(payload)] = payload[:64]
    else:
        buf[: len(payload)] = payload[:out_len]

    ev_w = kernel32.CreateEventW(None, True, False, None)
    ov_w = OVERLAPPED()
    ov_w.hEvent = ev_w
    written = wintypes.DWORD(0)
    raw_out = (ctypes.c_ubyte * out_len)(*buf)
    try:
        ok = kernel32.WriteFile(
            h, raw_out, out_len, ctypes.byref(written), ctypes.byref(ov_w)
        )
        if not ok and ctypes.get_last_error() == ERROR_IO_PENDING:
            if kernel32.WaitForSingleObject(ev_w, timeout_ms) == 0:
                kernel32.GetOverlappedResult(
                    h, ctypes.byref(ov_w), ctypes.byref(written), False
                )
            else:
                kernel32.CancelIo(h)
    finally:
        kernel32.CloseHandle(ev_w)
    return written.value


def xfer(
    h: int,
    in_len: int,
    out_len: int,
    payload: bytes,
    timeout_ms: int = 1200,
) -> bytes:
    """Send a HID output command and read back the 64-byte HID input response."""
    write_report(h, out_len, payload, timeout_ms=timeout_ms)

    ev_r = kernel32.CreateEventW(None, True, False, None)
    ov_r = OVERLAPPED()
    ov_r.hEvent = ev_r
    raw_in = (ctypes.c_ubyte * in_len)()
    read = wintypes.DWORD(0)
    try:
        ok = kernel32.ReadFile(
            h, raw_in, in_len, ctypes.byref(read), ctypes.byref(ov_r)
        )
        if not ok and ctypes.get_last_error() == ERROR_IO_PENDING:
            if kernel32.WaitForSingleObject(ev_r, timeout_ms) == 0:
                kernel32.GetOverlappedResult(
                    h, ctypes.byref(ov_r), ctypes.byref(read), False
                )
            else:
                kernel32.CancelIo(h)
    finally:
        kernel32.CloseHandle(ev_r)

    data = bytes(raw_in[: read.value])
    if in_len == 65 and len(data) == 65:
        data = data[1:]
    return data


class P723HidDevice:
    """Context manager wrapping a Win32 HID handle to a wired ROG Harpe II Ace."""

    def __init__(self, vid: int = VID, pid: int = PID_NORMAL) -> None:
        dev = open_mouse_ctrl(vid=vid, pid=pid)
        if not dev:
            raise RuntimeError(
                f"ROG Harpe II Ace USB (VID_0x{vid:04X} PID_0x{pid:04X} "
                f"UsagePage=0x{USAGE_PAGE_CTRL:04X}) not found. "
                f"Connect the mouse via USB cable in wired mode."
            )
        self.handle, self.in_len, self.out_len, self.path = dev
        self._closed = False

    def __enter__(self) -> "P723HidDevice":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        if not self._closed:
            kernel32.CloseHandle(self.handle)
            self._closed = True

    def write(self, payload: bytes, timeout_ms: int = 1200) -> int:
        return write_report(self.handle, self.out_len, payload, timeout_ms=timeout_ms)

    def xfer(self, payload: bytes, timeout_ms: int = 1200) -> bytes:
        return xfer(
            self.handle, self.in_len, self.out_len, payload, timeout_ms=timeout_ms
        )

    def unlock_diag(self) -> bytes:
        return self.xfer(bytes([0xFA, 0x00, 0xD3, 0xA5]))

    def lock_diag(self) -> bytes:
        return self.xfer(bytes([0xFA, 0x00, 0x00, 0x00]))
