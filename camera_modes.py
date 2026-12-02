"""Read DirectShow advertised camera modes. Does not change device settings."""
import ctypes as C
import json
import struct
import uuid
from pathlib import Path

P = C.c_void_p
I = C.c_int32
U = C.c_uint32
ole = C.OleDLL("ole32")
automation = C.OleDLL("oleaut32")
ole.CoTaskMemFree.argtypes = [P]


class GUID(C.Structure):
    _fields_ = [("data", C.c_ubyte * 16)]

    def __init__(self, value):
        super().__init__()
        self.data[:] = uuid.UUID(value).bytes_le


class MediaType(C.Structure):
    _fields_ = [("major", GUID), ("subtype", GUID), ("fixed", I),
                ("temporal", I), ("sample_size", U), ("format", GUID),
                ("unknown", P), ("format_size", U), ("format_data", P)]


class Size(C.Structure):
    _fields_ = [("x", I), ("y", I)]


class Caps(C.Structure):
    _fields_ = [("guid", GUID), ("standard", U), ("input", Size),
                ("min_crop", Size), ("max_crop", Size),
                ("crop_x", I), ("crop_y", I), ("align_x", I), ("align_y", I),
                ("min_output", Size), ("max_output", Size),
                ("gran_x", I), ("gran_y", I), ("stretch_x", I), ("stretch_y", I),
                ("shrink_x", I), ("shrink_y", I),
                ("min_interval", C.c_int64), ("max_interval", C.c_int64),
                ("min_bitrate", I), ("max_bitrate", I)]


def call(obj, slot, types, *args):
    table = C.cast(obj, C.POINTER(C.POINTER(P))).contents
    return C.WINFUNCTYPE(I, P, *types)(table[slot])(obj, *args)


def checked(hr):
    if hr < 0:
        raise OSError(f"COM HRESULT 0x{hr & 0xffffffff:08x}")


def release(obj):
    if obj:
        call(obj, 2, [])


def query(obj, iid):
    result = P()
    checked(call(obj, 0, [P, P], C.byref(GUID(iid)), C.byref(result)))
    return result


def property_value(moniker, key):
    bag = P()
    hr = call(moniker, 9, [P, P, P, P], None, None,
              C.byref(GUID("55272a00-42cb-11ce-8135-00aa004bb851")), C.byref(bag))
    if hr < 0:
        return None
    value = C.create_string_buffer(24)
    try:
        hr = call(bag, 3, [C.c_wchar_p, P, P], key, value, None)
        if hr >= 0 and C.c_uint16.from_buffer(value).value == 8:
            return C.wstring_at(P.from_buffer(value, 8).value)
    finally:
        automation.VariantClear(C.byref(value))
        release(bag)


def modes_for(moniker):
    camera, pins = P(), P()
    modes = []
    try:
        checked(call(moniker, 8, [P, P, P, P], None, None,
                     C.byref(GUID("56a86895-0ad4-11ce-b03a-0020af0ba770")), C.byref(camera)))
        checked(call(camera, 10, [P], C.byref(pins)))
        while True:
            pin, fetched = P(), U()
            if call(pins, 3, [U, P, P], 1, C.byref(pin), C.byref(fetched)) != 0:
                break
            config = None
            try:
                config = query(pin, "c6e13340-30ac-11d0-a18c-00a0c9118956")
                count, size = I(), I()
                checked(call(config, 5, [P, P], C.byref(count), C.byref(size)))
                for index in range(count.value):
                    media = P()
                    caps = C.create_string_buffer(max(size.value, C.sizeof(Caps)))
                    hr = call(config, 6, [I, P, P], index, C.byref(media), caps)
                    if hr < 0 or not media:
                        continue
                    mt = C.cast(media, C.POINTER(MediaType)).contents
                    try:
                        format_id = str(uuid.UUID(bytes_le=bytes(mt.format.data)))
                        offset = {"05589f80-c356-11ce-bf01-00aa0055595a": 48,
                                  "f72a76a0-eb0a-11d0-ace4-0000c0cc16ba": 72}.get(format_id)
                        if offset is None or mt.format_size < offset + 40:
                            continue
                        raw = C.string_at(mt.format_data, mt.format_size)
                        width, height = struct.unpack_from("<ii", raw, offset + 4)
                        interval = struct.unpack_from("<q", raw, 40)[0]
                        limits = Caps.from_buffer(caps)
                        fourcc = raw[offset + 16:offset + 20].decode("ascii", errors="replace")
                        modes.append(dict(width=width, height=abs(height), format=fourcc,
                                          default_fps=round(1e7 / interval, 3) if interval > 0 else None,
                                          max_fps=round(1e7 / limits.min_interval, 3) if limits.min_interval > 0 else None,
                                          min_fps=round(1e7 / limits.max_interval, 3) if limits.max_interval > 0 else None))
                    finally:
                        if mt.unknown:
                            release(mt.unknown)
                        ole.CoTaskMemFree(mt.format_data)
                        ole.CoTaskMemFree(media)
            except OSError:
                pass  # Non-video and non-configurable pins are expected.
            finally:
                release(config)
                release(pin)
    finally:
        release(pins)
        release(camera)
    return [dict(t) for t in sorted({tuple(m.items()) for m in modes}, key=str)]


def main():
    selected = json.loads(Path("settings.json").read_text("utf-8"))["camera_index"]
    checked(ole.CoInitializeEx(None, 2))
    devices, enumerator = P(), P()
    result = []
    try:
        checked(ole.CoCreateInstance(C.byref(GUID("62be5d10-60eb-11d0-bd3b-00a0c911ce86")),
                                    None, 1, C.byref(GUID("29840822-5b84-11d0-bd3b-00a0c911ce86")), C.byref(devices)))
        checked(call(devices, 3, [P, P, U], C.byref(GUID("860bb310-5d01-11d0-bd3b-00a0c911ce86")),
                     C.byref(enumerator), 0))
        index = 0
        while enumerator:
            moniker, fetched = P(), U()
            if call(enumerator, 3, [U, P, P], 1, C.byref(moniker), C.byref(fetched)) != 0:
                break
            try:
                entry = dict(index=index, name=property_value(moniker, "FriendlyName"),
                             selected=index == selected)
                if index == selected:
                    entry["device_path"] = property_value(moniker, "DevicePath")
                    entry["modes"] = modes_for(moniker)
                result.append(entry)
            finally:
                release(moniker)
            index += 1
    finally:
        release(enumerator)
        release(devices)
        ole.CoUninitialize()
    output = json.dumps(result, indent=2, ensure_ascii=False)
    Path("camera-modes.json").write_text(output, "utf-8")
    print(output)


if __name__ == "__main__":
    main()
