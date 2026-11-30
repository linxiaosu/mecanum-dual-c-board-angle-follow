"""Read-only CD42/v1 (1536 bytes) and MR42/v1 (128 bytes) decoders.

CD42: header[0:32], start/first/end[32:416] (128 each), first abnormal
pre-HAL IRQ[416:480], oldest-to-newest 64 x 16-byte events[480:1504],
services/maxTEC/maxREC/maxDepth/IRQs/abnormalObservations/overwritten[1504:1532],
CRC32[1532:1536]. All integers little endian. First means first OBSERVED
abnormality, which may already be present at CaptureStart; it is not proof
of a physical cause. LEC and ErrorCode are not event counters.
"""
import struct
import zlib

SNAPSHOT_FIELDS = ("tick_ms", "esr", "tsr", "rf0r", "msr", "mcr", "ier", "btr", "hal_error_code",
    "rx", "tx", "busy", "arbitration", "tx_error", "overflow", "invalid", "depth", "peak", "failed",
    "tx_age_ms", "last_error_code", "diag_rx", "diag_tx", "diag_dropped", "diag_error", "waiting_born_ms",
    "flight_born_ms", "flight_submitted_ms", "flight_mailbox", "transport_flags", "active_since_ms", "cause")
IRQ_FIELDS = SNAPSHOT_FIELDS[:9] + ("depth", "rx", "tx", "flight_mailbox", "waiting_valid", "failed", "reserved")
EVENT_KINDS = {1: "control_rx", 2: "control_tx_submitted", 3: "control_tx_complete",
               4: "control_tx_submit_error", 5: "control_tx_queued", 6: "transport_fault"}
LEC_NAMES = {0:"no_error", 1:"stuff", 2:"form", 3:"ack", 4:"bit_recessive", 5:"bit_dominant", 6:"crc", 7:"software_set"}

def _esr(value):
    lec = (value >> 4) & 7
    return {"tec": (value >> 16) & 255, "rec": (value >> 24) & 255, "lec": lec,
            "lec_name": LEC_NAMES[lec], "warning": bool(value & 1),
            "passive": bool(value & 2), "bus_off": bool(value & 4)}

def decode_can_capture(blob):
    if len(blob) != 1536 or blob[:4] != b"CD42" or blob[4] != 1 or blob[5] not in (1,2):
        raise ValueError("CAN capture format/role/length mismatch")
    if zlib.crc32(blob[:1532]) != struct.unpack_from("<I",blob,1532)[0]:
        raise ValueError("CAN capture CRC32 mismatch")
    flags, capacity = blob[6:8]
    start, end, cause, total, count, exported = struct.unpack_from("<6I",blob,8)
    if flags & ~15 or capacity != 64 or count > capacity or total < count:
        raise ValueError("CAN capture header invalid")
    if (flags & 14) and not (flags & 1):
        raise ValueError("CAN capture validity flags invalid")
    out = {"schema":1,"role":blob[5],"started":bool(flags & 1),"frozen":bool(flags & 2),
           "first_observed_valid":bool(flags & 4),"irq_valid":bool(flags & 8),
           "start_tick_ms":start,"freeze_tick_ms":end,"cause":cause,"total_events":total,
           "event_count":count,"exported_tick_ms":exported,"capacity":capacity,
           "note":"First observed evidence can predate this run; compare start. LEC is not an error count."}
    for name, offset, valid in (("start",32,flags & 1),("first_observed",160,flags & 4),("end",288,flags & 2)):
        item = dict(zip(SNAPSHOT_FIELDS,struct.unpack_from("<32I",blob,offset))) if valid else None
        if item is not None:item["esr_decoded"] = _esr(item["esr"])
        out[name] = item
    out["first_abnormal_irq"] = dict(zip(IRQ_FIELDS,struct.unpack_from("<16I",blob,416))) if flags & 8 else None
    if out["first_abnormal_irq"] is not None:out["first_abnormal_irq"]["esr_decoded"] = _esr(out["first_abnormal_irq"]["esr"])
    events=[]
    for i in range(count):
        tick,kind,result,mailbox = struct.unpack_from("<IBBH",blob,480+16*i)
        if kind not in EVENT_KINDS:raise ValueError("CAN event kind invalid")
        events.append({"index":i,"tick_ms":tick,"kind":kind,"kind_name":EVENT_KINDS[kind],
            "result":result,"mailbox":mailbox,"raw_hex":blob[488+16*i:496+16*i].hex()})
    out["events"] = events
    out.update(zip(("service_observations","max_tec","max_rec","max_control_queue_depth","irq_count",
                    "abnormal_service_observations","overwritten_events"),struct.unpack_from("<7I",blob,1504)))
    if out["overwritten_events"] != total-count:raise ValueError("CAN event overwrite count mismatch")
    out["crc32"] = f"{struct.unpack_from('<I',blob,1532)[0]:08x}"
    return out

def decode_motor_raw(blob):
    if len(blob)!=128 or blob[:4]!=b"MR42" or blob[4]!=1 or blob[5] not in (1,2) or blob[6] & ~15:
        raise ValueError("Motor raw mirror format/role/length mismatch")
    out={"schema":1,"role":blob[5],"seen_mask":blob[6],"exported_tick_ms":struct.unpack_from("<I",blob,8)[0],"wheels":[]}
    for i in range(4):
        offset=32+24*i;raw=blob[offset:offset+8]
        tick,cycles,seq,age=struct.unpack_from("<4I",blob,offset+8)
        out["wheels"].append({"id":0x201+i,"seen":bool(blob[6] & (1<<i)),"raw_hex":raw.hex(),
            "tick_ms":tick,"cycles":cycles,"sequence":seq,"age_ms":age if blob[6] & (1<<i) else None,
            "encoder":int.from_bytes(raw[:2],"big"),"rpm":int.from_bytes(raw[2:4],"big",signed=True),
            "unparsed_feedback_hex":raw[4:].hex()})
    return out
