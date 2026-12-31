// EWEADN (前行者) S9 Pro / S9 Pro 8K on the 372E:1026 2.4 GHz receiver, feature report 0x03 on
// usage page 0xFF00 (64-byte FeatureReportLength; the other collection, FF06:0001, is the audio /
// configuration channel and stays silent).
//
// Protocol source: Voltide's EweadnProvider (src/Providers/EweadnProvider.cs) for 372E:103D and its
// issue #45, which reports 372E:1026 (前行者 S9 Pro, 8K receiver batch) answering exactly the same
// frames on real hardware:
//   request: 03 20 50 00 00 4F 81 00 ...                       (64 bytes, report ID 0x03)
//   reply  : 03 50 00 0B 00 01 35 21 04 01 90 65 04 A5 5A 00 ... (35 = 53 %)
// frame[6] packs the charging flag in bit 7 and the level in the low 7 bits; frame[3] must echo the
// payload length 0x0B and frame[13]/frame[14] the constant footer A5 5A. Only this one read-only
// battery query is sent: it changes neither settings, lighting nor mode, and no name or
// compatibility request follows it.
//
// Caveats kept from the reference: while the mouse sits on its cable the firmware derives the level
// from the charging voltage and races towards 100 regardless of the real charge (a 52 % mouse read
// 100 within two minutes of being plugged in), so the number is shown as reported together with the
// charging flag instead of being treated as a trustworthy capacity. A sleeping mouse does not answer
// at all (the receiver then returns a stale frame or nothing), which is why the last reading is kept
// for a grace period.
#include "drivers.h"

namespace {

constexpr USHORT kVid = 0x372E;
constexpr USHORT kPid = 0x1026;
constexpr USHORT kPage = 0xFF00;
constexpr USHORT kUsage = 0x0001;
constexpr DWORD kFrameLen = 64;
constexpr BYTE kReportId = 0x03;
constexpr BYTE kCmdBattery = 0x20;
constexpr BYTE kMarker = 0x50;
constexpr BYTE kSubBattery = 0x81;
constexpr BYTE kSeq = 0x00;      // sequence byte, ignored by the firmware
constexpr BYTE kPad = 0x4F;      // constant byte 5 of every request
constexpr BYTE kPayloadLen = 0x0B;
constexpr size_t kLevelIndex = 6;
constexpr BYTE kFooterA = 0xA5;
constexpr BYTE kFooterB = 0x5A;
// One absolute budget covers open, the exchange, its waits and cleanup. SetFeature and GetFeature
// have no timeout argument of their own, but hid.cpp bounds each control transfer at 1000 ms.
constexpr ULONGLONG kBudgetMs = 4000;
constexpr ULONGLONG kControlWorstMs = 1000;
constexpr DWORD kPollSliceMs = 10;    // polling sooner only collects "not ready" (ERROR_INVALID_PARAMETER)
constexpr DWORD kPollWindowMs = 300;  // upper bound on the polling after the stage wait
constexpr int kGraceSec = 1800;       // keep the last reading dimmed while the mouse sleeps

ULONGLONG RemainingMs(ULONGLONG deadline) {
    const ULONGLONG now = GetTickCount64();
    return now < deadline ? deadline - now : 0;
}

std::vector<BYTE> BuildQuery() {
    std::vector<BYTE> f(kFrameLen, 0);
    f[0] = kReportId;
    f[1] = kCmdBattery;
    f[2] = kMarker;
    f[3] = kSeq;
    f[5] = kPad;
    f[6] = kSubBattery;
    return f;
}

// True only for a complete, self-consistent reply frame. An out-of-range level invalidates the
// whole frame instead of being clamped, so a firmware quirk never turns into a fake percentage.
bool Parse(const std::vector<BYTE>& f, int& level, bool& charging) {
    if (f.size() < 15) return false;
    if (f[0] != kReportId) return false;
    if (f[1] != kMarker) return false;
    if (f[3] != kPayloadLen) return false;
    if (f[13] != kFooterA || f[14] != kFooterB) return false;
    charging = (f[kLevelIndex] & 0x80) != 0;
    const int v = f[kLevelIndex] & 0x7F;
    if (v > 100) return false;
    level = v;
    return true;
}

// One read-only battery query. The polling is paid out of the same deadline as the control transfers,
// so a receiver with a sleeping mouse cannot stretch the round. Measured on this 372E:1026 receiver
// with the mouse awake: the answer is already staged on the first GetFeature right after SetFeature,
// so the loop starts immediately and only sleeps between attempts.
bool Query(HidDev& d, ULONGLONG deadline, int& level, bool& charging) {
    if (RemainingMs(deadline) < kControlWorstMs + kPollWindowMs + kControlWorstMs) return false;
    if (!d.SetFeature(BuildQuery())) return false;

    ULONGLONG windowEnd = GetTickCount64() + kPollWindowMs;
    if (windowEnd > deadline) windowEnd = deadline;
    while (GetTickCount64() < windowEnd) {
        std::vector<BYTE> reply;
        if (d.GetFeature(kReportId, reply) && Parse(reply, level, charging)) return true;
        Sleep(kPollSliceMs);
    }
    return false;
}

}  // namespace

void PollEweadn(PollContext& ctx) {
    if (ctx.IsClaimed(kVid, kPid)) return;
    for (const HidColl* c : ctx.Find(kVid, kPid, [](const HidColl& h) {
             return h.page() == kPage && h.usage() == kUsage && h.featLen() >= (USHORT)kFrameLen;
         })) {
        // The FF00:0001 collection is the only one that answers, so its path identifies the receiver.
        const std::wstring instance = Hex4(kVid) + L":" + Hex4(kPid) + L":" + c->path;
        if (ctx.IsInstanceClaimed(instance)) continue;

        const ULONGLONG deadline = GetTickCount64() + kBudgetMs;
        HidDev d;
        // Feature reports need no access rights, so the zero-access open is tried first: it works on
        // the vendor's battery collection without locking the receiver away from another app.
        if (!d.OpenFeatureOnly(*c) && !d.Open(*c)) continue;

        int level = 0;
        bool charging = false;
        if (!Query(d, deadline, level, charging)) continue;

        DeviceObservation o;
        o.identity.source = DeviceSource::Builtin;
        o.identity.vid = kVid;
        o.identity.pid = kPid;
        o.identity.instance = instance;
        o.identity.legacyKey = L"eweadn:" + Hex4(kPid);
        o.name = L"EWEADN S9 Pro";
        o.kind = DeviceKind::Mouse;
        o.via = L"2.4 GHz receiver";
        o.percent = Clamp100(level);
        o.charging = charging;
        o.full = charging && level >= 100;
        o.graceSec = kGraceSec;
        ctx.Add(o, instance);
        ctx.Claim(kVid, kPid);
        break;
    }
}
