// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The MCP tools. Each one is a thin layer over the remote-control host (RemoteApiHost) and the engine's signal identifier; no tool touches the
// file system, a shell, keys, credentials or settings, and the transmit tools exist only when Options::allowTx is on.
#include "dect2/bandplan/bandplan.h"
#include "dect2/source/gain.h"
#include "dect2/fm/rds_live.h"
#include "dect2/channels/freq_db.h"
#include "dect2/codec/codec_paths.h"
#include "dect2/codec/codec_registry.h"
#include "dect2/codec/speech_codec.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/sig_ident.h"
#include "mcp_internal.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <thread>

namespace dect2 {
namespace mcp {

namespace {

using Clock = std::chrono::steady_clock;
double nowS() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }
void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

std::string lower(std::string s) { for (char& c : s) c = (char)tolower((unsigned char)c); return s; }

// Why an installed codec plug-in is not in use, as a status word and a sentence without paths (the AI is not shown the user's folders).
void codecNotLoadedReason(const std::string& id, std::string& status, std::string& reason) {
    codec::CodecLookup r;
    if (!codec::lastPluginLookup(id, r)) {
        status = "not_checked";
        reason = "not loaded yet: no voice mode has asked for this codec since OnAir started";
        return;
    }
    switch (r.status) {
    case codec::CodecStatus::NoticeRequired:
        status = "notice_required";
        reason = "the user has not accepted the speech codec notice for this codec yet. Desktop app: the notice dialog of the voice mode. "
                 "onair-server: Settings > Voice codecs in the browser app, codec_notice_" + id + "=1 in server.conf, or --accept-codec-notice " + id + ". The AI cannot accept it.";
        return;
    case codec::CodecStatus::LoadFailed:
        status = "load_failed";
        reason = "the plug-in file is there but would not load (built for another system or processor, or functions missing); OnAir's log says why";
        return;
    case codec::CodecStatus::Ready:
        status = "found";
        reason = "the plug-in loads; it is put in use when its voice mode starts (onair-server: within 10 s)";
        return;
    case codec::CodecStatus::NotInstalled:
        break;
    }
    status = "not_checked";
    reason = "the plug-in file appeared after the last check; it is looked for again when its voice mode starts (onair-server: within 10 s)";
}

// ---------------------------------------------------------------- schema helpers
Json prop(const char* type, const char* desc) {
    Json p = Json::object();
    p.setStr("type", type);
    p.setStr("description", desc);
    return p;
}
Json enumProp(const char* desc, std::initializer_list<const char*> vals) {
    Json p = prop("string", desc);
    Json e = Json::array();
    for (const char* v : vals) e.push(Json::string(v));
    p.set("enum", e);
    return p;
}
struct Schema {
    Json props = Json::object();
    Json req = Json::array();
    Schema& add(const char* name, Json p, bool required = false) {
        props.set(name, std::move(p));
        if (required) req.push(Json::string(name));
        return *this;
    }
    Json done() const {
        Json s = Json::object();
        s.setStr("type", "object");
        s.set("properties", props);
        if (!req.arr.empty()) s.set("required", req);
        s.setBool("additionalProperties", false);
        return s;
    }
};

// ---------------------------------------------------------------- argument helpers
double needNum(const Json& a, const char* k) {
    const Json* j = a.get(k);
    if (!j) throw ToolError(std::string("missing argument '") + k + "'");
    const double v = a.numOr(k, NAN);
    if (!std::isfinite(v)) throw ToolError(std::string("argument '") + k + "' must be a number");
    return v;
}
// A frequency given as frequency_mhz (or frequency_hz / khz). required: throw when none.
bool freqArg(const Json& a, double& hz, const char* mhzKey = "frequency_mhz", const char* hzKey = "frequency_hz", bool required = true) {
    if (a.has(mhzKey)) { hz = a.numOr(mhzKey, NAN) * 1e6; }
    else if (a.has(hzKey)) { hz = a.numOr(hzKey, NAN); }
    else if (a.has("frequency_khz")) { hz = a.numOr("frequency_khz", NAN) * 1e3; }
    else { if (required) throw ToolError(std::string("give ") + mhzKey + " (MHz)"); return false; }
    if (!std::isfinite(hz) || hz < 0 || hz > 1e12) throw ToolError("the frequency is not a valid number");
    return true;
}

// ---------------------------------------------------------------- host access
Json status(ToolCtx& c) { return hostJson(c.host.statusJson()); }
bool isRunning(ToolCtx& c) { return status(c).boolOr("running", false); }

struct SpecInfo {
    bool ok = false;
    double centreHz = 0, rateHz = 0, rms = 0, clip = 0;
    std::vector<float> db;
    uint64_t seq = 0;
};
SpecInfo spectrum(ToolCtx& c, int bins) {
    SpecInfo s;
    uint64_t seq = 0;
    const Json j = hostJson(c.host.spectrumJson(bins, seq));
    const Json* d = j.get("dbfs");
    if (!d || !d->isArr() || d->arr.empty()) return s;
    s.ok = true;
    s.seq = seq;
    s.centreHz = j.numOr("centerHz", 0);
    s.rateHz = j.numOr("sampleRateHz", 0);
    s.rms = j.numOr("rmsDbfs", -200);
    s.clip = j.numOr("clipFraction", 0);
    for (const Json& v : d->arr) s.db.push_back((float)v.num);
    return s;
}

void needSpectrumWait(ToolCtx& c, SpecInfo& s, int bins, double sec) {
    const double t0 = nowS();
    for (;;) {
        s = spectrum(c, bins);
        if (s.ok && s.rateHz > 0) return;
        if (nowS() - t0 > sec) return;
        sleepMs(150);
    }
}

void ensureRunning(ToolCtx& c) {
    if (isRunning(c)) return;
    std::string err;
    if (!c.host.start(-1, err)) throw ToolError("could not start the receiver: " + (err.empty() ? std::string("unknown error") : err));
    SpecInfo s;
    needSpectrumWait(c, s, 64, 6);
}

Json statusSummary(ToolCtx& c) {
    Json s = status(c);
    Json o = Json::object();
    for (const char* k : {"running", "device", "deviceKind", "family", "mode", "modeId", "sub", "frequencyHz", "sampleRateHz", "gainDb", "gainMinDb", "gainMaxDb", "agc", "error", "loadPct", "droppedSamples"})
        if (const Json* v = s.get(k)) o.set(k, *v);
    if (s.has("frequencyHz")) o.setNum("frequencyMhz", s.numOr("frequencyHz", 0) / 1e6);
    return o;
}

// ---------------------------------------------------------------- modes
// The host's list of modes, with number, id, band and typical frequencies filled in from the tables.
struct ModeRow {
    int family = 0;
    std::string id, name, sub;
    double defMhz = 0, minMhz = 0, maxMhz = 0;
};
std::vector<ModeRow> modeRows(ToolCtx& c) {
    std::vector<ModeRow> rows;
    const Json j = hostJson(c.host.modesJson());
    // name -> tuning
    struct T { std::string id; double mn, mx, df; };
    std::vector<std::pair<std::string, T>> byName;
    for (int s = 8; s < 400; s++) {
        const ModeTuning* mt = modeTuning(s);
        if (mt && *mt->id) byName.push_back({lower(mt->name), {mt->id, mt->minMhz, mt->maxMhz, mt->defMhz}});
    }
    int n = 0;
    const SubMode* sm = subModes(n);
    for (int i = 0; i < n; i++) {
        const ModeTuning* mt = modeTuning(sm[i].stdMode);
        byName.push_back({lower(sm[i].name), {sm[i].id, mt ? mt->minMhz : 0, mt ? mt->maxMhz : 0, sm[i].defMhz}});
    }
    static const struct { int f; const char* id; const char* name; double mhz; } builtin[] = {
        {0, "dvb", "DVB-T / T2 (automatic)", 522}, {1, "t2", "DVB-T2", 522}, {2, "t", "DVB-T", 522}, {3, "atsc", "ATSC", 575}, {4, "dab", "DAB / DAB+", 225.648},
        {5, "atsc3", "ATSC 3.0", 575}, {6, "isdbt", "ISDB-T", 527}, {7, "fm", "FM broadcast", 100}};
    if (j.isArr()) {
        for (const Json& e : j.arr) {
            ModeRow r;
            r.family = (int)e.numOr("family", 0);
            r.name = e.strOr("name");
            r.id = e.strOr("id");
            const Json* sv = e.get("sub");
            if (sv && sv->isStr()) r.sub = sv->str;
            r.defMhz = e.numOr("defaultMhz", 0);
            const std::string ln = lower(r.name);
            for (const auto& b : byName) if (b.first == ln) {
                if (r.id.empty()) r.id = r.sub.empty() ? b.second.id : r.sub;
                if (r.defMhz <= 0) r.defMhz = b.second.df;
                r.minMhz = b.second.mn; r.maxMhz = b.second.mx;
                break;
            }
            if (r.id.empty()) for (const auto& b : builtin) if (b.f == r.family && lower(b.name) == ln) { r.id = b.id; if (r.defMhz <= 0) r.defMhz = b.mhz; }
            if (r.id.empty()) r.id = r.sub;
            rows.push_back(r);
        }
    }
    return rows;
}

Json modeRowJson(const ModeRow& r) {
    Json o = Json::object();
    o.setNum("number", r.family);
    o.setStr("id", r.id);
    o.setStr("name", r.name);
    if (!r.sub.empty()) o.setStr("sub", r.sub);
    if (r.defMhz > 0) o.setNum("typical_mhz", r.defMhz);
    if (r.maxMhz > r.minMhz && r.maxMhz < 100000) { o.setNum("band_min_mhz", r.minMhz); o.setNum("band_max_mhz", r.maxMhz); }
    // typical frequencies from the frequency database
    Json fr = Json::array();
    const std::string mid = r.sub.empty() ? r.id : r.sub;
    if (!mid.empty()) {
        const auto& all = builtinFrequencies();
        int k = 0;
        for (const FreqEntry& e : all) {
            if (e.mode != mid && e.mode != r.id) continue;
            Json f = Json::object();
            f.setNum("mhz", (double)e.hz / 1e6);
            f.setStr("name", e.name);
            fr.push(f);
            if (++k >= 6) break;
        }
    }
    if (!fr.arr.empty()) o.set("known_frequencies", fr);
    return o;
}

// Finds a mode by number, id, sub id or name. Returns nullptr when not found; `ambiguous` lists the candidates when several fit.
const ModeRow* findRow(const std::vector<ModeRow>& rows, const std::string& q0, std::vector<std::string>* ambiguous = nullptr) {
    const std::string q = lower(q0);
    if (q.empty()) return nullptr;
    char* e = nullptr;
    const long v = strtol(q.c_str(), &e, 10);
    if (e && *e == 0 && e != q.c_str()) for (const ModeRow& r : rows) if (r.family == v && r.sub.empty()) return &r;
    for (const ModeRow& r : rows) if (lower(r.id) == q || (!r.sub.empty() && lower(r.sub) == q)) return &r;
    for (const ModeRow& r : rows) if (lower(r.name) == q) return &r;
    std::vector<const ModeRow*> hits;
    for (const ModeRow& r : rows) if (lower(r.name).compare(0, q.size(), q) == 0 || lower(r.id).compare(0, q.size(), q) == 0) hits.push_back(&r);
    if (hits.empty()) for (const ModeRow& r : rows) if (lower(r.name).find(q) != std::string::npos || lower(r.id).find(q) != std::string::npos) hits.push_back(&r);
    if (hits.size() == 1) return hits[0];
    if (hits.size() > 1 && ambiguous) for (size_t i = 0; i < hits.size() && i < 8; i++) ambiguous->push_back(hits[i]->name + " (" + hits[i]->id + ")");
    return nullptr;
}

const ModeRow& needRow(const std::vector<ModeRow>& rows, const std::string& q) {
    std::vector<std::string> amb;
    const ModeRow* r = findRow(rows, q, &amb);
    if (r) return *r;
    if (!amb.empty()) {
        std::string m = "several modes match '" + q + "': ";
        for (size_t i = 0; i < amb.size(); i++) m += (i ? "; " : "") + amb[i];
        throw ToolError(m + ". Use the id from list_modes.");
    }
    throw ToolError("no mode '" + q + "' (call list_modes to see the ids)");
}

// Switch the receiver to a mode. The receiver restarts when it was running.
void applyMode(ToolCtx& c, const ModeRow& r) {
    const bool was = isRunning(c);
    std::string err;
    if (was && !c.host.stop(err)) throw ToolError("could not stop the receiver: " + err);
    err.clear();
    if (!c.host.setMode(r.family, r.sub, err)) throw ToolError("could not set the mode: " + err);
    (void)was;
}

// ---------------------------------------------------------------- identification
Json candidateJson(const sigid::Candidate& cd) {
    Json o = Json::object();
    o.setStr("name", cd.name);
    o.setStr("mode_id", cd.subId.empty() ? cd.modeId : cd.subId);
    o.setStr("family", cd.family);
    o.setNum("confidence", std::round(cd.confidence * 100) / 100);
    o.setNum("score", std::round(cd.score));
    if (!cd.why.empty()) o.setStr("why", cd.why);
    if (cd.verify == sigid::VerifyConfirmed) o.setStr("verify", "confirmed");
    else if (cd.verify == sigid::VerifyFailed) o.setStr("verify", "failed");
    return o;
}

const char* verdictName(int v) { return v == sigid::VerdictLikely ? "likely" : v == sigid::VerdictAmbiguous ? "ambiguous" : "unknown"; }

Json resultJson(const sigid::Result& r, size_t topN, bool evidence) {
    Json o = Json::object();
    o.setStr("verdict", verdictName(r.verdict));
    o.setStr("headline", r.headline);
    o.setStr("summary", r.summary);
    Json cs = Json::array();
    for (size_t i = 0; i < r.cands.size() && i < topN; i++) {
        Json cj = candidateJson(r.cands[i]);
        if (evidence && !r.cands[i].evidence.empty()) {
            Json ev = Json::array();
            for (size_t k = 0; k < r.cands[i].evidence.size() && k < 6; k++) ev.push(Json::string(r.cands[i].evidence[k]));
            cj.set("evidence", ev);
        }
        cs.push(cj);
    }
    o.set("candidates", cs);
    if (r.f.valid) {
        Json f = Json::object();
        f.setNum("centre_mhz", r.f.rfHz / 1e6);
        f.setNum("occupied_bandwidth_khz", std::round(r.f.obwHz) / 1e3);
        f.setNum("bandwidth_3db_khz", std::round(r.f.bw3Hz) / 1e3);
        f.setNum("snr_db", std::round(r.f.snrDb * 10) / 10);
        f.setStr("modulation", sigid::modName(r.f.mod));
        if (r.f.symRate > 0) f.setNum("symbol_rate_baud", std::round(r.f.symRate));
        f.setBool("continuous", r.f.duty > 0.9);
        o.set("measured", f);
    } else if (!r.f.why.empty()) o.setStr("not_measured", r.f.why);
    if (!r.priors.empty()) {
        Json p = Json::array();
        for (const std::string& s : r.priors) p.push(Json::string(s));
        o.set("frequency_database", p);
    }
    return o;
}

struct SigCtx {
    double rc = 0, rate = 0;   // RF centre of the samples, sample rate
};
SigCtx sigContext(ToolCtx& c) {
    if (!c.eng) throw ToolError("signal identification is not available in this build / host");
    ensureRunning(c);
    SpecInfo s;
    needSpectrumWait(c, s, 64, 6);
    SigCtx x;
    x.rate = c.eng->sampleRate() > 0 ? c.eng->sampleRate() : s.rateHz;
    x.rc = s.ok && s.centreHz > 0 ? s.centreHz : status(c).numOr("frequencyHz", 0);
    if (x.rate <= 0) throw ToolError("the receiver is not delivering samples yet; check get_receiver_health");
    return x;
}

struct Found { double rfHz = 0, bwHz = 0, snr = 0, power = 0; sigid::Result res; };

// "Identify all signals" in the current capture window, at most maxN
std::vector<Found> identifyAll(ToolCtx& c, const SigCtx& x, size_t maxN) {
    sigid::Capture& cap = c.eng->sigid();
    std::vector<sigid::Capture::Found> f;
    uint64_t seq = 0;
    cap.resultAll(f, seq);   // the number of the last result, so only a newer one counts
    const double sec = sigid::captureSeconds(x.rate) * c.opt.scanDwellScale;
    cap.startAll(x.rate, x.rc, sec, maxN);
    const double t0 = nowS();
    for (;;) {
        if (cap.resultAll(f, seq)) break;
        if (nowS() - t0 > sec + 20) { cap.cancel(); throw ToolError("the identifier did not finish in time (is the receiver delivering samples?)"); }
        sleepMs(100);
    }
    std::vector<Found> out;
    for (auto& e : f) {
        Found g;
        g.rfHz = x.rc + e.region.centreHz;
        g.bwHz = e.region.bwHz;
        g.snr = e.region.snrDb;
        g.power = e.region.powerDb;
        g.res = std::move(e.res);
        out.push_back(std::move(g));
    }
    return out;
}

Json foundJson(const Found& g, size_t topN = 3) {
    Json o = Json::object();
    o.setNum("centre_mhz", std::round(g.rfHz) / 1e6);
    o.setNum("bandwidth_khz", std::round(g.bwHz / 100) / 10);
    o.setNum("snr_db", std::round(g.snr * 10) / 10);
    o.setNum("power_db", std::round(g.power * 10) / 10);
    o.setStr("verdict", verdictName(g.res.verdict));
    if (!g.res.cands.empty()) {
        o.set("best_guess", candidateJson(g.res.cands[0]));
        if (g.res.cands.size() > 1) {
            Json alt = Json::array();
            for (size_t i = 1; i < g.res.cands.size() && i < topN; i++) alt.push(candidateJson(g.res.cands[i]));
            o.set("alternatives", alt);
        }
    }
    if (!g.res.headline.empty()) o.setStr("headline", g.res.headline);
    if (!g.res.summary.empty()) o.setStr("summary", g.res.summary);
    return o;
}

// Scans [startHz, stopHz]: hops across it at the radio's current capture width, identifies every signal in each hop.
std::vector<Found> scanRange(ToolCtx& c, double startHz, double stopHz, size_t maxSignals, int& hopsDone, std::string& note) {
    if (!(stopHz > startHz)) throw ToolError("stop must be above start");
    SigCtx x = sigContext(c);
    const double usable = x.rate * 0.8;
    const double span = stopHz - startHz;
    std::vector<double> centres;
    if (span <= usable) centres.push_back((startHz + stopHz) / 2);
    else {
        const int need = (int)std::ceil(span / usable);
        if (need > 40) throw ToolError("that range needs " + std::to_string(need) + " hops at the current sample rate (" + std::to_string((long long)(x.rate / 1e6 * 100) / 100.0) +
                                       " Msps); narrow it or raise the sample rate with set_radio");
        for (int i = 0; i < need; i++) centres.push_back(startHz + usable / 2 + i * usable);
    }
    std::vector<Found> all;
    const double t0 = nowS();
    hopsDone = 0;
    for (double ctr : centres) {
        if (nowS() - t0 > 240) { note = "stopped after " + std::to_string(hopsDone) + " of " + std::to_string(centres.size()) + " hops (time limit)"; break; }
        std::string err;
        if (std::fabs(x.rc - ctr) > 1.0 || centres.size() > 1) {
            if (!c.host.setFrequencyHz(ctr, err)) throw ToolError("could not tune to " + std::to_string(ctr / 1e6) + " MHz: " + err);
            sleepMs((int)(500 * std::max(0.2, c.opt.scanDwellScale)));
            SpecInfo s;
            needSpectrumWait(c, s, 64, 4);
            if (s.ok && s.centreHz > 0) x.rc = s.centreHz; else x.rc = ctr;
            if (c.eng->sampleRate() > 0) x.rate = c.eng->sampleRate();
        }
        std::vector<Found> f = identifyAll(c, x, 16);
        hopsDone++;
        for (Found& g : f) {
            if (g.rfHz < startHz - g.bwHz / 2 || g.rfHz > stopHz + g.bwHz / 2) continue;
            bool dup = false;
            for (Found& h : all)
                if (std::fabs(h.rfHz - g.rfHz) < std::max(5e3, 0.5 * std::max(h.bwHz, g.bwHz))) { if (g.snr > h.snr) h = g; dup = true; break; }
            if (!dup) all.push_back(std::move(g));
        }
    }
    std::sort(all.begin(), all.end(), [](const Found& a, const Found& b) { return a.snr > b.snr; });
    if (all.size() > maxSignals) all.resize(maxSignals);
    return all;
}

// ---------------------------------------------------------------- diagnostics
Json diagnose(ToolCtx& c, const Json& st, const Json& tel, const SpecInfo& sp) {
    Json hints = Json::array();
    auto add = [&](const std::string& s) { hints.push(Json::string(s)); };
    if (!st.boolOr("running", false)) { add("The receiver is stopped: call start_receiver (or tune / auto_decode, which start it)."); return hints; }
    const double rate = st.numOr("sampleRateHz", 0), f = st.numOr("frequencyHz", 0);
    if (st.has("error") && !st.strOr("error").empty()) add("The host reports an error: " + st.strOr("error"));
    if (st.numOr("droppedSamples", 0) > 0 && st.numOr("loadPct", 0) > 90) add("The computer is overloaded (load " + std::to_string((int)st.numOr("loadPct", 0)) + " %) and samples are dropped: use a lower sample rate or close other programs.");
    const ModeTuning* mt = nullptr;
    const std::vector<ModeRow> rows = modeRows(c);
    for (const ModeRow& r : rows) if (r.family == (int)st.numOr("family", -1) && (r.sub.empty() || r.sub == st.strOr("sub"))) { if (r.maxMhz > r.minMhz) { if (f / 1e6 < r.minMhz - 1e-6 || f / 1e6 > r.maxMhz + 1e-6) add("The frequency " + std::to_string(f / 1e6) + " MHz is outside the usual band of " + r.name + " (" + std::to_string(r.minMhz) + " - " + std::to_string(r.maxMhz) + " MHz): check the frequency."); } break; }
    (void)mt;
    if (sp.ok) {
        if (sp.clip > 0.01) add("The input is clipping (" + std::to_string((int)(sp.clip * 100)) + " % of samples at full scale): lower the gain, or an attenuator may be needed.");
        std::vector<float> s = sp.db;
        std::sort(s.begin(), s.end());
        const float floor = s[s.size() / 2], top = s.back();
        if (top - floor < 6) add("There is no signal standing out of the noise in the capture window (strongest peak only " + std::to_string((int)(top - floor)) + " dB over the floor): wrong frequency, an antenna problem, or the gain is too low.");
        else if (sp.rms > -12) add("The input level is very high (" + std::to_string((int)sp.rms) + " dBFS): lower the gain to avoid overload.");
        else if (sp.rms < -70 && !adcLevelCompensated()) add("The input level is very low (" + std::to_string((int)sp.rms) + " dBFS): raise the gain.");
    } else add("No spectrum yet: the radio is not delivering samples.");
    if (tel.isObj()) {
        const Json* q = tel.get("quality");
        if (q && q->isObj() && q->has("marginDb") && q->numOr("marginDb", 0) < 0)
            add("The SNR (" + std::to_string((int)q->numOr("snrDb", 0)) + " dB) is below what this mode needs (" + std::to_string((int)q->numOr("requiredDb", 0)) + " dB): a better antenna, a filter or a different gain is needed.");
        if (!tel.boolOr("locked", false) && rate > 0) {
            for (const ModeRow& r : rows) if (r.family == (int)st.numOr("family", -1)) {
                const ModeTuning* m = modeTuning(r.family);
                if (m && m->minSampleRate > rate + 1) add("The sample rate (" + std::to_string(rate / 1e6) + " Msps) is below the " + std::to_string(m->minSampleRate / 1e6) + " Msps this mode needs: raise it with set_radio.");
                break;
            }
        }
        for (const char* k : {"hint", "why", "note", "advice", "message"}) {
            const Json* v = tel.get(k);
            if (v && v->isStr() && !v->str.empty()) add(v->str);
        }
    }
    if (hints.arr.empty()) add("No problem found by the checks: the signal may just be weak or intermittent; give it more time or try identify_signal at this frequency.");
    return hints;
}

Json trimmedTelemetry(const Json& t) {
    // The telemetry can be large (tables); keep scalars and small objects, and say what was left out.
    if (!t.isObj()) return t;
    Json o = Json::object();
    Json left = Json::array();
    for (const auto& kv : t.obj) {
        const std::string d = kv.second.dump();
        if (d.size() <= 4000) o.set(kv.first, kv.second);
        else left.push(Json::string(kv.first));
    }
    if (!left.arr.empty()) o.set("omitted_large_fields", left);
    return o;
}

// ---------------------------------------------------------------- tools
std::vector<Tool> makeTools() {
    std::vector<Tool> T;
    auto add = [&](Tool t) { T.push_back(std::move(t)); };

    {
        Tool t;
        t.name = "list_radios"; t.title = "List radios";
        t.description = "List the radios and sources OnAir knows (SDRs, the built-in test signal, recordings): index, name, kind, tuning and gain range. Use the index with set_radio / start_receiver.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            Json o = Json::object();
            o.set("radios", hostJson(c.host.devicesJson()));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_status"; t.title = "Receiver status";
        t.description = "The receiver's state: running or not, radio, mode, frequency, sample rate, gain, and any error.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) { return statusSummary(c); };
        add(t);
    }
    {
        Tool t;
        t.name = "set_radio"; t.title = "Configure the radio";
        t.description = "Change the radio: pick one by index (this restarts the receiver on it), set the sample rate, gain (also turns the AGC off) or auto gain, bandwidth, and the frequency. "
                        "Give only what you want to change. A wider sample rate lets scan_band cover more spectrum at once (HackRF: 10 Msps; RTL-SDR: 2.4).";
        t.schema = Schema()
                       .add("device", prop("integer", "Radio index from list_radios. Stops the receiver and starts it on that radio."))
                       .add("sample_rate_msps", prop("number", "Sample rate in megasamples per second; 0 = automatic."))
                       .add("gain_db", prop("number", "Total gain in dB (turns the AGC off)."))
                       .add("auto_gain", prop("boolean", "Turn automatic gain on or off."))
                       .add("bandwidth_khz", prop("number", "Channel bandwidth in kHz (where the mode supports it)."))
                       .add("capture_bandwidth_khz", prop("number", "Custom capture bandwidth of the current mode in kHz: any positive width (the radio's sample rate and filter follow it); 0 = the mode's own bandwidth."))
                       .add("frequency_mhz", prop("number", "Centre frequency in MHz."))
                       .done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string err;
            Json done = Json::array();
            if (a.has("device")) {
                if (isRunning(c) && !c.host.stop(err)) throw ToolError("could not stop the receiver: " + err);
                err.clear();
                if (!c.host.start((int)needNum(a, "device"), err)) throw ToolError("could not start that radio: " + err);
                done.push(Json::string("device"));
            }
            if (a.has("sample_rate_msps")) {
                const double r = needNum(a, "sample_rate_msps");
                if (r < 0) throw ToolError("sample_rate_msps must be 0 or more");
                if (!c.host.setSampleRateHz(r * 1e6, err)) throw ToolError("sample rate: " + err);
                done.push(Json::string("sample_rate"));
            }
            if (a.has("auto_gain")) {
                if (!c.host.setAutoGain(a.boolOr("auto_gain", false), err)) throw ToolError("auto gain: " + err);
                done.push(Json::string("auto_gain"));
            }
            if (a.has("gain_db")) {
                if (!c.host.setGainDb(needNum(a, "gain_db"), err)) throw ToolError("gain: " + err);
                done.push(Json::string("gain"));
            }
            if (a.has("bandwidth_khz")) {
                if (!c.host.setBandwidthHz(needNum(a, "bandwidth_khz") * 1e3, err)) throw ToolError("bandwidth: " + err);
                done.push(Json::string("bandwidth"));
            }
            if (a.has("capture_bandwidth_khz")) {
                const double kb = needNum(a, "capture_bandwidth_khz");
                if (!(kb >= 0) || !std::isfinite(kb)) throw ToolError("capture_bandwidth_khz must be 0 or more");
                if (!c.host.setCaptureBandwidthHz(kb * 1e3, err)) throw ToolError("capture bandwidth: " + err);
                done.push(Json::string("capture_bandwidth"));
            }
            double hz = 0;
            if (freqArg(a, hz, "frequency_mhz", "frequency_hz", false)) {
                if (!c.host.setFrequencyHz(hz, err)) throw ToolError("frequency: " + err);
                done.push(Json::string("frequency"));
            }
            Json o = Json::object();
            o.set("changed", done);
            o.set("status", statusSummary(c));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "tune"; t.title = "Tune";
        t.description = "Tune the radio to a frequency (MHz). Starts the receiver if it is stopped. Returns the status.";
        t.schema = Schema().add("frequency_mhz", prop("number", "Frequency in MHz, e.g. 15.5 for 15.5 MHz or 162.55 for a marine weather channel."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double hz = 0;
            freqArg(a, hz);
            std::string err;
            if (!c.host.setFrequencyHz(hz, err)) throw ToolError("could not tune: " + err);
            if (!isRunning(c)) ensureRunning(c);
            return statusSummary(c);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_frequency"; t.title = "Set the frequency only";
        t.description = "Set the current radio's frequency (MHz) and nothing else: unlike tune it never starts the receiver and never changes which radio is selected; if the receiver is stopped, the frequency is set for when it starts (or the host says it cannot). The status comes back, so the device and the running state can be checked against before.";
        t.schema = Schema().add("frequency_mhz", prop("number", "Frequency in MHz, e.g. 162.3625."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double hz = 0;
            freqArg(a, hz);
            std::string err;
            if (!c.host.setFrequencyHz(hz, err)) throw ToolError("set_frequency: " + err);
            return statusSummary(c);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_gain"; t.title = "Set the gain";
        t.description = "Set the receiver gain in dB (this turns the AGC off). For a fixed-gain measurement (for example VDES level work) use this, not the AGC. Returns the gain the receiver reports afterwards.";
        t.schema = Schema().add("gain_db", prop("number", "Total gain in dB (the host checks it against the radio's own range; some radios accept a negative gain)."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const double db = needNum(a, "gain_db");
            if (!std::isfinite(db)) throw ToolError("gain_db must be a number");
            std::string err;
            if (!c.host.setGainDb(db, err)) throw ToolError("gain: " + err);
            Json st = statusSummary(c);
            Json o = Json::object();
            o.setNum("gain_db", st.numOr("gainDb", db));
            o.set("status", st);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_sample_rate"; t.title = "Set the sample rate";
        t.description = "Set the radio's sample rate in Hz (0 = automatic). A wider rate covers more spectrum at once; the signal identifier and scan_band use it. Returns the rate the receiver reports afterwards.";
        t.schema = Schema().add("sample_rate_hz", prop("number", "Sample rate in Hz; 0 = automatic."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const double hz = needNum(a, "sample_rate_hz");
            if (!std::isfinite(hz) || hz < 0) throw ToolError("sample_rate_hz must be 0 or more (0 = automatic)");
            std::string err;
            if (!c.host.setSampleRateHz(hz, err)) throw ToolError("sample rate: " + err);
            Json st = statusSummary(c);
            Json o = Json::object();
            o.setNum("sample_rate_hz", st.numOr("sampleRateHz", hz));
            o.set("status", st);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_bandwidth"; t.title = "Set the channel bandwidth";
        t.description = "Set the channel bandwidth in Hz (where the mode supports it). Use set_capture_bandwidth for the custom capture bandwidth of the current mode instead. Returns the bandwidth that was set.";
        t.schema = Schema().add("bandwidth_hz", prop("number", "Channel bandwidth in Hz (positive)."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const double hz = needNum(a, "bandwidth_hz");
            if (!std::isfinite(hz) || hz <= 0) throw ToolError("bandwidth_hz must be positive");
            std::string err;
            if (!c.host.setBandwidthHz(hz, err)) throw ToolError("bandwidth: " + err);
            Json o = Json::object();
            o.setNum("bandwidth_hz", hz);
            o.set("status", statusSummary(c));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_capture_bandwidth"; t.title = "Set the capture bandwidth";
        t.description = "Set the custom capture bandwidth of the current mode in Hz: any positive width (the radio's sample rate and filter follow it); 0 = the mode's own bandwidth again. Returns the bandwidth that was set.";
        t.schema = Schema().add("capture_bandwidth_hz", prop("number", "Custom capture bandwidth in Hz; 0 = the mode's own bandwidth."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const double hz = needNum(a, "capture_bandwidth_hz");
            if (!std::isfinite(hz) || hz < 0) throw ToolError("capture_bandwidth_hz must be 0 or more (0 = the mode's own bandwidth)");
            std::string err;
            if (!c.host.setCaptureBandwidthHz(hz, err)) throw ToolError("capture bandwidth: " + err);
            Json o = Json::object();
            o.setNum("capture_bandwidth_hz", hz);
            o.set("status", statusSummary(c));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_auto_gain"; t.title = "Turn automatic gain on or off";
        t.description = "Turn automatic gain (AGC) on or off. Turn it off (with set_gain for a fixed value) for a level measurement, where the gain must not move. Returns the AGC state the receiver reports afterwards.";
        t.schema = Schema().add("enabled", prop("boolean", "True: automatic gain on; false: off."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            if (!a.has("enabled")) throw ToolError("give enabled (true or false)");
            const bool on = a.boolOr("enabled", false);
            std::string err;
            if (!c.host.setAutoGain(on, err)) throw ToolError("auto gain: " + err);
            Json st = statusSummary(c);
            Json o = Json::object();
            o.setBool("auto_gain", st.boolOr("agc", on));
            o.set("status", st);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_volume"; t.title = "Set the volume";
        t.description = "Set the audio volume from 0 (silent) to 1 (full). The value is clamped to that range. Returns the volume the host reports afterwards.";
        t.schema = Schema().add("level", prop("number", "Volume from 0 (silent) to 1 (full)."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double lv = needNum(a, "level");
            if (!std::isfinite(lv)) throw ToolError("level must be a number from 0 to 1");
            lv = std::max(0.0, std::min(1.0, lv));
            std::string err;
            if (!c.host.setVolume(lv, err)) throw ToolError("volume: " + err);
            Json o = Json::object();
            const std::string aj = c.host.audioJson();
            if (!aj.empty()) {
                const Json au = hostJson(aj);
                o.setNum("level", au.numOr("volume", lv));
                o.set("audio", au);
            } else o.setNum("level", lv);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_mute"; t.title = "Mute or unmute";
        t.description = "Mute (true) or unmute (false) the audio. Returns the mute state the host reports afterwards.";
        t.schema = Schema().add("muted", prop("boolean", "True: muted; false: sound on."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            if (!a.has("muted")) throw ToolError("give muted (true or false)");
            const bool m = a.boolOr("muted", false);
            std::string err;
            if (!c.host.setMute(m, err)) throw ToolError("mute: " + err);
            Json o = Json::object();
            const std::string aj = c.host.audioJson();
            if (!aj.empty()) {
                const Json au = hostJson(aj);
                o.setBool("muted", au.boolOr("muted", m));
                o.set("audio", au);
            } else o.setBool("muted", m);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_squelch"; t.title = "Set the squelch";
        t.description = "Set the squelch of the General receiver (on or off, automatic level or a fixed level in dB). The host only offers this on the General receiver mode; on any other mode it says so. Returns the values that were set.";
        t.schema = Schema()
                       .add("enabled", prop("boolean", "True: squelch on; false: off."), true)
                       .add("auto_level", prop("boolean", "True: the level follows the noise (default false)."))
                       .add("level_db", prop("number", "Fixed squelch level in dB (used when auto_level is false)."))
                       .done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            if (!a.has("enabled")) throw ToolError("give enabled (true or false)");
            const bool on = a.boolOr("enabled", false);
            const bool al = a.boolOr("auto_level", false);
            if (on && !al && !a.has("level_db")) throw ToolError("give level_db (a fixed level in dB) when auto_level is false");
            const double lv = a.numOr("level_db", 0);
            if (!std::isfinite(lv) || lv <= -140 || lv >= 20) throw ToolError("level_db must be between -140 and 20");
            std::string err;
            if (!c.host.setSquelch(on, al, lv, err)) throw ToolError("squelch: " + err);
            Json o = Json::object();
            o.setBool("enabled", on);
            o.setBool("auto_level", al);
            o.setNum("level_db", lv);
            const std::string aj = c.host.audioJson();
            if (!aj.empty()) o.set("audio", hostJson(aj));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "start_receiver"; t.title = "Start the receiver";
        t.description = "Start the receiver on the selected radio (or the radio with the given index) in the current mode and frequency.";
        t.schema = Schema().add("device", prop("integer", "Radio index from list_radios (optional).")).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string err;
            if (isRunning(c)) { if (!a.has("device")) return statusSummary(c); c.host.stop(err); err.clear(); }
            if (!c.host.start(a.has("device") ? (int)needNum(a, "device") : -1, err)) throw ToolError("could not start: " + err);
            return statusSummary(c);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "stop_receiver"; t.title = "Stop the receiver";
        t.description = "Stop the receiver (the radio is released).";
        t.schema = Schema().done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            std::string err;
            if (isRunning(c) && !c.host.stop(err)) throw ToolError("could not stop: " + err);
            return statusSummary(c);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "list_modes"; t.title = "List decoder modes";
        t.description = "The decoder modes OnAir has (several hundred): number, id, name, usual band, and well-known frequencies. Use query to narrow it (e.g. 'drm', 'ais', 'weather', 'pager'). Use the id with set_mode.";
        t.schema = Schema().add("query", prop("string", "Words to look for in the mode name or id.")).add("limit", prop("integer", "At most this many (default 40, at most 200).")).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const std::vector<ModeRow> rows = modeRows(c);
            const std::string q = lower(a.strOr("query"));
            const size_t lim = (size_t)std::max(1.0, std::min(200.0, a.numOr("limit", 40)));
            Json arr = Json::array();
            size_t total = 0;
            for (const ModeRow& r : rows) {
                if (!q.empty()) {
                    bool all = true;
                    const std::string hay = lower(r.name + " " + r.id + " " + r.sub);
                    size_t p = 0;
                    while (p < q.size()) {
                        size_t e = q.find(' ', p);
                        if (e == std::string::npos) e = q.size();
                        if (e > p && hay.find(q.substr(p, e - p)) == std::string::npos) all = false;
                        p = e + 1;
                    }
                    if (!all) continue;
                }
                total++;
                if (arr.arr.size() < lim) arr.push(modeRowJson(r));
            }
            Json o = Json::object();
            o.setNum("total_matching", (double)total);
            o.setNum("returned", (double)arr.arr.size());
            o.set("modes", arr);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_mode"; t.title = "Set the decoder mode";
        t.description = "Choose the decoder mode (by id, name or number from list_modes). The receiver restarts if it was running. Optionally tune to a frequency in the same step.";
        t.schema = Schema()
                       .add("mode", prop("string", "Mode id, name or number, e.g. 'drm', 'adsb', 'fm', 'dmr'."), true)
                       .add("frequency_mhz", prop("number", "Frequency to tune to afterwards (MHz)."))
                       .add("start", prop("boolean", "Start the receiver afterwards (default true)."))
                       .done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const std::vector<ModeRow> rows = modeRows(c);
            const ModeRow& r = needRow(rows, a.strOr("mode"));
            applyMode(c, r);
            std::string err;
            double hz = 0;
            if (freqArg(a, hz, "frequency_mhz", "frequency_hz", false) && !c.host.setFrequencyHz(hz, err)) throw ToolError("could not tune: " + err);
            if (a.boolOr("start", true)) { err.clear(); if (!c.host.start(-1, err)) throw ToolError("mode set, but the receiver did not start: " + err); }
            Json o = Json::object();
            o.set("mode", modeRowJson(r));
            o.set("status", statusSummary(c));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "scan_band"; t.title = "Scan a band for signals";
        t.description = "Look at a frequency range and list the signals in it: centre frequency, bandwidth, SNR, and a guess at what each is (the signal identifier's best candidates with confidence). "
                        "Ranges wider than the radio's capture window are covered in hops (each takes a few seconds). Use a wide sample rate (set_radio) to cover more per hop. The receiver must be able to run; the radio is left tuned at the last hop.";
        t.schema = Schema()
                       .add("start_mhz", prop("number", "Lower edge in MHz."), true)
                       .add("stop_mhz", prop("number", "Upper edge in MHz."), true)
                       .add("max_signals", prop("integer", "At most this many signals, strongest first (default 20)."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            const double lo = needNum(a, "start_mhz") * 1e6, hi = needNum(a, "stop_mhz") * 1e6;
            const size_t mx = (size_t)std::max(1.0, std::min(60.0, a.numOr("max_signals", 20)));
            int hops = 0;
            std::string note;
            const std::vector<Found> f = scanRange(c, lo, hi, mx, hops, note);
            Json o = Json::object();
            o.setNum("start_mhz", lo / 1e6);
            o.setNum("stop_mhz", hi / 1e6);
            o.setNum("hops", hops);
            Json arr = Json::array();
            for (const Found& g : f) arr.push(foundJson(g));
            o.setNum("signals_found", (double)f.size());
            o.set("signals", arr);
            if (f.empty()) o.setStr("note", "No signal above the noise floor in this range. Check the antenna and gain with get_receiver_health, or try another range.");
            if (!note.empty()) o.setStr("warning", note);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "identify_signal"; t.title = "Identify a signal";
        t.description = "Work out what the signal at a frequency is (modulation, bandwidth, symbol rate, ranked candidate modes with confidence and the evidence). Without bandwidth_khz it looks for the signal nearest to the frequency in the current capture window.";
        t.schema = Schema()
                       .add("frequency_mhz", prop("number", "Frequency of the signal in MHz."), true)
                       .add("bandwidth_khz", prop("number", "Width of the signal in kHz if you know it (e.g. 10 for DRM, 8000 for DVB-T); omit to let OnAir find it."))
                       .done();
        t.readOnly = false;
        t.fn = [](ToolCtx& c, const Json& a) {
            double hz = 0;
            freqArg(a, hz);
            SigCtx x = sigContext(c);
            std::string err;
            if (std::fabs(hz - x.rc) > x.rate * 0.4) {   // outside the window: retune onto it
                if (!c.host.setFrequencyHz(hz, err)) throw ToolError("could not tune: " + err);
                sleepMs((int)(600 * std::max(0.2, c.opt.scanDwellScale)));
                x = sigContext(c);
            }
            if (a.has("bandwidth_khz")) {
                const double bw = std::max(500.0, needNum(a, "bandwidth_khz") * 1e3);
                sigid::Capture& cap = c.eng->sigid();
                sigid::Result r;
                uint64_t seq = 0;
                cap.result(r, seq);
                const double sec = sigid::captureSeconds(x.rate) * c.opt.scanDwellScale;
                cap.start(x.rate, hz - x.rc, bw, x.rc, sec);
                const double t0 = nowS();
                while (!cap.result(r, seq)) {
                    if (nowS() - t0 > sec + 20) { cap.cancel(); throw ToolError("the identifier did not finish in time"); }
                    sleepMs(100);
                }
                Json o = resultJson(r, 5, true);
                o.setNum("frequency_mhz", hz / 1e6);
                return o;
            }
            const std::vector<Found> f = identifyAll(c, x, 16);
            const Found* best = nullptr;
            double bd = 1e18;
            for (const Found& g : f) {
                const double d = std::fabs(g.rfHz - hz);
                if (d < bd) { bd = d; best = &g; }
            }
            if (!best || bd > std::max(50e3, best->bwHz)) {
                Json o = Json::object();
                o.setStr("verdict", "no_signal");
                o.setStr("note", "No signal found near " + std::to_string(hz / 1e6) + " MHz in the current capture window. Try scan_band over a wider range, or check the gain.");
                o.setNum("signals_in_window", (double)f.size());
                return o;
            }
            Json o = resultJson(best->res, 5, true);
            o.setNum("frequency_mhz", std::round(best->rfHz) / 1e6);
            o.setNum("distance_from_requested_khz", std::round(bd / 100) / 10);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "auto_decode"; t.title = "Find a signal and decode it";
        t.description = "Find a signal and start decoding it: scans around the given frequency (or range), identifies what is there, picks the mode that fits (optionally the one you name), switches the decoder to it, tunes onto the signal and waits for the decoder to lock. "
                        "Returns what locked (mode, exact frequency), the decoder's state, and hints when it did not lock. Example: 'there is DRM around 15 MHz' -> frequency_mhz 15, mode 'drm'.";
        t.schema = Schema()
                       .add("frequency_mhz", prop("number", "Where to look, in MHz (the centre of the search)."))
                       .add("span_khz", prop("number", "Width of the search around frequency_mhz in kHz (default 1000)."))
                       .add("start_mhz", prop("number", "Or: lower edge of a range to search."))
                       .add("stop_mhz", prop("number", "Or: upper edge of a range to search."))
                       .add("mode", prop("string", "What you expect (id, name or number from list_modes, e.g. 'drm'). Prefers signals identified as that; if none is found it tries that mode blind on the frequency."))
                       .add("timeout_s", prop("integer", "How long to wait for the decoder to lock (default 30, at most 120)."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            double lo = 0, hi = 0, f0 = 0;
            if (a.has("start_mhz") && a.has("stop_mhz")) { lo = needNum(a, "start_mhz") * 1e6; hi = needNum(a, "stop_mhz") * 1e6; f0 = (lo + hi) / 2; }
            else if (freqArg(a, f0, "frequency_mhz", "frequency_hz", false)) { const double sp = std::max(10.0, std::min(40000.0, a.numOr("span_khz", 1000))) * 1e3; lo = f0 - sp / 2; hi = f0 + sp / 2; }
            else if (a.has("mode")) { f0 = 0; }
            else throw ToolError("give frequency_mhz (or start_mhz and stop_mhz), and/or a mode");
            const double waitSec = std::max(3.0, std::min(120.0, a.numOr("timeout_s", c.opt.decodeWaitSec)));
            const std::vector<ModeRow> rows = modeRows(c);
            const ModeRow* hint = nullptr;
            if (a.has("mode")) hint = &needRow(rows, a.strOr("mode"));
            Json o = Json::object();
            Json steps = Json::array();
            const ModeRow* pick = nullptr;
            double pickHz = f0;
            Json pickJson;
            if (f0 > 0) {
                int hops = 0;
                std::string note;
                std::vector<Found> found;
                try { found = scanRange(c, lo, hi, 20, hops, note); } catch (const ToolError& e) { steps.push(Json::string(std::string("scan failed: ") + e.what())); }
                steps.push(Json::string("scanned " + std::to_string(lo / 1e6) + " - " + std::to_string(hi / 1e6) + " MHz: " + std::to_string(found.size()) + " signal(s)"));
                double bestScore = -1;
                for (const Found& g : found) {
                    for (size_t i = 0; i < g.res.cands.size() && i < 3; i++) {
                        const sigid::Candidate& cd = g.res.cands[i];
                        const ModeRow* r = nullptr;
                        for (const ModeRow& m : rows) {
                            const std::string want = lower(cd.subId.empty() ? cd.modeId : cd.subId);
                            if (!want.empty() && (lower(m.id) == want || (!m.sub.empty() && lower(m.sub) == want))) { r = &m; break; }
                        }
                        if (!r && !cd.modeId.empty()) for (const ModeRow& m : rows) if (lower(m.id) == lower(cd.modeId) && m.sub.empty()) { r = &m; break; }
                        if (!r) continue;
                        double sc = cd.confidence * 100 + (cd.verify == sigid::VerifyConfirmed ? 15 : 0) + std::min(20.0, g.snr) * 0.5 - (double)i * 5;
                        if (hint) { if (r == hint || (r->family == hint->family && (hint->sub.empty() || r->sub == hint->sub))) sc += 200; else continue; }
                        if (sc > bestScore) { bestScore = sc; pick = r; pickHz = g.rfHz; pickJson = foundJson(g); }
                        break;
                    }
                }
                if (!pick && hint) { pick = hint; pickHz = f0; steps.push(Json::string("no signal identified as " + hint->name + "; trying it blind on " + std::to_string(f0 / 1e6) + " MHz")); }
            } else if (hint) { pick = hint; pickHz = hint->defMhz * 1e6; steps.push(Json::string("no frequency given: using the mode's usual frequency")); }
            if (!pick) {
                o.setBool("locked", false);
                o.setStr("result", "no_decodable_signal");
                o.set("steps", steps);
                o.setStr("note", "No signal was found that OnAir can decode in this range. Try a wider range, another time of day (HF propagation changes), or check the antenna and gain (get_receiver_health).");
                return o;
            }
            steps.push(Json::string("mode " + pick->name + " at " + std::to_string(pickHz / 1e6) + " MHz"));
            std::string err;
            if (isRunning(c)) c.host.stop(err);
            err.clear();
            if (!c.host.setMode(pick->family, pick->sub, err)) throw ToolError("could not set the mode " + pick->name + ": " + err);
            if (!c.host.setFrequencyHz(pickHz, err)) throw ToolError("could not tune: " + err);
            if (!c.host.start(-1, err)) throw ToolError("could not start the receiver: " + err);
            // wait for a lock
            const double t0 = nowS();
            Json tel;
            bool locked = false;
            while (nowS() - t0 < waitSec) {
                sleepMs(500);
                uint64_t seq = 0;
                tel = hostJson(c.host.telemetryJson(seq));
                if (tel.boolOr("locked", false)) { locked = true; break; }
                if (!isRunning(c)) break;
            }
            o.setBool("locked", locked);
            o.setStr("result", locked ? "locked" : "no_lock_yet");
            o.set("mode", modeRowJson(*pick));
            o.setNum("frequency_mhz", std::round(pickHz) / 1e6);
            if (!pickJson.isNull()) o.set("identified_as", pickJson);
            o.setNum("waited_s", std::round((nowS() - t0) * 10) / 10);
            o.set("steps", steps);
            o.set("decoder", trimmedTelemetry(tel));
            if (!locked) {
                const SpecInfo sp = spectrum(c, 256);
                o.set("hints", diagnose(c, status(c), tel, sp));
            }
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_decoder_state"; t.title = "Decoder state";
        t.description = "What the running decoder reports: lock, SNR, quality and the mode's own live data (services, counters, latest decoded items). Large tables are left out and named; use get_messages for decoded text.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            uint64_t seq = 0;
            const Json tel = hostJson(c.host.telemetryJson(seq));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("decoder", trimmedTelemetry(tel));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr"; t.title = "DMR parameters";
        t.description = "Every parameter of the DMR channel being decoded: colour code, slot state, signal quality and error counters, plus the call log (talkgroup, radio ID, talker alias, emergency, privacy), the text messages and the GPS (LRRP) fixes. Only when the running mode is DMR; otherwise it says which mode is running. The call, message and fix lists are newest first and capped, so a busy channel stays under the result limit.";
        t.schema = Schema()
                       .add("max_calls", prop("integer", "How many of the newest calls to return (default 20, at most 100)."))
                       .add("max_messages", prop("integer", "How many of the newest text messages to return (default 16, at most 16)."))
                       .add("max_locations", prop("integer", "How many of the newest GPS (LRRP) fixes to return (default 20, at most 100)."))
                       .add("include_eye", prop("boolean", "Also return the eye symbol values (default false)."))
                       .add("include_spectrum", prop("boolean", "Also return the channel spectrum bins (default false)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const Json tel = modeFields(c, "DMR", {"cc", "callLog"});
            const size_t maxCalls = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_calls", 20)));
            const size_t maxMsg = (size_t)std::max(0.0, std::min(16.0, a.numOr("max_messages", 16)));
            const size_t maxLoc = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_locations", 20)));
            // the scalar DMR state: every telemetry field except the big lists
            Json dmr = Json::object();
            for (const auto& kv : tel.obj) {
                bool isBig = false;
                for (const char* b : {"eye", "spectrumDb", "callLog", "messages", "locations", "recentBursts"})
                    if (kv.first == b) { isBig = true; break; }
                if (!isBig) dmr.set(kv.first, kv.second);
            }
            const Json* calls = tel.get("callLog");
            const Json* msgs = tel.get("messages");
            const Json* locs = tel.get("locations");
            const size_t nCalls = calls && calls->isArr() ? calls->arr.size() : 0;
            const size_t nMsgs = msgs && msgs->isArr() ? msgs->arr.size() : 0;
            const size_t nLocs = locs && locs->isArr() ? locs->arr.size() : 0;
            Json counts = Json::object();
            counts.setNum("calls_total", (double)nCalls);
            counts.setNum("messages_total", (double)nMsgs);
            counts.setNum("locations_total", (double)nLocs);
            counts.setNum("calls_returned", (double)std::min(maxCalls, nCalls));
            counts.setNum("messages_returned", (double)std::min(maxMsg, nMsgs));
            counts.setNum("locations_returned", (double)std::min(maxLoc, nLocs));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("dmr", dmr);
            o.set("calls", newestFirst(calls, maxCalls));
            o.set("messages", newestFirst(msgs, maxMsg));
            o.set("locations", newestFirst(locs, maxLoc));
            o.set("counts", counts);
            if (a.boolOr("include_eye", false) && tel.has("eye")) o.set("eye", *tel.get("eye"));
            if (a.boolOr("include_spectrum", false) && tel.has("spectrumDb")) o.set("spectrumDb", *tel.get("spectrumDb"));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "reset_dmr_stats"; t.title = "Reset the DMR counters";
        t.description = "Zero the DMR receiver's cumulative counters (blocksOk, blocksBad, calls and the other telemetry tallies), so measurements after a change start clean; the counters as reset come back. The call log, the messages and the locations are NOT cleared, and the BER estimator keeps its state. Only meaningful in DMR mode, but harmless to call whenever the host has a DMR receiver.";
        t.schema = Schema().done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            std::string out, err;
            if (!c.host.resetDmrStats(out, err)) throw ToolError("reset_dmr_stats: " + err);
            return hostJson(out);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_bursts"; t.title = "Raw DMR bursts";
        t.description = "The most recent raw DMR bursts (DMR mode only): each burst's 264 raw bits as 66 hex characters (33 bytes, most-significant bit first), its type (\"Voice A\", \"CSBK\", \"Idle\", \"RC\", \"unknown\", \"bad slot type\") and the time in seconds since the receiver started. Newest first, capped by max_bursts (at most 32). A burst with no recognisable structure is not kept. Only when the running mode is DMR; otherwise it says which mode is running.";
        t.schema = Schema()
                       .add("max_bursts", prop("integer", "How many of the newest raw bursts to return (default 20, at most 32)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const Json tel = modeFields(c, "DMR", {"cc", "callLog"});
            if (!tel.has("recentBursts")) throw ToolError("this build keeps no raw-burst buffer; rebuild the receiver with the get_dmr_bursts change");
            const size_t maxB = (size_t)std::max(0.0, std::min(32.0, a.numOr("max_bursts", 20)));
            const Json* bursts = tel.get("recentBursts");
            const size_t nB = bursts && bursts->isArr() ? bursts->arr.size() : 0;
            Json counts = Json::object();
            counts.setNum("bursts_total", (double)nB);
            counts.setNum("bursts_returned", (double)std::min(maxB, nB));
            counts.setNum("capacity", 32);
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("bursts", newestFirst(bursts, maxB));
            o.set("counts", counts);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_ais"; t.title = "AIS vessel table";
        t.description = "The AIS vessel table (AIS mode only): every vessel the receiver currently tracks (MMSI, name, position, course and speed), most recently heard first. Capped by max_vessels (default 48, at most 200); the counts carry the full total so a capped answer is visible. Only when the running mode is AIS; otherwise it says which mode is running.";
        t.schema = Schema()
                       .add("max_vessels", prop("integer", "How many of the most recently heard vessels to return (default 48, at most 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const Json tel = modeFields(c, "AIS", {"vessels"});
            const size_t maxV = (size_t)std::max(0.0, std::min(200.0, a.numOr("max_vessels", 48)));
            const Json* vessels = tel.get("vessels");
            const size_t nV = vessels && vessels->isArr() ? vessels->arr.size() : 0;
            Json counts = Json::object();
            counts.setNum("vessels_total", tel.has("vesselCount") ? tel.numOr("vesselCount", (double)nV) : (double)nV);
            counts.setNum("vessels_returned", (double)std::min(maxV, nV));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("vessels", firstN(vessels, maxV));
            o.set("counts", counts);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_vdes"; t.title = "VDES frames and bursts";
        t.description = "What the VDES receiver has decoded (VDES mode only): the ASM (Application-Specific Message) frames, newest first, and the VDE-TER burst log, newest first, with the frame and burst counters. The two lists are capped separately (max_frames and max_bursts, default 32 each, at most 200) and the counts carry the full totals, so a busy channel stays under the result limit. Only when the running mode is VDES; otherwise it says which mode is running.";
        t.schema = Schema()
                       .add("max_frames", prop("integer", "How many of the newest ASM frames to return (default 32, at most 200)."))
                       .add("max_bursts", prop("integer", "How many of the newest VDE-TER bursts to return (default 32, at most 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const Json tel = modeFields(c, "VDES", {"asms", "bursts"});
            const size_t maxF = (size_t)std::max(0.0, std::min(200.0, a.numOr("max_frames", 32)));
            const size_t maxB = (size_t)std::max(0.0, std::min(200.0, a.numOr("max_bursts", 32)));
            const Json* asms = tel.get("asms");
            const Json* bursts = tel.get("bursts");
            const size_t nF = asms && asms->isArr() ? asms->arr.size() : 0;
            const size_t nB = bursts && bursts->isArr() ? bursts->arr.size() : 0;
            Json counts = Json::object();
            counts.setNum("frames_total", (double)nF);
            counts.setNum("frames_returned", (double)std::min(maxF, nF));
            counts.setNum("bursts_total", (double)nB);
            counts.setNum("bursts_returned", (double)std::min(maxB, nB));
            if (tel.has("blocksOk")) counts.setNum("asm_frames_ok", tel.numOr("blocksOk", 0));
            if (tel.has("blocksBad")) counts.setNum("asm_frames_bad", tel.numOr("blocksBad", 0));
            if (tel.has("vdeBursts")) counts.setNum("vde_bursts_seen", tel.numOr("vdeBursts", 0));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("asm_frames", firstN(asms, maxF));
            o.set("vde_bursts", firstN(bursts, maxB));
            o.set("counts", counts);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_adsb"; t.title = "ADS-B aircraft table";
        t.description = "The ADS-B aircraft table (ADS-B mode only): every aircraft currently tracked (ICAO address, callsign, position, altitude, speed and heading). Capped by max_aircraft (default 48, at most 200); the counts carry the full total so a capped answer is visible. Only when the running mode is ADS-B; otherwise it says which mode is running.";
        t.schema = Schema()
                       .add("max_aircraft", prop("integer", "How many aircraft to return (default 48, at most 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const Json tel = modeFields(c, "ADS-B", {"aircraft"});
            const size_t maxA = (size_t)std::max(0.0, std::min(200.0, a.numOr("max_aircraft", 48)));
            const Json* aircraft = tel.get("aircraft");
            const size_t nA = aircraft && aircraft->isArr() ? aircraft->arr.size() : 0;
            Json counts = Json::object();
            counts.setNum("aircraft_total", tel.has("aircraftCount") ? tel.numOr("aircraftCount", (double)nA) : (double)nA);
            counts.setNum("aircraft_returned", (double)std::min(maxA, nA));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("aircraft", firstN(aircraft, maxA));
            o.set("counts", counts);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_p25"; t.title = "P25 parameters";
        t.description = "Every parameter of the P25 channel being decoded (Phase 1 only): NAC, the site (WACN, system ID, RFSS, site), signal quality and error counters, the call log (talkgroup, unit ID, encryption algorithm and key ID, emergency), the decoded control messages, the talkgroups and the trunking grants. Only when the running mode is P25; otherwise it says which mode is running. The lists are newest first and capped, so a busy channel stays under the result limit.";
        t.schema = Schema()
                       .add("max_calls", prop("integer", "How many of the newest calls to return (default 20, at most 100)."))
                       .add("max_events", prop("integer", "How many of the newest decoded control messages to return (default 20, at most 100)."))
                       .add("max_talkgroups", prop("integer", "How many of the most recently active talkgroups to return (default 20, at most 100)."))
                       .add("max_tsbks", prop("integer", "How many of the newest trunking control blocks to return (default 20, at most 100)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            int std = -1;
            const Json tel = modeFields(c, "P25", {"nac", "log", "site"}, &std);
            if (std == 181) throw ToolError("this is P25 Phase 2 (standard 181); get_p25 covers Phase 1 only");
            const size_t maxCalls = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_calls", 20)));
            const size_t maxEv = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_events", 20)));
            const size_t maxTg = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_talkgroups", 20)));
            const size_t maxTsbk = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_tsbks", 20)));
            const Json* calls = tel.get("log");
            const Json* evs = tel.get("events");
            const Json* tgs = tel.get("talkgroups");
            const Json* tsbks = tel.get("tsbks");
            const size_t nCalls = calls && calls->isArr() ? calls->arr.size() : 0;
            const size_t nEv = evs && evs->isArr() ? evs->arr.size() : 0;
            const size_t nTg = tgs && tgs->isArr() ? tgs->arr.size() : 0;
            const size_t nTsbk = tsbks && tsbks->isArr() ? tsbks->arr.size() : 0;
            Json counts = Json::object();
            counts.setNum("calls_total", (double)nCalls);
            counts.setNum("events_total", (double)nEv);
            counts.setNum("talkgroups_total", (double)nTg);
            counts.setNum("tsbks_total", (double)nTsbk);
            counts.setNum("calls_returned", (double)std::min(maxCalls, nCalls));
            counts.setNum("events_returned", (double)std::min(maxEv, nEv));
            counts.setNum("talkgroups_returned", (double)std::min(maxTg, nTg));
            counts.setNum("tsbks_returned", (double)std::min(maxTsbk, nTsbk));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("p25", scalarFields(tel, {"adjacent", "idens", "talkgroups", "log", "events", "patches", "affiliations", "tsbks"}));
            o.set("calls", firstN(calls, maxCalls));
            o.set("events", firstN(evs, maxEv));
            o.set("talkgroups", firstN(tgs, maxTg));
            o.set("tsbks", newestFirst(tsbks, maxTsbk));
            o.set("counts", counts);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_nxdn"; t.title = "NXDN parameters";
        t.description = "Every parameter of the NXDN channel being decoded: the radio access number (RAN), the baud (NXDN48 or NXDN96), signal quality and error counters, the site, and the call log (radio ID, talkgroup, cipher and key ID, status text, short data). Only when the running mode is NXDN; otherwise it says which mode is running. The lists are newest first and capped.";
        t.schema = Schema()
                       .add("max_calls", prop("integer", "How many of the newest calls to return (default 20, at most 100)."))
                       .add("max_events", prop("integer", "How many of the newest decoded control messages to return (default 20, at most 100)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const Json tel = modeFields(c, "NXDN", {"ran", "log", "siteInfo"});
            const size_t maxCalls = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_calls", 20)));
            const size_t maxEv = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_events", 20)));
            const Json* calls = tel.get("log");
            const Json* evs = tel.get("events");
            const size_t nCalls = calls && calls->isArr() ? calls->arr.size() : 0;
            const size_t nEv = evs && evs->isArr() ? evs->arr.size() : 0;
            Json counts = Json::object();
            counts.setNum("calls_total", (double)nCalls);
            counts.setNum("events_total", (double)nEv);
            counts.setNum("calls_returned", (double)std::min(maxCalls, nCalls));
            counts.setNum("events_returned", (double)std::min(maxEv, nEv));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("nxdn", scalarFields(tel, {"log", "events"}));
            o.set("calls", firstN(calls, maxCalls));
            o.set("events", firstN(evs, maxEv));
            o.set("counts", counts);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dstar"; t.title = "D-STAR parameters";
        t.description = "Every parameter of the D-STAR channel being decoded: header and slow-data counters, signal quality, the current call (MY, UR, repeater, slow-data text, GPS) and the call log, the slow-data messages and the reported positions (D-PRS / NMEA). Only when the running mode is D-STAR; otherwise it says which mode is running. The lists are newest first and capped.";
        t.schema = Schema()
                       .add("max_calls", prop("integer", "How many of the newest calls to return (default 20, at most 100)."))
                       .add("max_messages", prop("integer", "How many of the newest slow-data messages to return (default 16, at most 100)."))
                       .add("max_positions", prop("integer", "How many of the newest reported positions to return (default 20, at most 100)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const Json tel = modeFields(c, "D-STAR", {"headersOk", "log", "positions"});
            const size_t maxCalls = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_calls", 20)));
            const size_t maxMsg = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_messages", 16)));
            const size_t maxPos = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_positions", 20)));
            const Json* calls = tel.get("log");
            const Json* msgs = tel.get("messages");
            const Json* poss = tel.get("positions");
            const size_t nCalls = calls && calls->isArr() ? calls->arr.size() : 0;
            const size_t nMsgs = msgs && msgs->isArr() ? msgs->arr.size() : 0;
            const size_t nPos = poss && poss->isArr() ? poss->arr.size() : 0;
            Json counts = Json::object();
            counts.setNum("calls_total", (double)nCalls);
            counts.setNum("messages_total", (double)nMsgs);
            counts.setNum("positions_total", (double)nPos);
            counts.setNum("calls_returned", (double)std::min(maxCalls, nCalls));
            counts.setNum("messages_returned", (double)std::min(maxMsg, nMsgs));
            counts.setNum("positions_returned", (double)std::min(maxPos, nPos));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("dstar", scalarFields(tel, {"log", "messages", "positions"}));
            o.set("calls", firstN(calls, maxCalls));
            o.set("messages", firstN(msgs, maxMsg));
            o.set("positions", firstN(poss, maxPos));
            o.set("counts", counts);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_tetra"; t.title = "TETRA parameters";
        t.description = "Every parameter of the TETRA cell being decoded: the network identity (MCC, MNC, colour code, location area), the carriers and their services, neighbour cells, and whether the cell uses air-interface encryption. TETRA keeps no call log, subscriber identity or voice: the receiver only reports what the base station broadcasts in the clear, plus clear SDS messages and positions. Only when the running mode is TETRA; otherwise it says which mode is running. The lists are newest first and capped.";
        t.schema = Schema()
                       .add("max_cells", prop("integer", "How many of the most recently seen cells to return (default 20, at most 100)."))
                       .add("max_events", prop("integer", "How many of the newest events to return (default 20, at most 100)."))
                       .add("max_sds", prop("integer", "How many of the newest clear SDS messages to return (default 20, at most 100)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const Json tel = modeFields(c, "TETRA", {"cells", "sds"});
            const size_t maxCells = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_cells", 20)));
            const size_t maxEv = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_events", 20)));
            const size_t maxSds = (size_t)std::max(0.0, std::min(100.0, a.numOr("max_sds", 20)));
            const Json* cells = tel.get("cells");
            const Json* carriers = tel.get("carriers");
            const Json* evs = tel.get("events");
            const Json* sds = tel.get("sds");
            const size_t nCells = cells && cells->isArr() ? cells->arr.size() : 0;
            const size_t nCar = carriers && carriers->isArr() ? carriers->arr.size() : 0;
            const size_t nEv = evs && evs->isArr() ? evs->arr.size() : 0;
            const size_t nSds = sds && sds->isArr() ? sds->arr.size() : 0;
            Json car = Json::array();
            if (carriers && carriers->isArr()) car = *carriers;
            Json counts = Json::object();
            counts.setNum("cells_total", (double)nCells);
            counts.setNum("carriers_total", (double)nCar);
            counts.setNum("events_total", (double)nEv);
            counts.setNum("sds_total", (double)nSds);
            counts.setNum("cells_returned", (double)std::min(maxCells, nCells));
            counts.setNum("carriers_returned", (double)nCar);
            counts.setNum("events_returned", (double)std::min(maxEv, nEv));
            counts.setNum("sds_returned", (double)std::min(maxSds, nSds));
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.set("tetra", scalarFields(tel, {"carriers", "cells", "events", "sds"}));
            o.set("cells", firstN(cells, maxCells));
            o.set("carriers", car);
            o.set("events", firstN(evs, maxEv));
            o.set("sds", firstN(sds, maxSds));
            o.set("counts", counts);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_messages"; t.title = "Decoded messages";
        t.description = "Decoded messages and items since a cursor: pager text, ADS-B aircraft, AIS vessels, ACARS, APRS, text from broadcasts, ... each with type, time, mode, frequency and fields. Pass the 'next' value of the previous call as 'since' to get only new ones. Not every host keeps a message stream: if not, use get_decoder_state.";
        t.schema = Schema()
                       .add("since", prop("integer", "Cursor from the previous call (omit: the most recent messages)."))
                       .add("max", prop("integer", "At most this many (default 50, at most 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            uint64_t cur = a.has("since") ? (uint64_t)std::max(0.0, a.numOr("since", 0)) : 0;
            const size_t mx = (size_t)std::max(1.0, std::min(200.0, a.numOr("max", 50)));
            std::vector<std::string> lines;
            bool gap = false;
            if (!c.host.eventsSince(cur, a.has("since") ? mx : 512, lines, gap)) {
                uint64_t seq = 0;
                Json o = Json::object();
                o.setBool("message_stream", false);
                o.setStr("note", "This host keeps no message stream; the decoder's live data is in 'decoder'.");
                o.set("decoder", trimmedTelemetry(hostJson(c.host.telemetryJson(seq))));
                return o;
            }
            Json arr = Json::array();
            size_t from = lines.size() > mx ? lines.size() - mx : 0;   // no cursor given: the newest ones
            for (size_t i = from; i < lines.size(); i++) { Json e = hostJson(lines[i]); if (!e.isNull()) arr.push(e); else arr.push(Json::string(lines[i])); }
            Json o = Json::object();
            o.setBool("message_stream", true);
            o.setNum("next", (double)cur);
            // no cursor given: the client asked for the newest events, a fresh start, so a gap
            // from events the ring dropped long ago is not a gap in this client's stream
            o.setBool("gap", a.has("since") ? gap : false);
            o.setNum("count", (double)arr.arr.size());
            o.set("messages", arr);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_events"; t.title = "Raw event feed";
        t.description = "The host's raw event feed: the event lines since a cursor, newest last, with the next cursor and a gap flag, for polling incrementally. This reads the same message stream as get_messages but returns the lines as raw JSON text (one line per event) instead of parsed messages, so a monitor can keep up without re-reading everything. Pass the 'next' value of the previous call as 'since'. If the host keeps no stream it says so and gives the decoder state instead.";
        t.schema = Schema()
                       .add("since", prop("integer", "Cursor from the previous call (omit: the most recent events)."))
                       .add("max", prop("integer", "At most this many (default 50, at most 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            uint64_t cur = a.has("since") ? (uint64_t)std::max(0.0, a.numOr("since", 0)) : 0;
            const size_t mx = (size_t)std::max(1.0, std::min(200.0, a.numOr("max", 50)));
            std::vector<std::string> lines;
            bool gap = false;
            if (!c.host.eventsSince(cur, a.has("since") ? mx : 512, lines, gap)) {
                uint64_t seq = 0;
                Json o = Json::object();
                o.setBool("message_stream", false);
                o.setStr("note", "This host keeps no message stream; the decoder's live data is in 'decoder'.");
                o.set("decoder", trimmedTelemetry(hostJson(c.host.telemetryJson(seq))));
                return o;
            }
            Json arr = Json::array();
            size_t from = lines.size() > mx ? lines.size() - mx : 0;   // no cursor given: the newest ones
            for (size_t i = from; i < lines.size(); i++) arr.push(Json::string(lines[i]));
            Json o = Json::object();
            o.setBool("message_stream", true);
            o.setNum("next", (double)cur);
            // no cursor given: the client asked for the newest events, a fresh start, so a gap
            // from events the ring dropped long ago is not a gap in this client's stream
            o.setBool("gap", a.has("since") ? gap : false);
            o.setNum("count", (double)arr.arr.size());
            o.set("events", arr);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_log"; t.title = "Read the program log";
        t.description = "The program's own log: the lines the Log panel shows (receiver state changes, decoder slot lock / lost lines, sample-drop and USB warnings, frame-timing lines), each carrying the timestamp the engine put on it, newest last. Pass \"since\" from a previous answer's \"next\" for only the new lines; \"gap\": true means lines were dropped before they could be read. At most \"max\" lines (default 50) and about 40 KB of text come back per call, and \"next\" moves only past the lines actually returned, so nothing is skipped. Reading the log never clears or changes it. A host that keeps no log stream (the headless server for now) says so.";
        t.schema = Schema()
                       .add("since", prop("integer", "Cursor from the previous call (omit: the newest lines)."))
                       .add("max", prop("integer", "At most this many lines (default 50, at most 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const size_t mx = (size_t)std::max(1.0, std::min(200.0, a.numOr("max", 50)));
            const bool hasSince = a.has("since");
            uint64_t cur = hasSince ? (uint64_t)std::max(0.0, a.numOr("since", 0)) : 0;
            std::vector<std::string> lines;
            bool gap = false;
            // no cursor: a scratch fetch of the newest lines with no byte budget, trimmed below;
            // with a cursor the host itself stops at the count and the ~40 KB budget
            if (!c.host.logSince(cur, hasSince ? mx : 512, hasSince ? 40000 : (size_t)-1, lines, gap)) {
                Json o = Json::object();
                o.setBool("log_stream", false);
                o.setStr("note", "This host keeps no log stream.");
                return o;
            }
            Json arr = Json::array();
            if (hasSince) {
                for (const auto& l : lines) arr.push(Json::string(l));
            } else {
                // the newest lines within the count and the ~40 KB budget, taken from the end
                size_t bytes = 0, from = lines.size(), kept = 0;
                while (from > 0 && kept < mx) {
                    const size_t need = lines[from - 1].size() + 1;
                    if (kept > 0 && bytes + need > 40000) break;
                    bytes += need; from--; kept++;
                }
                for (size_t i = from; i < lines.size(); i++) arr.push(Json::string(lines[i]));
            }
            Json o = Json::object();
            o.setBool("log_stream", true);
            o.setNum("next", (double)cur);
            o.setBool("gap", hasSince ? gap : false);   // a fresh read is a fresh start, as in get_events
            o.setNum("count", (double)arr.arr.size());
            o.set("lines", arr);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "list_memories"; t.title = "List frequency memories";
        t.description = "The saved frequency memories (name, frequency, mode, group, tags), read only. Use one with tune or set_mode to jump to a known frequency. The host may offer none; then it says so.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.memoriesJson();
            if (j.empty()) throw ToolError("this host offers no frequency memories");
            return hostJson(j);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_audio"; t.title = "Audio state";
        t.description = "The audio state: volume (0 to 1) and whether it is muted. Read only; use set_volume and set_mute to change it.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.audioJson();
            if (j.empty()) throw ToolError("this host offers no audio state");
            return hostJson(j);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_volume"; t.title = "Read the volume";
        t.description = "The current volume (0 to 1), and whether the sound is muted: the volume field of the audio state get_audio reports. Read only; use set_volume to change it. Hosts with no audio state refuse.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.audioJson();
            if (j.empty()) throw ToolError("this host offers no audio state");
            const Json au = hostJson(j);
            Json o = Json::object();
            o.setNum("volume", au.numOr("volume", 0));
            if (au.has("muted")) o.setBool("muted", au.boolOr("muted", false));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_squelch"; t.title = "Read the squelch";
        t.description = "The General receiver's squelch as set_squelch sets it: enabled, whether the level follows the noise (auto_level) and the fixed level in dB. Read only. Hosts without a general receiver say so.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            bool on = false, al = false; double db = 0; std::string err;
            if (!c.host.squelchState(on, al, db, err)) throw ToolError("get_squelch: " + err);
            Json o = Json::object();
            o.setBool("enabled", on);
            o.setBool("auto_level", al);
            o.setNum("level_db", db);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_monitor"; t.title = "Read the audio monitor switch";
        t.description = "Whether the audio monitor (\"Hear this channel\": the tuned channel played through the speakers in any mode) is switched on. Read only; use set_monitor to change it. Hosts with no audio monitor (the headless server) refuse.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            bool on = false; std::string err;
            if (!c.host.monitorState(on, err)) throw ToolError("get_monitor: " + err);
            Json o = Json::object();
            o.setBool("enabled", on);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_monitor"; t.title = "Switch the audio monitor";
        t.description = "Switch the audio monitor (\"Hear this channel\") on or off: the same switch as the app's checkbox, saved the same way. The state after the change comes back. Hosts with no audio monitor (the headless server) refuse.";
        t.schema = Schema().add("enabled", prop("boolean", "True: monitor on; false: off."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            if (!a.has("enabled")) throw ToolError("give enabled (true or false)");
            const bool on = a.boolOr("enabled", false);
            std::string err;
            if (!c.host.setMonitor(on, err)) throw ToolError("set_monitor: " + err);
            bool now = on;
            c.host.monitorState(now, err);
            Json o = Json::object();
            o.setBool("enabled", now);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "list_sessions"; t.title = "List sessions";
        t.description = "The sessions the host knows: calls, threads and tracks, paged. Give a query to narrow them (the host decides what matches). The host may offer none; then it says so.";
        t.schema = Schema().add("query", prop("string", "Words to narrow the sessions (optional).")).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const std::string q = a.strOr("query");
            const std::string j = c.host.sessionsJson(q.empty() ? std::string() : "q=" + urlEncodeValue(q));
            if (j.empty()) throw ToolError("this host offers no session list");
            return hostJson(j);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_scheduler"; t.title = "Scheduled jobs";
        t.description = "The scheduled jobs the host knows (read only): what is set to run and when. The host may offer none; then it says so.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.schedulerJson();
            if (j.empty()) throw ToolError("this host offers no scheduler");
            return hostJson(j);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "add_memory"; t.title = "Add a frequency memory";
        t.description = "Store one entry in the frequency memory bank, the way the memory editor does: freqHz and name are required; mode, family, stdMode, sampleRateHz, bandwidthHz, radio and gain fill the rest of the entry. The stored entry comes back, and list_memories shows it. Hosts without a memory bank (the headless server) refuse.";
        t.schema = Schema()
                       .add("freqHz", prop("number", "The frequency in Hz."), true)
                       .add("name", prop("string", "The memory's name."), true)
                       .add("mode", prop("string", "The mode id (for example \"fm\" or \"pocsag\")."))
                       .add("family", prop("integer", "The mode family number, as in list_modes."))
                       .add("stdMode", prop("integer", "The engine's standard code for the mode (informative)."))
                       .add("sampleRateHz", prop("number", "Sample rate in Hz (0: automatic)."))
                       .add("bandwidthHz", prop("number", "Channel bandwidth in Hz (0: the mode's own)."))
                       .add("radio", prop("string", "The radio the memory was stored with (informative)."))
                       .add("gain", prop("number", "Gain in dB, for a radio with one gain control."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::map<std::string, JsonVal> body;
            for (const auto& kv : a.obj) {
                JsonVal v;
                if (kv.second.isNum()) { v.kind = JsonVal::Num; v.num = kv.second.num; }
                else if (kv.second.isStr()) { v.kind = JsonVal::Str; v.str = kv.second.str; }
                else if (kv.second.isBool()) { v.kind = JsonVal::Bool; v.b = kv.second.b; }
                else continue;
                body[kv.first] = v;
            }
            std::string out, err;
            if (!c.host.addMemory(body, out, err)) throw ToolError("add_memory: " + err);
            return hostJson(out);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "delete_memory"; t.title = "Delete a frequency memory";
        t.description = "Delete one entry from the frequency memory bank by its id (the id add_memory returned or list_memories shows). Only that one entry is deleted, and the deleted entry comes back as confirmation. An unknown id is an error, never a silent success. Hosts without a memory bank (the headless server) refuse.";
        t.schema = Schema().add("id", prop("integer", "The memory's id."), true).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            if (!a.has("id")) throw ToolError("give id (the memory's id)");
            const double idd = a.numOr("id", -1);
            if (idd < 0 || idd != std::floor(idd)) throw ToolError("id must be a non-negative integer");
            std::string out, err;
            if (!c.host.deleteMemory((uint64_t)idd, out, err)) throw ToolError("delete_memory: " + err);
            return hostJson(out);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "edit_memory"; t.title = "Edit a frequency memory";
        t.description = "Change fields of one memory-bank entry, by its id (from add_memory or list_memories): give only the fields to change (name, freqHz, mode, group, tags); the others keep their values, and the id never changes. The updated entry comes back. An unknown id is an error, never a silent success. Hosts without a memory bank (the headless server) refuse.";
        t.schema = Schema()
                       .add("id", prop("integer", "The memory's id."), true)
                       .add("name", prop("string", "The memory's name."))
                       .add("freqHz", prop("number", "The frequency in Hz."))
                       .add("mode", prop("string", "The mode id (for example \"fm\" or \"pocsag\")."))
                       .add("group", prop("string", "The group heading in the panel."))
                       .add("tags", prop("string", "Free words separated by commas."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            if (!a.has("id")) throw ToolError("give id (the memory's id)");
            const double idd = a.numOr("id", -1);
            if (idd < 0 || idd != std::floor(idd)) throw ToolError("id must be a non-negative integer");
            std::map<std::string, JsonVal> body;
            for (const auto& kv : a.obj) {
                JsonVal v;
                if (kv.second.isNum()) { v.kind = JsonVal::Num; v.num = kv.second.num; }
                else if (kv.second.isStr()) { v.kind = JsonVal::Str; v.str = kv.second.str; }
                else if (kv.second.isBool()) { v.kind = JsonVal::Bool; v.b = kv.second.b; }
                else continue;
                body[kv.first] = v;
            }
            std::string out, err;
            if (!c.host.editMemory((uint64_t)idd, body, out, err)) throw ToolError("edit_memory: " + err);
            return hostJson(out);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_memory"; t.title = "Read one frequency memory";
        t.description = "One entry of the frequency memory bank by its id (from add_memory or list_memories), in the same shape as a list_memories item. An unknown id is an error. Hosts without a memory bank (the headless server) refuse.";
        t.schema = Schema().add("id", prop("integer", "The memory's id."), true).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            if (!a.has("id")) throw ToolError("give id (the memory's id)");
            const double idd = a.numOr("id", -1);
            if (idd < 0 || idd != std::floor(idd)) throw ToolError("id must be a non-negative integer");
            std::string out, err;
            if (!c.host.memoryEntryJson((uint64_t)idd, out, err)) throw ToolError("get_memory: " + err);
            return hostJson(out);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_ppm"; t.title = "Read the radio's frequency correction (ppm)";
        t.description = "The selected radio's frequency correction in ppm: its stored \"ppm\" setting, the radio's clock error (positive when its clock runs fast, so signals show up below their real frequency). The same value the Calibrate frequency wizard and the radio settings show; it is stored per radio and survives restarts. Hosts without the setting (the headless server) refuse.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            double ppm = 0; std::string err;
            if (!c.host.ppmValue(ppm, err)) throw ToolError("get_ppm: " + err);
            Json o = Json::object();
            o.setNum("ppm", ppm);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_ppm"; t.title = "Set the radio's frequency correction (ppm)";
        t.description = "Set the selected radio's frequency correction in ppm: its clock error, positive when its clock runs fast (so to correct a radio whose clock runs 5.5 ppm slow, set -5.5; that is the value the Calibrate frequency wizard would store). It is the radio's own \"ppm\" setting: stored per radio, kept across restarts, and applied to a running receiver as a retune. The range is -200 to +200 ppm. Hosts without the setting (the headless server) refuse.";
        t.schema = Schema().add("ppm", prop("number", "The radio's clock error in ppm (-200 to +200)."), true).done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const double ppm = needNum(a, "ppm");
            if (!std::isfinite(ppm) || ppm < -200 || ppm > 200) throw ToolError("set_ppm: ppm must be between -200 and +200");
            std::string err;
            if (!c.host.setPpm(ppm, err)) throw ToolError("set_ppm: " + err);
            Json o = Json::object();
            o.setNum("ppm", ppm);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_spectrum"; t.title = "Spectrum";
        t.description = "The current spectrum of the capture window: centre, span, noise floor, the strongest peaks (frequency, dB over the floor, rough width) and optionally the bins (dBFS) downsampled to at most 512 values.";
        t.schema = Schema()
                       .add("bins", prop("integer", "Resolution used to look for peaks (default 512, 16 to 4096)."))
                       .add("include_bins", prop("boolean", "Also return the downsampled bins (at most 256 values, default false)."))
                       .add("max_peaks", prop("integer", "How many peaks to list (default 12)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            const int bins = (int)std::max(16.0, std::min(4096.0, a.numOr("bins", 512)));
            SpecInfo s = spectrum(c, bins);
            if (!s.ok && isRunning(c)) needSpectrumWait(c, s, bins, 4);
            if (!s.ok) throw ToolError("no spectrum: the receiver is not running or has not delivered samples (call start_receiver)");
            std::vector<float> sorted = s.db;
            std::sort(sorted.begin(), sorted.end());
            const float floor = sorted[sorted.size() / 2];
            const size_t n = s.db.size();
            const double bin = s.rateHz / (double)n, f0 = s.centreHz - s.rateHz / 2;
            Json o = Json::object();
            o.setNum("centre_mhz", s.centreHz / 1e6);
            o.setNum("span_mhz", s.rateHz / 1e6);
            o.setNum("noise_floor_dbfs", std::round(floor * 10) / 10);
            o.setNum("rms_dbfs", std::round(s.rms * 10) / 10);
            o.setNum("clip_fraction", s.clip);
            // peaks: local maxima 8 dB over the floor; width where it falls 6 dB
            std::vector<std::pair<float, size_t>> pk;
            for (size_t i = 1; i + 1 < n; i++) if (s.db[i] >= floor + 8 && s.db[i] >= s.db[i - 1] && s.db[i] > s.db[i + 1]) pk.push_back({s.db[i], i});
            std::sort(pk.begin(), pk.end(), [](const auto& x, const auto& y) { return x.first > y.first; });
            std::vector<size_t> taken;
            Json arr = Json::array();
            const size_t mp = (size_t)std::max(1.0, std::min(40.0, a.numOr("max_peaks", 12)));
            for (const auto& p : pk) {
                bool closeTo = false;
                for (size_t t2 : taken) if ((p.second > t2 ? p.second - t2 : t2 - p.second) < 3) closeTo = true;
                if (closeTo) continue;
                taken.push_back(p.second);
                size_t l = p.second, r = p.second;
                while (l > 0 && s.db[l] > p.first - 6) l--;
                while (r + 1 < n && s.db[r] > p.first - 6) r++;
                Json j = Json::object();
                j.setNum("frequency_mhz", std::round(f0 + ((double)p.second + 0.5) * bin) / 1e6);
                j.setNum("over_floor_db", std::round((p.first - floor) * 10) / 10);
                j.setNum("width_khz", std::round((double)(r - l) * bin / 100) / 10);
                arr.push(j);
                if (arr.arr.size() >= mp) break;
            }
            o.set("peaks", arr);
            if (a.boolOr("include_bins", false)) {
                const size_t out = std::min<size_t>(n, 256), grp = (n + out - 1) / out;
                Json b = Json::array();
                for (size_t i = 0; i < n; i += grp) { float m = s.db[i]; for (size_t k = i + 1; k < std::min(n, i + grp); k++) m = std::max(m, s.db[k]); b.push(Json::number(std::round(m * 10) / 10)); }
                o.set("bins_dbfs", b);
                o.setNum("bin_width_khz", std::round((double)grp * bin / 100) / 10);
                o.setNum("first_bin_mhz", f0 / 1e6);
            }
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_receiver_health"; t.title = "Receiver health (why it is not decoding)";
        t.description = "SNR, lock, signal level, clipping, load, and a list of plain-language hints about why the decoder is not decoding (wrong frequency, too much or too little gain, sample rate too low, no signal, overload ...).";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            uint64_t seq = 0;
            const Json st = status(c), tel = hostJson(c.host.telemetryJson(seq));
            const SpecInfo sp = spectrum(c, 256);
            Json o = Json::object();
            o.set("status", statusSummary(c));
            o.setBool("locked", tel.boolOr("locked", false));
            if (const Json* v = tel.get("snrDb")) o.set("snr_db", *v);
            if (const Json* v = tel.get("quality")) o.set("quality", *v);
            if (sp.ok) { o.setNum("input_level_dbfs", std::round(sp.rms * 10) / 10); o.setNum("clip_fraction", sp.clip); }
            o.set("hints", diagnose(c, st, tel, sp));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "start_recording"; t.title = "Start recording";
        t.description = "Start recording the raw IQ samples or the demodulated audio. The file is kept by the program (you get its name, not a path).";
        t.schema = Schema().add("kind", enumProp("What to record.", {"iq", "audio"}), true).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            const std::string k = a.strOr("kind");
            if (k != "iq" && k != "audio") throw ToolError("kind must be 'iq' or 'audio'");
            std::string err;
            if (!c.host.recordStart(k, err)) throw ToolError("recording: " + err);
            Json o = Json::object();
            o.set("recording", hostJson(c.host.recordingJson()));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "stop_recording"; t.title = "Stop recording";
        t.description = "Stop the recording that start_recording began.";
        t.schema = Schema().done();
        t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            std::string err;
            if (!c.host.recordStop(err)) throw ToolError("recording: " + err);
            Json o = Json::object();
            o.set("recording", hostJson(c.host.recordingJson()));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_recording_status"; t.title = "Recording status";
        t.description = "Is a recording running, which file, how long.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.recordingJson();
            if (j.empty()) throw ToolError("this host has no recorder");
            Json o = Json::object();
            o.set("recording", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "list_recordings"; t.title = "List recorded files";
        t.description = "List all IQ and audio recording files in OnAir's recordings directory with size and modification timestamp.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.listRecordingsJson();
            Json o = Json::object();
            o.set("recordings", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "delete_recording"; t.title = "Delete a recorded file";
        t.description = "Delete a specific recording file by name from OnAir's recordings directory.";
        t.schema = Schema().add("name", prop("string", "File name to delete (e.g. onair_20261114_120000.wav)."), true).done();
        t.destructive = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string name = a.strOr("name");
            if (name.empty()) throw ToolError("missing file name");
            std::string err;
            if (!c.host.deleteRecording(name, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("deleted", true);
            o.setStr("name", name);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "add_recording_marker"; t.title = "Add marker or note to recording";
        t.description = "Add a timestamped tag or note marker to a recording for later reference in .onair-tags.tsv.";
        t.schema = Schema()
                       .add("file", prop("string", "Recording file name."), true)
                       .add("tag", prop("string", "Tag label (e.g. #vdes, #emergency, #dx)."), true)
                       .add("note", prop("string", "Descriptive note."), false)
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string file = a.strOr("file");
            std::string tag = a.strOr("tag");
            std::string note = a.strOr("note");
            if (file.empty() || tag.empty()) throw ToolError("file and tag are required");
            std::string err;
            if (!c.host.addRecordingMarker(file, tag, note, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("marked", true);
            o.setStr("file", file);
            o.setStr("tag", tag);
            if (!note.empty()) o.setStr("note", note);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "export_iq_data"; t.title = "Export raw IQ complex samples";
        t.description = "Export a recent slice of complex IQ samples for offline signal analysis, FFT, or constellation evaluation.";
        t.schema = Schema().add("max_samples", prop("integer", "Maximum number of complex samples (default 512, max 4096).")).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            int maxN = (int)a.numOr("max_samples", 512);
            const std::string j = c.host.exportIqJson(maxN);
            Json o = Json::object();
            o.set("iq_data", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_signal_quality"; t.title = "Detailed RF signal quality metrics";
        t.description = "Detailed physical-layer RF quality metrics: SNR, MER, EVM, frequency offset, and synchronization lock status.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.signalQualityJson();
            Json o = Json::object();
            o.set("quality", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_performance_stats"; t.title = "Engine performance statistics";
        t.description = "Engine performance statistics: sample rate, buffer state, drops, and recording status.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.performanceStatsJson();
            Json o = Json::object();
            o.set("performance", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "switch_device"; t.title = "Switch active SDR radio device";
        t.description = "Switch the active SDR radio or input source by device index (from list_radios).";
        t.schema = Schema().add("device", prop("integer", "Radio index from list_radios."), true).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            int dev = (int)needNum(a, "device");
            std::string err;
            if (!c.host.start(dev, err)) throw ToolError("failed to switch radio: " + err);
            Json o = Json::object();
            o.set("status", hostJson(c.host.statusJson()));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "export_memories"; t.title = "Export frequency memories";
        t.description = "Export all frequency memories in JSON format.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.memoriesJson();
            Json o = Json::object();
            o.set("memories", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "pause_recording"; t.title = "Pause active recording";
        t.description = "Temporarily pause sample writing to the active recording file without closing the file session.";
        t.schema = Schema().done();
        t.fn = [](ToolCtx& c, const Json&) {
            std::string err;
            if (!c.host.recordPause(err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("paused", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "resume_recording"; t.title = "Resume paused recording";
        t.description = "Resume writing samples to the previously paused recording file.";
        t.schema = Schema().done();
        t.fn = [](ToolCtx& c, const Json&) {
            std::string err;
            if (!c.host.recordResume(err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("resumed", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "batch_edit_memories"; t.title = "Batch edit or add memories";
        t.description = "Batch update, add, or tag frequency channels in the memory bank.";
        t.schema = Schema().add("channels", prop("string", "JSON formatted array or text specifying channel updates."), true).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string channels = a.strOr("channels");
            std::string err;
            if (!c.host.batchEditMemories(channels, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("success", true);
            o.set("memories", hostJson(c.host.memoriesJson()));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "create_freq_group"; t.title = "Create frequency group";
        t.description = "Create a labeled group category for frequency presets (e.g. 'Aviation', 'Marine', 'Ham-VHF', 'Repeater').";
        t.schema = Schema()
                       .add("name", prop("string", "Unique name of the frequency group."), true)
                       .add("description", prop("string", "Optional description of the group's purpose."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string name = a.strOr("name");
            std::string desc = a.strOr("description");
            if (name.empty()) throw ToolError("group name is required");
            std::string err;
            if (!c.host.createFreqGroup(name, desc, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("created", true);
            o.setStr("group", name);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "load_freq_group"; t.title = "Load frequency group channels";
        t.description = "Retrieve all saved frequency memory channels belonging to a specific group.";
        t.schema = Schema().add("name", prop("string", "Name of the group to query."), true).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string name = a.strOr("name");
            if (name.empty()) throw ToolError("group name is required");
            const std::string j = c.host.loadFreqGroup(name);
            Json o = Json::object();
            o.set("group_data", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_waterfall"; t.title = "Retrieve real-time waterfall data stream";
        t.description = "Fetch rolling historical spectrum density lines for waterfall display and signal occupancy monitoring.";
        t.schema = Schema()
                       .add("lines", prop("integer", "Number of waterfall history lines (1-64, default 8)."))
                       .add("bins", prop("integer", "FFT frequency bins per line (16-1024, default 128)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            int lines = (int)a.numOr("lines", 8);
            int bins = (int)a.numOr("bins", 128);
            const std::string j = c.host.waterfallJson(lines, bins);
            Json o = Json::object();
            o.set("waterfall", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "calibrate_iq"; t.title = "Perform IQ imbalance and DC offset calibration";
        t.description = "Trigger automatic hardware and DSP IQ imbalance and DC offset calibration on the active receiver.";
        t.schema = Schema().done();
        t.fn = [](ToolCtx& c, const Json&) {
            std::string res, err;
            if (!c.host.calibrateIq(res, err)) throw ToolError(err);
            Json o = Json::object();
            o.set("calibration", hostJson(res));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "run_self_test"; t.title = "Run SDR engine self-test diagnostics";
        t.description = "Perform comprehensive diagnostic self-tests on the SDR DSP pipeline, buffers, sample clock, and attached radio hardware.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.selfTestJson();
            Json o = Json::object();
            o.set("diagnostics", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "scan_frequencies"; t.title = "Scan a list of discrete frequencies";
        t.description = "Perform rapid sequential scanning across a list of frequencies (in Hz or comma-separated string) and measure signal levels.";
        t.schema = Schema()
                       .add("frequencies", prop("string", "Comma-separated list of frequency values in Hz (e.g. '144200000,144300000,145000000')."), true)
                       .add("dwell_ms", prop("integer", "Dwell time per channel in milliseconds (default 50)."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string freqs = a.strOr("frequencies");
            int dwell = (int)a.numOr("dwell_ms", 50);
            if (freqs.empty()) throw ToolError("frequencies parameter is required");
            const std::string j = c.host.scanFrequenciesJson(freqs, dwell);
            Json o = Json::object();
            o.set("scan_results", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "schedule_scan"; t.title = "Schedule a recurring frequency scan";
        t.description = "Register an automated recurring frequency scan job using a standard cron expression or target frequency group.";
        t.schema = Schema()
                       .add("cron", prop("string", "5-field cron expression or recurring interval."), true)
                       .add("target", prop("string", "Frequency group name or band plan to scan."), true)
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string cron = a.strOr("cron");
            std::string target = a.strOr("target");
            if (cron.empty() || target.empty()) throw ToolError("cron and target are required");
            std::string err;
            if (!c.host.scheduleScan(cron, target, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("scheduled", true);
            o.setStr("cron", cron);
            o.setStr("target", target);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_signal_alert"; t.title = "Configure signal detection alert";
        t.description = "Set an automated event alert triggered when RF energy on a specific frequency crosses a power threshold.";
        t.schema = Schema()
                       .add("frequency_hz", prop("number", "Target frequency in Hz."), true)
                       .add("threshold_db", prop("number", "Signal detection threshold in dBFS (e.g. -60.0)."), true)
                       .add("alert_type", prop("string", "Alert type: 'carrier_detected', 'squelch_open', or 'loss'."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            double freq = a.numOr("frequency_hz", 0);
            double thres = a.numOr("threshold_db", -60.0);
            std::string type = a.strOr("alert_type", "carrier_detected");
            if (freq <= 0) throw ToolError("valid frequency_hz is required");
            std::string err;
            if (!c.host.setSignalAlert(freq, thres, type, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("alert_configured", true);
            o.setNum("frequency_hz", freq);
            o.setNum("threshold_db", thres);
            o.setStr("type", type);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_storage_alert"; t.title = "Configure storage space alert";
        t.description = "Set an alert threshold for remaining disk storage space dedicated to recordings.";
        t.schema = Schema().add("min_free_gb", prop("number", "Minimum free disk space in Gigabytes."), true).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            double minGb = a.numOr("min_free_gb", 5.0);
            std::string err;
            if (!c.host.setStorageAlert(minGb, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("storage_ok", true);
            o.setNum("threshold_gb", minGb);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "generate_report"; t.title = "Generate comprehensive reception and activity report";
        t.description = "Generate a comprehensive summary report of SDR uptime, active demodulator statistics, band occupancy, and recording counts.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.generateReportJson();
            Json o = Json::object();
            o.set("report", hostJson(j));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "extract_recording_segment"; t.title = "Extract snippet from recording file";
        t.description = "Extract a specific time-slice segment from an existing IQ or audio recording file into a new file.";
        t.schema = Schema()
                       .add("source_file", prop("string", "Name of the source recording file."), true)
                       .add("start_seconds", prop("number", "Start offset in seconds."), true)
                       .add("duration_seconds", prop("number", "Duration of snippet in seconds."), true)
                       .add("dest_file", prop("string", "Destination snippet file name (optional)."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string src = a.strOr("source_file");
            double start = a.numOr("start_seconds", 0.0);
            double dur = a.numOr("duration_seconds", 10.0);
            std::string dest = a.strOr("dest_file");
            if (src.empty()) throw ToolError("source_file is required");
            std::string err;
            if (!c.host.extractRecordingSegment(src, start, dur, dest, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("extracted", true);
            o.setStr("source", src);
            o.setStr("destination", dest.empty() ? ("segment_" + src) : dest);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "search_frequencies"; t.title = "Search the frequency database";
        t.description = "Search OnAir's built-in database of well-known frequencies (broadcast, aviation, marine, ham, satellites, beacons, utility ...). Query words match name, notes, mode, region and category; a number matches a frequency in MHz ('15', '162.4').";
        t.schema = Schema()
                       .add("query", prop("string", "Words or a frequency in MHz."))
                       .add("mode", prop("string", "Limit to one mode id (see list_modes)."))
                       .add("region", prop("string", "Limit to a region (EU, US, UK, DE, GLOBAL ...)."))
                       .add("limit", prop("integer", "At most this many (default 25, at most 100)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx&, const Json& a) {
            FreqQuery q;
            q.text = a.strOr("query");
            q.mode = a.strOr("mode");
            q.region = a.strOr("region");
            const auto& all = builtinFrequencies();
            const std::vector<size_t> idx = freqSearch(all, q);
            const size_t lim = (size_t)std::max(1.0, std::min(100.0, a.numOr("limit", 25)));
            Json arr = Json::array();
            for (size_t i = 0; i < idx.size() && i < lim; i++) {
                const FreqEntry& e = all[idx[i]];
                Json j = Json::object();
                j.setNum("mhz", (double)e.hz / 1e6);
                j.setStr("name", e.name);
                j.setStr("mode", e.mode);
                if (!e.region.empty()) j.setStr("region", e.region);
                if (!e.category.empty()) j.setStr("category", e.category);
                if (e.bwHz > 0) j.setNum("bandwidth_khz", e.bwHz / 1e3);
                if (!e.notes.empty()) j.setStr("notes", e.notes.size() > 160 ? e.notes.substr(0, 160) + "..." : e.notes);
                arr.push(j);
            }
            Json o = Json::object();
            o.setNum("total_matching", (double)idx.size());
            o.set("entries", arr);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_band_plan"; t.title = "Band plan at a frequency";
        t.description = "What the built-in band plans say about a frequency: the band (broadcast, ham, airband, marine ...), its service, channel raster and suggested modes.";
        t.schema = Schema().add("frequency_mhz", prop("number", "Frequency in MHz."), true).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx&, const Json& a) {
            double hz = 0;
            freqArg(a, hz);
            Json o = Json::object();
            o.setNum("frequency_mhz", hz / 1e6);
            o.set("bands", bandPlanFor(hz));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_codec_status"; t.title = "Voice codec status";
        t.description = "Which user-installed voice codecs are present (OnAir ships none; digital voice modes need the user to install a codec plug-in, see docs/CODECS.md). Shows installed / not installed per codec and which modes need it. Does not load or run anything.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx&, const Json&) {
            struct C { const char* id; const char* modes; };
            static const C codecs[] = {{"ambe2", "DMR, NXDN, dPMR"}, {"ambe", "D-STAR"}, {"aeroambe", "Inmarsat Aero C channel voice"}, {"iridium", "Iridium voice"},
                                       {"imbe", "P25 phase 1"}, {"tetra", "TETRA (unencrypted)"}, {"tetrapol", "TETRAPOL (clear)"}, {"ysf", "Yaesu System Fusion"}};
            const std::vector<codec::CodecDir> dirs = codec::systemCodecDirs();
            Json arr = Json::array();
            for (const C& cd : codecs) {
                const std::string file = codec::speechCodecFileName(cd.id);
                std::string where;
                for (const codec::CodecDir& d : dirs) {
                    std::error_code ec;
                    if (std::filesystem::is_regular_file(codec::joinPath(d.path, file), ec)) { where = d.source; break; }
                }
                Json j = Json::object();
                j.setStr("codec", cd.id);
                j.setStr("modes", cd.modes);
                j.setBool("installed", !where.empty());
                if (!where.empty()) j.setStr("found_in", where);
                arr.push(j);
            }
            Json o = Json::object();
            o.set("codecs", arr);
            o.setStr("note", "OnAir never ships patented speech codecs; the user installs them (docs/CODECS.md). The AI cannot install one.");
            return o;
        };
        add(t);
    }
    // ---- transmit: only when the user turned the separate TX switch on
    {
        Tool t;
        t.name = "set_demod"; t.title = "Set the general demodulator";
        t.description = "Choose the General receiver's demodulator by name: nfm, wfm, am, usb, lsb, cw, dsb, raw (the raw I/Q passthrough) or cwl. The same change the General panel's demodulator selector makes. Hosts without a general demodulator control (the headless server) refuse.";
        t.schema = Schema()
                       .add("demod", prop("string", "The demodulator: nfm, wfm, am, usb, lsb, cw, dsb, raw or cwl."), true)
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            static const char* names[] = {"nfm", "wfm", "am", "usb", "lsb", "cw", "dsb", "raw", "cwl"};
            std::string want = a.strOr("demod");
            for (char& ch : want) if (ch >= 'A' && ch <= 'Z') ch = (char)(ch - 'A' + 'a');
            int demod = -1;
            for (int i = 0; i < (int)(sizeof names / sizeof names[0]); i++) if (want == names[i]) { demod = i; break; }
            if (demod < 0) throw ToolError("set_demod: no such demodulator \"" + a.strOr("demod") + "\" (nfm, wfm, am, usb, lsb, cw, dsb, raw or cwl)");
            if (demod >= (int)dect2::GenDemodCount) throw ToolError("set_demod: demodulator out of range");
            std::string err;
            if (!c.host.setDemod(demod, err)) throw ToolError("set_demod: " + err);
            Json o = Json::object();
            o.setStr("demod", names[demod]);
            o.setNum("demod_index", (double)demod);
            o.set("status", statusSummary(c));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "list_tx_modes"; t.title = "List transmit modes";
        t.description = "Every transmit mode the program knows: id, name, the standard's mode code, variant and sample rates. A listing only — it never starts a transmission, and it answers whether or not AI transmit control is enabled.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx&, const Json&) {
            const std::vector<dect2::TxModeSpec>& modes = dect2::txModes();
            Json arr = Json::array();
            for (const dect2::TxModeSpec& m : modes) {
                Json o = Json::object();
                o.setStr("id", m.id);
                o.setStr("name", m.name);
                o.setNum("stdMode", (double)m.stdMode);
                o.setNum("variant", (double)m.variant);
                o.setNum("nominalRateHz", m.nominalRateHz);
                o.setNum("minRateHz", m.minRateHz);
                o.set("fixedRate", Json::boolean(m.fixedRate));
                o.setStr("generator", m.generator);
                arr.push(o);
            }
            Json o = Json::object();
            o.setNum("count", (double)modes.size());
            o.set("modes", arr);
            return o;
        };
        add(t);
    }
    // =========================================================================
    // Batch 4 MCP Tools (4.0.2) - 22 tools (Research, Operations & Data)
    // =========================================================================
    {
        Tool t;
        t.name = "get_channel_occupancy"; t.title = "Measure channel occupancy percentage";
        t.description = "Compute spectrum activity and channel occupancy percentage across a frequency span or list of channels over a measurement window.";
        t.schema = Schema()
                       .add("start_mhz", prop("number", "Start frequency in MHz (e.g. 156.0)."))
                       .add("end_mhz", prop("number", "End frequency in MHz (e.g. 163.0)."))
                       .add("channels", prop("string", "Optional JSON array of center frequencies in MHz."))
                       .add("window_seconds", prop("number", "Measurement window in seconds (default 60.0)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double startHz = a.numOr("start_mhz", 156.0) * 1e6;
            double endHz = a.numOr("end_mhz", 163.0) * 1e6;
            std::string channels = a.strOr("channels");
            double windowSec = a.numOr("window_seconds", 60.0);
            return hostJson(c.host.channelOccupancyJson(startHz, endHz, channels, windowSec));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_sonde"; t.title = "Current radiosonde telemetry";
        t.description = "Retrieve telemetry of the radiosonde currently being tracked (RS41, RS92, DFM, M10, M20, iMet, LMS6, iMS-100, MRZ): position, altitude, temperature, humidity, pressure and signal strength.";
        t.schema = Schema().add("type", prop("string", "Filter by radiosonde model (e.g. 'RS41', 'M10').")).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string type = a.strOr("type");
            return hostJson(c.host.sondeJson(type, true));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_radiosonde"; t.title = "List decoded radiosondes";
        t.description = "List every radiosonde decoded in this session, most recently heard first, with each one's latest telemetry.";
        t.schema = Schema().add("type", prop("string", "Filter by radiosonde model (e.g. 'RS41', 'M10').")).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string type = a.strOr("type");
            return hostJson(c.host.sondeJson(type, false));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "predict_sonde_landing"; t.title = "Predict radiosonde landing coordinates";
        t.description = "Calculate estimated landing point, descent trajectory, and touchdown timestamp using atmospheric wind models.";
        t.schema = Schema().add("sonde_id", prop("string", "Sonde serial ID. Omit to predict for currently tracked sonde.")).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string sondeId = a.strOr("sonde_id");
            return hostJson(c.host.predictSondeLandingJson(sondeId));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_calls"; t.title = "Get DMR call logs";
        t.description = "Retrieve detailed DMR call history from session database including talkgroup, slot, times, call duration, and RF metrics.";
        t.schema = Schema()
                       .add("since_minutes", prop("number", "Return calls recorded in the last N minutes (default 60)."))
                       .add("talkgroup", prop("number", "Filter by destination Talkgroup (TG)."))
                       .add("slot", prop("number", "Filter by timeslot (1 or 2)."))
                       .add("src_id", prop("number", "Filter by source Radio ID."))
                       .add("limit", prop("number", "Maximum number of call records to return (default 50)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double sinceMin = a.numOr("since_minutes", 60.0);
            int tg = (int)a.numOr("talkgroup", 0);
            int slot = (int)a.numOr("slot", 0);
            int srcId = (int)a.numOr("src_id", 0);
            int limit = (int)a.numOr("limit", 50);
            return hostJson(c.host.dmrCallsJson(sinceMin, tg, slot, srcId, limit));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_rds"; t.title = "Get FM RDS broadcast metadata";
        t.description = "Read current Radio Data System (RDS/RBDS) decodes from the FM broadcast receiver, including PS, RadioText, PI, and PTY.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.rdsJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_fm_stations"; t.title = "Scan and list received FM broadcast stations";
        t.description = "Scan the FM broadcast band and list active carrier frequencies, signal strengths, and decoded station names.";
        t.schema = Schema()
                       .add("start_mhz", prop("number", "Start frequency in MHz (default 87.5)."))
                       .add("end_mhz", prop("number", "End frequency in MHz (default 108.0)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double startHz = a.numOr("start_mhz", 87.5) * 1e6;
            double endHz = a.numOr("end_mhz", 108.0) * 1e6;
            return hostJson(c.host.fmStationsJson(startHz, endHz));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_network_discovery"; t.title = "Toggle network SDR radio auto-discovery";
        t.description = "Enable or disable mDNS and UDP network discovery for remote radios (USRP, SoapyRemote, PlutoSDR). Setting is persisted to preferences.";
        t.schema = Schema().add("enabled", prop("boolean", "True to enable network radio search, false to disable."), true).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            bool enabled = a.boolOr("enabled", true);
            std::string err;
            if (!c.host.setNetworkDiscovery(enabled, err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("network_discovery", enabled);
            o.setBool("persisted", true);
            o.setStr("message", enabled ? "Network discovery enabled. Remote network radios will be probed." : "Network discovery disabled.");
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "restart_receiver"; t.title = "Cleanly restart active receiver session";
        t.description = "Stop and restart the active receiver stream on the current radio, maintaining frequency, mode, and gain settings without restarting the application.";
        t.schema = Schema().add("radio_index", prop("number", "Optional radio index to restart.")).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            int radioIndex = (int)a.numOr("radio_index", -1);
            std::string res, err;
            if (!c.host.restartReceiver(radioIndex, res, err)) throw ToolError(err);
            return hostJson(res);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "restart_app"; t.title = "Restart the OnAir application instance";
        t.description = "Gracefully restart the OnAir process and recover state (radio, frequency, mode). Client should reconnect to verify.";
        t.schema = Schema().done();
        t.fn = [](ToolCtx& c, const Json&) {
            std::string err;
            if (!c.host.restartApp(err)) throw ToolError(err);
            Json o = Json::object();
            o.setBool("restarting", true);
            o.setStr("message", "OnAir application is saving state and restarting. Please reconnect to verify.");
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "save_preset"; t.title = "Save current receiver state as a named preset";
        t.description = "Store current radio device, frequency, demodulation mode, gains, PPM correction, bandwidth, and squelch as a named preset.";
        t.schema = Schema()
                       .add("name", prop("string", "Unique name for the preset."), true)
                       .add("notes", prop("string", "Optional descriptive notes for this preset."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string name = a.strOr("name");
            std::string notes = a.strOr("notes");
            std::string presetId, err;
            if (!c.host.savePreset(name, notes, presetId, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("preset_id", presetId);
            o.setStr("name", name);
            o.setBool("saved", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "load_preset"; t.title = "Apply a stored preset to the receiver";
        t.description = "Load and tune the receiver to the configuration saved in a preset by name or ID.";
        t.schema = Schema().add("name", prop("string", "Preset name or ID to load."), true).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string name = a.strOr("name");
            std::string res, err;
            if (!c.host.loadPreset(name, res, err)) throw ToolError(err);
            return hostJson(res);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "list_alerts"; t.title = "List active RF, storage, and call alerts";
        t.description = "Retrieve all currently active background alert rules across signal thresholds, disk storage limits, and talkgroup calls.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.listAlertsJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "delete_alert"; t.title = "Delete an active alert rule";
        t.description = "Remove an alert rule by its alert ID.";
        t.schema = Schema().add("alert_id", prop("string", "Alert ID to delete."), true).done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string alertId = a.strOr("alert_id");
            std::string err;
            if (!c.host.deleteAlert(alertId, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("alert_id", alertId);
            o.setBool("deleted", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_call_alert"; t.title = "Set alert trigger for digital voice call activity";
        t.description = "Configure an event notification triggered when a specific Talkgroup or Radio ID begins voice transmission or joins the channel.";
        t.schema = Schema()
                       .add("talkgroup", prop("number", "Target Talkgroup (TG)."))
                       .add("src_id", prop("number", "Target Radio source ID."))
                       .add("slot", prop("number", "Optional timeslot (1 or 2)."))
                       .add("condition", prop("string", "Trigger condition: 'voice' (default, any call to the talkgroup), 'emergency', 'encrypted' or 'private'. 'new_id' is not supported: call events carry no source id."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            int tg = (int)a.numOr("talkgroup", 0);
            int src = (int)a.numOr("src_id", 0);
            int slot = (int)a.numOr("slot", 0);
            std::string cond = a.strOr("condition", "voice");
            if (cond == "voice") cond = "any";
            else if (cond == "new_id") throw ToolError("a new-id alert cannot be implemented: call events carry no source id in this build (ids are privacy tags)");
            std::string alertId, err;
            if (!c.host.setCallAlert(tg, src, slot, cond, alertId, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("alert_id", alertId);
            o.setBool("active", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "add_schedule"; t.title = "Schedule a recording or band scan job";
        t.description = "Add a scheduled task to run periodic band scans or timed RF recordings at specified times or cron expressions.";
        t.schema = Schema()
                       .add("job_type", prop("string", "Job type: 'recording' or 'scan'."), true)
                       .add("frequencies", prop("string", "JSON array of target frequencies in MHz."))
                       .add("time", prop("string", "5-field cron expression or ISO-8601 execution time."), true)
                       .add("duration_seconds", prop("number", "Duration in seconds (default 300)."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string jobType = a.strOr("job_type");
            std::string freqs = a.strOr("frequencies");
            std::string timeExpr = a.strOr("time");
            double durSec = a.numOr("duration_seconds", 300.0);
            std::string jobId, err;
            if (!c.host.addSchedule(jobType, freqs, timeExpr, durSec, jobId, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("job_id", jobId);
            o.setStr("job_type", jobType);
            o.setNum("duration_seconds", durSec);
            o.setStr("status", "scheduled");
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_audio_clip"; t.title = "Retrieve decoded speech audio clip";
        t.description = "Export decoded voice transmission audio segment for a call session as WAV format (base64 or file path). Maximum payload limit enforced.";
        t.schema = Schema()
                       .add("session_id", prop("string", "Session or call ID. Omit to fetch latest call audio."))
                       .add("duration_seconds", prop("number", "Clip duration in seconds (default 10.0, max 60.0)."))
                       .add("format", prop("string", "Audio format: 'wav' (default)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string sessId = a.strOr("session_id");
            bool recent = sessId.empty();
            double dur = a.numOr("duration_seconds", 10.0);
            if (dur > 60.0) dur = 60.0;
            std::string clipJson, err;
            if (!c.host.getAudioClip(sessId, recent, dur, clipJson, err)) throw ToolError(err);
            return hostJson(clipJson);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_session"; t.title = "Get full call session telemetry and parameters";
        t.description = "Fetch detailed communication session record including protocol bursts, timing, frequency, and radio identifiers.";
        t.schema = Schema().add("session_id", prop("string", "Target session or call ID."), true).done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string sessId = a.strOr("session_id");
            return hostJson(c.host.getSessionJson(sessId));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "export_session"; t.title = "Export call session log to JSON or CSV";
        t.description = "Export call records and bursts of a specific session to a formatted text file or string payload.";
        t.schema = Schema()
                       .add("session_id", prop("string", "Session ID to export."), true)
                       .add("format", prop("string", "Export format: 'json' (default) or 'csv'."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string sessId = a.strOr("session_id");
            std::string fmt = a.strOr("format", "json");
            std::string text, path, err;
            if (!c.host.exportSession(sessId, fmt, text, path, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("session_id", sessId);
            o.setStr("format", fmt);
            o.setStr("export_path", path);
            o.setBool("exported", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "list_carriers"; t.title = "List active multi-carrier decoder channels";
        t.description = "Enumerate all concurrently active digital voice or telemetry carriers being demodulated within the radio passband.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.listCarriersJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "add_carrier"; t.title = "Add concurrent carrier to multi-carrier decoder";
        t.description = "Spawn an additional sub-carrier demodulator within the current SDR capture bandwidth. Errors if target frequency falls outside passband.";
        t.schema = Schema()
                       .add("frequency_mhz", prop("number", "Target carrier frequency in MHz."), true)
                       .add("mode", prop("string", "Demodulation mode ID."), true)
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            double freqHz = a.numOr("frequency_mhz", 0.0) * 1e6;
            if (freqHz <= 0) throw ToolError("valid frequency_mhz is required");
            std::string mode = a.strOr("mode");
            std::string carrierId, err;
            if (!c.host.addCarrier(freqHz, mode, carrierId, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("carrier_id", carrierId);
            o.setNum("frequency_mhz", freqHz / 1e6);
            o.setStr("mode", mode);
            o.setBool("added", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_propagation"; t.title = "Compute RF path loss and SNR propagation model";
        t.description = "Calculate expected path loss, received field strength, and SNR between transmitter and receiver coordinates using ITU-R propagation formulas.";
        t.schema = Schema()
                       .add("frequency_mhz", prop("number", "RF frequency in MHz."), true)
                       .add("tx_lat", prop("number", "Transmitter latitude in degrees."), true)
                       .add("tx_lon", prop("number", "Transmitter longitude in degrees."), true)
                       .add("rx_lat", prop("number", "Receiver latitude in degrees."), true)
                       .add("rx_lon", prop("number", "Receiver longitude in degrees."), true)
                       .add("utc_hour", prop("number", "Hour of day in UTC (0-23, default 12)."))
                       .add("tx_power_watts", prop("number", "Transmitter RF power in Watts (default 25.0)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double fMhz = a.numOr("frequency_mhz", 156.8);
            double txLat = a.numOr("tx_lat", 22.998);
            double txLon = a.numOr("tx_lon", 120.215);
            double rxLat = a.numOr("rx_lat", 23.500);
            double rxLon = a.numOr("rx_lon", 120.500);
            int hour = (int)a.numOr("utc_hour", 12);
            double powerW = a.numOr("tx_power_watts", 25.0);
            return hostJson(c.host.propagationJson(fMhz * 1e6, txLat, txLon, rxLat, rxLon, hour, powerW));
        };
        add(t);
    }

    // Batch 5 MCP Tools (on 4.1.0) - 8 tools (DMR packet analysis, VDES messages, receiver)
    {
        Tool t;
        t.name = "parse_dmr_burst"; t.title = "Parse a raw DMR burst";
        t.description = "Decode one raw 264-bit DMR burst (the 66 hex characters get_dmr_bursts returns): sync pattern, slot (direct mode), colour code, data type, link control (source/destination IDs and the privacy flag) for voice headers and terminators, CSBK and data-header fields, and the three 72-bit AMBE frames of a voice burst.";
        t.schema = Schema()
                       .add("hex", prop("string", "The burst as 66 hex characters."), true)
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx&, const Json& a) {
            return parseDmrBurst(a.strOr("hex"));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_privacy"; t.title = "DMR privacy statistics";
        t.description = "Privacy-indicator statistics over the DMR call log: how many recent calls carry the privacy flag, and the most recent calls with their flag.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.dmrPrivacyJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "export_dmr_bursts"; t.title = "Export the DMR burst buffer to a file";
        t.description = "Write the raw burst buffer (the last 32 bursts) to a JSON or CSV file under the recordings folder and return its path, so bursts can be analysed offline without repeated polling.";
        t.schema = Schema()
                       .add("max_bursts", prop("number", "How many of the most recent bursts to export (default 32, the whole buffer)."))
                       .add("format", prop("string", "Export format: 'json' (default) or 'csv'."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            int maxB = (int)a.numOr("max_bursts", 32);
            std::string fmt = a.strOr("format", "json");
            std::string text, path, err;
            if (!c.host.exportDmrBursts(maxB, fmt, text, path, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("path", path);
            o.setStr("format", fmt);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_call_detail"; t.title = "Full detail of one DMR call";
        t.description = "Everything recorded about one call of the DMR call log: IDs, slot, colour code, privacy, duration, voice frames, FEC errors and the RF snapshot (SNR, CNR, CFO, level, BER). The id is a start_sec value from get_dmr_calls, or #<index> into the log.";
        t.schema = Schema()
                       .add("id", prop("string", "Call identifier: a start_sec value, or #<index> (0 = oldest)."), true)
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.dmrCallDetailJson(a.strOr("id")));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_vdes_messages"; t.title = "Decoded VDES/AIS messages";
        t.description = "The decoded messages themselves (get_vdes only returns status): recent AIS/VDES message records with type, MMSI, channel and timestamp, plus the interpreted application messages (ASM content) with their fields.";
        t.schema = Schema()
                       .add("limit", prop("number", "Maximum messages of each kind to return (default 50, at most 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.vdesMessagesJson((int)a.numOr("limit", 50)));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_asm_channels"; t.title = "ASM channel occupancy and messages";
        t.description = "Occupancy of the two VDES ASM frequencies (ASM1 161.950 MHz, ASM2 162.000 MHz) measured from the spectrum history, plus the decoded ASM application messages the receiver has stored.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.asmChannelsJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_frequency_correction"; t.title = "Frequency correction per frequency";
        t.description = "Measured carrier offset (CFO) and the local-oscillator error in PPM at the frequencies the receiver has actually measured (the active mode's current value and recent DMR call / AIS snapshots) — one global PPM does not fit every frequency.";
        t.schema = Schema()
                       .add("frequency_mhz", prop("number", "Only return entries within 1 MHz of this frequency (default: all measured frequencies)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double f = a.numOr("frequency_mhz", 0);
            return hostJson(c.host.frequencyCorrectionJson(f > 0 ? f * 1e6 : 0));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_scan_results"; t.title = "Results of the most recent frequency scan";
        t.description = "What the most recent scan_frequencies run in this app session measured (frequencies with signal strength), and when it ran.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.scanResultsJson());
        };
        add(t);
    }

    // Batch 6 MCP Tools (on 4.1.0) - 6 tools (DMR statistics & signal tracking)
    {
        Tool t;
        t.name = "get_dmr_burst_stats"; t.title = "DMR burst-type statistics";
        t.description = "What the DMR channel is carrying: burst-type counts over a window (from the raw burst buffer) with percentages, plus the session's cumulative sync-pattern and data-type counters.";
        t.schema = Schema()
                       .add("window_seconds", prop("number", "Window for the buffered burst counts (default 300)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.dmrBurstStatsJson(a.numOr("window_seconds", 300)));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_tg_stats"; t.title = "Per-talkgroup DMR statistics";
        t.description = "Per-talkgroup statistics from the call log: call count, total voice time, first/last seen, and the most active talkgroup.";
        t.schema = Schema()
                       .add("window_seconds", prop("number", "Only count calls ending within this window (default 3600)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.dmrTgStatsJson(a.numOr("window_seconds", 3600)));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_signal_history"; t.title = "Signal level and SNR history";
        t.description = "Time series of signal level (from the spectrum history at the tuned frequency) and SNR points (the decoders' per-message/per-call snapshots), for tracking fading, ducting and interference.";
        t.schema = Schema()
                       .add("window_seconds", prop("number", "Window to cover (default 600)."))
                       .add("max_points", prop("number", "Maximum points per series (default 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.signalHistoryJson(a.numOr("window_seconds", 600), (int)a.numOr("max_points", 200)));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_cfo_history"; t.title = "Carrier offset history and drift";
        t.description = "Time series of measured carrier frequency offset (CFO) from the decoders' per-message (AIS) or per-call (DMR) snapshots, with the mean and the drift rate — for deciding whether the PPM correction needs updating.";
        t.schema = Schema()
                       .add("window_seconds", prop("number", "Window to cover (default 600)."))
                       .add("max_points", prop("number", "Maximum points (default 200)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.cfoHistoryJson(a.numOr("window_seconds", 600), (int)a.numOr("max_points", 200)));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "export_dmr_log"; t.title = "Export the DMR call/message log to a file";
        t.description = "Write the DMR call log and data messages to a JSON or CSV file under the recordings folder and return its path, for offline analysis.";
        t.schema = Schema()
                       .add("format", prop("string", "Export format: 'json' (default) or 'csv' (calls only)."))
                       .add("window_seconds", prop("number", "Only export entries ending within this window (default: everything in the log)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string fmt = a.strOr("format", "json");
            std::string text, path, err;
            if (!c.host.exportDmrLog(fmt, a.numOr("window_seconds", 0), text, path, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("path", path);
            o.setStr("format", fmt);
            o.set("counts", hostJson(text));
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_slot_activity"; t.title = "DMR per-slot activity timeline";
        t.description = "For each DMR timeslot, the active intervals (start, end, talkgroup, source) from the call log and the total busy time.";
        t.schema = Schema()
                       .add("window_seconds", prop("number", "Only include intervals ending within this window (default 3600)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.dmrSlotActivityJson(a.numOr("window_seconds", 3600)));
        };
        add(t);
    }

    // Batch 7 MCP Tools (on 4.1.0) - 6 tools (satellite & automation)
    {
        Tool t;
        t.name = "get_satellite_pass"; t.title = "Next satellite passes";
        t.description = "Next passes over the receiver's location from the cached TLE elements (the Passes panel's SGP4 predictor): rise/set times, max elevation, azimuths and duration. Without a name, the weather satellites (NOAA, METEOR) are listed.";
        t.schema = Schema()
                       .add("satellite", prop("string", "Satellite name to match, e.g. 'NOAA 19' or 'METEOR-M2' (default: all weather satellites)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.satellitePassJson(a.strOr("satellite")));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_auto_record"; t.title = "Set automatic recording on calls or signals";
        t.description = "Create an auto-record automation rule: start audio recording when a DMR call starts (trigger 'call', optionally for one talkgroup) or when the sweep scanner finds a new signal (trigger 'signal'). Disabling is done in the app (View > Automations).";
        t.schema = Schema()
                       .add("enabled", prop("boolean", "True to create the rule."), true)
                       .add("trigger", prop("string", "'call' or 'signal'."), true)
                       .add("talkgroup", prop("number", "Only record calls to this talkgroup (trigger 'call' only)."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string res, err;
            if (!c.host.setAutoRecord(a.boolOr("enabled", false), a.strOr("trigger"), (int)a.numOr("talkgroup", 0), res, err)) throw ToolError(err);
            return hostJson(res);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_system_status"; t.title = "System and receiver health";
        t.description = "Host health: CPU load, memory used/free, disk free, app uptime, and the receiver's backlog and dropped samples. (CPU temperature is not exposed by macOS through a public API.)";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.systemStatusJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_receiver_uptime"; t.title = "Receiver and app uptime";
        t.description = "How long this app process (and its receiver) has been running. Past restarts are not recorded by the app, so no restart history is invented.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.receiverUptimeJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_receiver_schedule"; t.title = "Schedule receiver start/stop";
        t.description = "Add a scheduled receiver start or stop entry (optionally with a frequency and mode). The running app's Scheduler holds these entries.";
        t.schema = Schema()
                       .add("action", prop("string", "'start' or 'stop'."), true)
                       .add("time", prop("string", "Local time of day, HH:MM."), true)
                       .add("days", prop("string", "Days of week, e.g. 'Mon-Fri' (default: every day)."))
                       .add("frequency_mhz", prop("number", "Frequency to tune on a start entry."))
                       .add("mode", prop("string", "Mode for a start entry."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string res, err;
            double f = a.numOr("frequency_mhz", 0);
            if (!c.host.setReceiverSchedule(a.strOr("action"), a.strOr("time"), a.strOr("days"), f > 0 ? f * 1e6 : 0, a.strOr("mode"), res, err)) throw ToolError(err);
            return hostJson(res);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_noise_floor"; t.title = "Measured noise floor";
        t.description = "The measured noise floor in dBFS at a frequency (default: the current one) and the method used: the receiver's tracked floor, or the median of the spectrum bins around the frequency.";
        t.schema = Schema()
                       .add("frequency_mhz", prop("number", "Frequency to measure (default: the current frequency)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double f = a.numOr("frequency_mhz", 0);
            return hostJson(c.host.noiseFloorJson(f > 0 ? f * 1e6 : 0));
        };
        add(t);
    }

    {
        Tool t;
        t.name = "tx_status"; t.title = "Transmitter status";
        t.description = "The transmitter's state. (Exists only because the user enabled AI transmit control.)";
        t.schema = Schema().done();
        t.readOnly = true; t.needsTx = true;
        t.fn = [](ToolCtx& c, const Json&) {
            const std::string j = c.host.txStatusJson();
            if (j.empty()) throw ToolError("this program has no transmitter");
            return hostJson(j);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "tx_start"; t.title = "Start transmitting";
        t.description = "Start a transmission (the user enabled AI transmit control). The user is responsible for licence and hardware; the answer carries warnings. Parameters as the remote API's /tx/start: mode, mhz, gain_db, seconds, test (dry run), text, callsign, grid ...";
        t.schema = Schema()
                       .add("mode", prop("string", "Transmit mode id."), true)
                       .add("mhz", prop("number", "Frequency in MHz."), true)
                       .add("gain_db", prop("number", "TX gain."))
                       .add("seconds", prop("number", "Duration."))
                       .add("test", prop("boolean", "Dry run: check and warn, do not transmit."))
                       .add("text", prop("string", "Message text where the mode has one."))
                       .add("callsign", prop("string", "Callsign where the mode has one."))
                       .add("grid", prop("string", "Locator where the mode has one."))
                       .done();
        t.destructive = true; t.needsTx = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            std::map<std::string, JsonVal> body;
            for (const auto& kv : a.obj) {
                JsonVal v;
                if (kv.second.isNum()) { v.kind = JsonVal::Num; v.num = kv.second.num; }
                else if (kv.second.isStr()) { v.kind = JsonVal::Str; v.str = kv.second.str; }
                else if (kv.second.isBool()) { v.kind = JsonVal::Bool; v.b = kv.second.b; }
                else continue;
                body[kv.first] = v;
            }
            std::string out, err;
            if (!c.host.txStart(body, out, err)) throw ToolError("transmit: " + err);
            return hostJson(out);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "rds_set"; t.title = "Change the FM RDS data live";
        t.description = "Change the RDS data of the FM transmitter while it transmits (takes effect at the next group, no restart), or read it when no field is given. (Exists only because the user enabled AI transmit control.)";
        t.schema = Schema()
                       .add("ps", prop("string", "Station name, 8 characters."))
                       .add("rt", prop("string", "Radio text, up to 64 characters."))
                       .add("pi", prop("string", "PI code, 4 hex digits."))
                       .add("pty", prop("number", "Programme type 0 to 31."))
                       .add("tp", prop("boolean", "Traffic programme flag."))
                       .add("ta", prop("boolean", "Traffic announcement flag."))
                       .add("music", prop("boolean", "Music (true) or speech (false)."))
                       .add("ct", prop("boolean", "Send the clock time."))
                       .done();
        t.needsTx = true; t.idempotent = true;
        t.fn = [](ToolCtx&, const Json& a) {
            std::string err;
            for (const auto& kv : a.obj) {
                std::string v;
                if (kv.second.isStr()) v = kv.second.str;
                else if (kv.second.isBool()) v = kv.second.b ? "1" : "0";
                else if (kv.second.isNum()) v = std::to_string((long long)kv.second.num);
                else continue;
                if (!RdsLive::global().apply(kv.first, v, err)) throw ToolError(kv.first + ": " + err);
            }
            return hostJson(RdsLive::global().json());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "tx_stop"; t.title = "Stop transmitting";
        t.description = "Stop any transmission and return the transmitter to idle.";
        t.schema = Schema().done();
        t.idempotent = true; t.needsTx = true;
        t.fn = [](ToolCtx& c, const Json&) {
            std::string out, err;
            if (!c.host.txStop(out, err)) throw ToolError("transmit: " + err);
            return hostJson(out);
        };
        add(t);
    }
    // Batch 8 MCP Tools (on 4.1.0) - 9 tools (DMR packet capture and dissection)
    {
        Tool t;
        t.name = "get_dmr_bursts_delta"; t.title = "DMR bursts since a cursor";
        t.description = "Incremental feed of raw DMR bursts: pass the next_cursor of the previous answer (or omit it for everything in the ring) and get only the bursts that arrived since, oldest first, plus the new cursor. The ring holds only the last 32 bursts, so a slow poller can miss bursts; cursor_expired says when that happened. For long captures use capture_dmr_session. DMR mode only.";
        t.schema = Schema()
                       .add("cursor", prop("string", "Cursor from a previous answer ('<sec>:<n>'); omit for all bursts currently in the ring."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            double sec = -1;
            int n = 0;
            const std::string cur = a.strOr("cursor");
            if (!cur.empty()) {
                const size_t colon = cur.find(':');
                if (colon == std::string::npos) throw ToolError("cursor must look like '<sec>:<n>' (copy next_cursor from the previous answer)");
                try {
                    sec = std::stod(cur.substr(0, colon));
                    n = std::stoi(cur.substr(colon + 1));
                } catch (...) { throw ToolError("cursor must look like '<sec>:<n>' (copy next_cursor from the previous answer)"); }
            }
            return hostJson(c.host.dmrBurstsDeltaJson(sec, n));
        };
        add(t);
    }
    {
        Tool t;
        t.name = "export_dmr_bursts_full"; t.title = "Export DMR bursts with their decodes";
        t.description = "Export the raw DMR burst ring to a file in the app's recordings/exports folder, each burst enriched with its decode (sync, colour code, data type, link control / CSBK / PI header fields) and, when the burst falls inside a logged call, that call's identity and its end-of-call RF snapshot. Per-burst RF measurements are not recorded, so the snapshot is the containing call's. JSON or CSV (CSV carries the raw record only). DMR mode only.";
        t.schema = Schema()
                       .add("max_bursts", prop("integer", "How many of the newest bursts to export (default all in the ring, at most 32)."))
                       .add("format", prop("string", "Export format: 'json' (default) or 'csv'."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            int maxB = (int)a.numOr("max_bursts", 0);
            std::string fmt = a.strOr("format", "json");
            std::string text, path, err;
            if (!c.host.exportDmrBurstsFull(maxB, fmt, text, path, err)) throw ToolError(err);
            Json o = Json::object();
            o.setStr("format", fmt);
            o.setStr("export_path", path);
            o.setBool("exported", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "analyze_dmr_privacy"; t.title = "Analyse DMR privacy in depth";
        t.description = "Per-call and per-header privacy analysis (DMR mode only): every privacy-flagged call in the log (slot, colour code, IDs), and every PI header burst in the ring decoded to its algorithm ID, key ID and 32-bit message indicator, with message-indicator reuse flagged (the same algorithm/key/MI twice means the RC4 keystream repeats). Deeper than get_dmr_privacy's aggregate counts. Coverage is the call log (100 calls) and the burst ring (32 bursts). Identifies encryption and its parameters; does not decrypt.";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.dmrPrivacyAnalysisJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "decode_dmr_superframe"; t.title = "Decode a DMR voice superframe";
        t.description = "Dissect a DMR voice superframe from its raw bursts: give the bursts' 66-character hex strings (from get_dmr_bursts, a capture, or an export) separated by spaces or newlines, or as a JSON array. Each burst is decoded like parse_dmr_burst, the embedded link control is reassembled from the EMB fragments (LCSS order 1, 3, 3, 2), and a PI header among the bursts yields its algorithm ID, key ID and message indicator. Pure function of the hex; works in any mode.";
        t.schema = Schema()
                       .add("hexes", prop("string", "The bursts' hex strings, separated by whitespace or commas, or a JSON array of strings."), true)
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx&, const Json& a) {
            const std::string in = a.strOr("hexes");
            std::vector<std::string> hexes;
            std::string run;
            auto flush = [&] {
                if (run.size() == 66) hexes.push_back(run);
                run.clear();
            };
            for (char ch : in) {
                if ((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f') || (ch >= 'A' && ch <= 'F')) run += ch;
                else flush();
            }
            flush();
            if (hexes.empty()) throw ToolError("no 66-character burst hex found in 'hexes'");
            if (hexes.size() > 12) throw ToolError("a superframe is six bursts (at most 12 accepted, e.g. with its LC and PI headers)");
            return decodeDmrSuperframe(hexes);
        };
        add(t);
    }
    {
        Tool t;
        t.name = "capture_dmr_session"; t.title = "Capture DMR bursts over time";
        t.description = "Long DMR burst captures beyond the 32-burst ring. action=start begins a session (harvested from the ring on every app tick) with optional filters; action=status reports it; action=stop ends it; action=export writes the captured bursts (sec/type/hex) to recordings/exports as JSON or CSV. Filters are decided per burst: colour_code and privacy_only from the burst itself; slot matches only direct-mode bursts (their sync names the slot) because a repeater burst's slot is not in the retained record -- and neither is any identity, so talkgroup/source filters cannot be applied per burst. Caps: 3600 s, 20000 bursts.";
        t.schema = Schema()
                       .add("action", prop("string", "What to do: 'start', 'status', 'stop' or 'export'."), true)
                       .add("max_seconds", prop("number", "Start: stop after this many seconds (default 600, at most 3600)."))
                       .add("max_bursts", prop("integer", "Start: stop after this many bursts (default 5000, at most 20000)."))
                       .add("colour_code", prop("integer", "Start: keep only bursts of this colour code (-1 or omit for any)."))
                       .add("slot", prop("integer", "Start: keep only direct-mode bursts of this slot (1 or 2); omit for any."))
                       .add("privacy_only", prop("boolean", "Start: keep only bursts that carry privacy (embedded privacy indicator, a PI header, or a privacy-flagged link control)."))
                       .add("burst_class", prop("string", "Start: keep only bursts whose type contains this text (e.g. 'Voice', 'CSBK')."))
                       .add("format", prop("string", "Export: 'json' (default) or 'csv'."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            const std::string action = a.strOr("action");
            std::string res, err;
            if (action == "start") {
                if (!c.host.startDmrCapture(a.numOr("max_seconds", 600), (int)a.numOr("max_bursts", 5000), (int)a.numOr("colour_code", -1),
                                            (int)a.numOr("slot", 0), a.boolOr("privacy_only", false), a.strOr("burst_class"), res, err))
                    throw ToolError(err);
                return hostJson(res);
            }
            if (action == "stop") {
                if (!c.host.stopDmrCapture(res, err)) throw ToolError(err);
                return hostJson(res);
            }
            if (action == "status") return hostJson(c.host.dmrCaptureStatusJson());
            if (action == "export") {
                std::string text, path;
                if (!c.host.exportDmrCapture(a.strOr("format", "json"), text, path, err)) throw ToolError(err);
                Json o = Json::object();
                o.setStr("export_path", path);
                o.setBool("exported", true);
                return o;
            }
            throw ToolError("action must be 'start', 'status', 'stop' or 'export'");
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_embedded_lc"; t.title = "Reassembled embedded DMR link control";
        t.description = "The embedded link controls reassembled from the voice bursts in the ring (DMR mode only): each completed four-fragment assembly decoded to its full link control (FLCO, source/destination IDs, privacy flag, FEC corrections), plus the newest talker alias the receiver itself assembled. Assemblies that fail their checksum are counted, not shown. For one call's bursts supplied directly, decode_dmr_superframe is exact; the ring mixes slots, so treat these as candidates (see the note in the answer).";
        t.schema = Schema().done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json&) {
            return hostJson(c.host.dmrEmbeddedLcJson());
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_burst_detail"; t.title = "Full decode detail of one DMR burst";
        t.description = "Everything measurable about one burst of the ring (DMR mode only): its parse_dmr_burst decode plus the per-burst error evidence the aggregate tools hide -- sync bit errors, slot-type Golay errors corrected, EMB errors corrected, and for data bursts the BPTC(196,96) corrected-bit count or failure -- alongside the channel's cumulative FEC counters for scale. Address the burst by its sec value from get_dmr_bursts, or '#<n>' for the n-th oldest in the ring.";
        t.schema = Schema()
                       .add("burst", prop("string", "The burst's sec value (e.g. '1234.56') or '#<n>' (0 = oldest in the ring)."), true)
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            using namespace dect2::dmr;
            const Json tel = modeFields(c, "DMR", {"cc", "callLog"});
            if (!tel.has("recentBursts")) throw ToolError("this build keeps no raw-burst buffer");
            const Json* bursts = tel.get("recentBursts");
            if (!bursts || !bursts->isArr() || bursts->arr.empty()) throw ToolError("the burst ring is empty");
            const std::string want = a.strOr("burst");
            const Json* hit = nullptr;
            if (!want.empty() && want[0] == '#') {
                int idx = -1;
                try { idx = std::stoi(want.substr(1)); } catch (...) { throw ToolError("burst index must look like '#3'"); }
                if (idx < 0 || idx >= (int)bursts->arr.size()) throw ToolError("burst index out of range for the ring");
                hit = &bursts->arr[(size_t)idx];
            } else {
                double v = 0;
                try { v = std::stod(want); } catch (...) { throw ToolError("burst must be a sec value or '#<n>'"); }
                double best = 1e18;
                for (const Json& b : bursts->arr) {
                    const double d = std::fabs(b.numOr("sec", 0) - v);
                    if (d < best) { best = d; hit = &b; }
                }
                if (!hit || best > 0.05) throw ToolError("no burst in the ring at that second (it may have been overwritten)");
            }
            const std::string hex = hit->strOr("hex");
            Json o = parseDmrBurst(hex);
            o.setNum("sec", hit->numOr("sec", 0));
            o.setStr("type", hit->strOr("type"));
            // per-burst error evidence, recomputed from the raw bits
            Bits bits(264);
            bool okHex = hex.size() == 66;
            if (okHex) {
                for (int i = 0; i < 264; i++) {
                    const char ch = hex[(size_t)i / 4];
                    int n = -1;
                    if (ch >= '0' && ch <= '9') n = ch - '0';
                    else if (ch >= 'a' && ch <= 'f') n = ch - 'a' + 10;
                    else if (ch >= 'A' && ch <= 'F') n = ch - 'A' + 10;
                    if (n < 0) { okHex = false; break; }
                    bits[(size_t)i] = (uint8_t)((n >> (3 - (i % 4))) & 1);
                }
            }
            if (okHex) {
                Json fec = Json::object();
                const SlotTypeInfo st = burstSlotType(bits);
                if (st.ok) fec.setNum("slot_type_errors_corrected", st.errors);
                const EmbInfo emb = burstEmb(bits);
                if (emb.ok) fec.setNum("emb_errors_corrected", emb.errors);
                if (st.ok && st.dt != kDtVoiceLcHeader && st.dt != kDtTerminatorLc) {
                    Bits payload;
                    burstDataPayload(bits, payload);
                    if ((int)payload.size() == 196) {
                        Bits info96;
                        const int cor = bptc196Decode(payload, info96);
                        fec.setNum("bptc_bits_corrected", cor);
                        fec.setBool("bptc_decode_ok", cor >= 0);
                    }
                }
                o.set("fec", fec);
            }
            Json ch = Json::object();
            ch.setNum("bptc_ok", tel.numOr("bptcOk", 0));
            ch.setNum("bptc_fixed", tel.numOr("bptcFixed", 0));
            ch.setNum("bptc_fail", tel.numOr("bptcFail", 0));
            ch.setNum("golay_fixed", tel.numOr("golayFixed", 0));
            ch.setNum("golay_fail", tel.numOr("golayFail", 0));
            ch.setNum("rs_ok", tel.numOr("rsOk", 0));
            ch.setNum("rs_fixed", tel.numOr("rsFixed", 0));
            ch.setNum("rs_fail", tel.numOr("rsFail", 0));
            ch.setNum("crc_ok", tel.numOr("crcOk", 0));
            ch.setNum("crc_bad", tel.numOr("crcBad", 0));
            ch.setNum("emb_ok", tel.numOr("embOk", 0));
            ch.setNum("emb_fail", tel.numOr("embFail", 0));
            ch.setNum("emb_lc_ok", tel.numOr("embLcOk", 0));
            ch.setNum("emb_lc_fail", tel.numOr("embLcFail", 0));
            ch.setNum("ber", tel.numOr("ber", 0));
            o.set("channel_fec_counters", ch);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "set_dmr_watch"; t.title = "Watch for DMR calls matching a pattern";
        t.description = "Create an automation rule that fires when a DMR call ends matching the given pattern: talkgroup and/or slot (matched on the call's key), encrypted calls only, emergency calls only, and/or a minimum duration. action: 'notify' (notification + log, default), 'log' (log only) or 'record' (record the audio). The rule appears in list_alerts and can be removed in View > Automations. Source-ID watches are not possible: call events carry no source id in this build.";
        t.schema = Schema()
                       .add("talkgroup", prop("number", "Only calls to this talkgroup."))
                       .add("slot", prop("number", "Only calls on this timeslot (1 or 2)."))
                       .add("encrypted_only", prop("boolean", "Only encrypted calls."))
                       .add("emergency_only", prop("boolean", "Only emergency calls."))
                       .add("min_duration_s", prop("number", "Only calls at least this long, in seconds."))
                       .add("action", prop("string", "What the rule does: 'notify' (default), 'log' or 'record'."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            std::string watchId, err;
            if (!c.host.setDmrWatch((int)a.numOr("talkgroup", 0), (int)a.numOr("slot", 0), a.boolOr("encrypted_only", false),
                                    a.boolOr("emergency_only", false), a.numOr("min_duration_s", 0), a.strOr("action", "notify"), watchId, err))
                throw ToolError(err);
            Json o = Json::object();
            o.setStr("watch_id", watchId);
            o.setBool("active", true);
            return o;
        };
        add(t);
    }
    {
        Tool t;
        t.name = "get_dmr_channel_timeline"; t.title = "DMR channel activity timeline";
        t.description = "The DMR channel's recent activity as a timeline (DMR mode only): per time bucket and slot, the busy seconds, the calls started, the talkgroups seen, and same-slot call overlaps (collisions -- possible in direct mode). Built from the call log (last 100 calls), so the window cannot reach further back than the oldest retained call.";
        t.schema = Schema()
                       .add("bucket_seconds", prop("number", "Bucket width in seconds (default 10)."))
                       .add("window_minutes", prop("number", "How far back to build the timeline, in minutes (default 10)."))
                       .done();
        t.readOnly = true; t.idempotent = true;
        t.fn = [](ToolCtx& c, const Json& a) {
            return hostJson(c.host.dmrTimelineJson(a.numOr("bucket_seconds", 10), a.numOr("window_minutes", 10)));
        };
        add(t);
    }

    {
        Tool t;
        t.name = "capture_iq"; t.title = "Voice-triggered IQ capture";
        t.description = "Capture the radio's raw IQ to .cf32 files (complex float32 I/Q, with a .json sidecar of frequency, sample rate, pre-roll and gaps) in the app's recordings/iq_captures folder. action=arm starts watching: with trigger='voice' (default, DMR mode) a pre-roll ring fed by the engine's IQ tap is kept continuously, and when a voice call starts the ring -- the samples from before the decoder knew about the call -- is flushed to the file and recording continues until the call ends plus post_roll_seconds, so the file holds the complete transmission from its first sample with no clipped start. trigger='manual' records continuously while armed. action=status reports the ring, the tap and the files written; action=disarm stops (finishing any open file). Arming takes over the engine's IQ tap (shared with the self-calibration and reception-doctor captures; a displaced tap shows as tap_stalled). The IQ is the radio's wideband stream at its sample rate: at high rates the 384 MB ring holds less pre-roll than configured -- status reports the true pre_roll_available_s.";
        t.schema = Schema()
                       .add("action", prop("string", "What to do: 'arm', 'status' or 'disarm'."), true)
                       .add("trigger", prop("string", "Arm: 'voice' (default; fire on a DMR voice call) or 'manual' (record while armed)."))
                       .add("pre_roll_seconds", prop("number", "Arm: seconds of IQ kept before the trigger (default 2, at most 10; byte-capped, see status)."))
                       .add("post_roll_seconds", prop("number", "Arm: seconds kept after the call ends (default 1, at most 10)."))
                       .add("max_seconds", prop("number", "Arm: per-file duration cap in seconds (default 120, at most 600)."))
                       .add("max_mb", prop("number", "Arm: per-file size cap in MB (default 512, at most 4096)."))
                       .done();
        t.fn = [](ToolCtx& c, const Json& a) {
            const std::string action = a.strOr("action");
            std::string res, err;
            if (action == "arm") {
                if (!c.host.armIqCapture(a.strOr("trigger", "voice"), a.numOr("pre_roll_seconds", 2), a.numOr("post_roll_seconds", 1),
                                         a.numOr("max_seconds", 120), a.numOr("max_mb", 512), res, err))
                    throw ToolError(err);
                return hostJson(res);
            }
            if (action == "disarm") {
                if (!c.host.disarmIqCapture(res, err)) throw ToolError(err);
                return hostJson(res);
            }
            if (action == "status") return hostJson(c.host.iqCaptureStatusJson());
            throw ToolError("action must be 'arm', 'status' or 'disarm'");
        };
        add(t);
    }

    return T;
}

} // namespace

const std::vector<Tool>& allTools() {
    static const std::vector<Tool> t = makeTools();
    return t;
}

Json hostJson(const std::string& text) {
    Json j;
    std::string err;
    if (text.empty() || !parseJson(text, j, err)) return Json();
    return j;
}

Json modesTable(ToolCtx& c) {
    Json arr = Json::array();
    for (const ModeRow& r : modeRows(c)) arr.push(modeRowJson(r));
    return arr;
}

Json resourceModeInfo(ToolCtx& c, const std::string& q, bool& found) {
    const std::vector<ModeRow> rows = modeRows(c);
    const ModeRow* r = findRow(rows, q);
    found = r != nullptr;
    return r ? modeRowJson(*r) : Json();
}

Json bandPlanFor(double hz) {
    Json arr = Json::array();
    for (const bandplan::Plan& p : bandplan::builtinPlans()) {
        for (const bandplan::Band& b : p.bands) {
            if (!b.contains(hz)) continue;
            Json j = Json::object();
            j.setStr("plan", p.name);
            if (!p.region.empty()) j.setStr("region", p.region);
            j.setStr("band", b.name);
            j.setStr("service", b.service);
            j.setNum("start_mhz", b.startHz / 1e6);
            j.setNum("end_mhz", b.endHz / 1e6);
            if (b.stepHz > 0) j.setNum("channel_step_khz", b.stepHz / 1e3);
            if (b.bandwidthHz > 0) j.setNum("channel_width_khz", b.bandwidthHz / 1e3);
            bandplan::Channel ch;
            if (b.channelAt(hz, ch)) { j.setStr("nearest_channel", ch.label.empty() ? std::to_string(ch.number) : ch.label); j.setNum("channel_centre_mhz", ch.centreHz / 1e6); }
            if (!b.modes.empty()) { Json m = Json::array(); for (const std::string& s : b.modes) m.push(Json::string(s)); j.set("suggested_modes", m); }
            if (!b.note.empty()) j.setStr("note", b.note.size() > 200 ? b.note.substr(0, 200) + "..." : b.note);
            arr.push(j);
            if (arr.arr.size() >= 12) return arr;
        }
    }
    return arr;
}

std::string guideText() {
    return
        "OnAir MCP guide for AI assistants\n"
        "\n"
        "OnAir is a software-defined-radio receiver with several hundred decoder modes. You drive it with tools.\n"
        "\n"
        "Typical flow for 'find X around F MHz and decode it':\n"
        "1. get_status / list_radios: is a radio there and running? (A radio index 'Test signal' is a built-in synthetic signal, not real RF.)\n"
        "2. Optional: set_radio with a wide sample_rate_msps so one look covers more spectrum.\n"
        "3. auto_decode {frequency_mhz: F, mode: 'X'} does scan + identify + set mode + tune + wait for lock in one call. Or do the steps yourself:\n"
        "   scan_band -> identify_signal -> set_mode (id from list_modes) -> tune -> get_decoder_state / get_messages.\n"
        "4. If it does not lock: get_receiver_health gives plain-language hints (gain, clipping, wrong frequency, sample rate).\n"
        "\n"
        "Notes:\n"
        "- Every tool call is shown to the user in OnAir's AI activity log.\n"
        "- Frequencies are in MHz. HF (3-30 MHz) needs a radio that covers it (HackRF, RSP, RX-888 ... not a plain RTL-SDR without an upconverter).\n"
        "- Digital voice modes need a codec the user installs themselves (get_codec_status). Encrypted traffic is never decoded.\n"
        "- There are no transmit tools unless the user switched on 'Allow transmit' for the assistant.\n"
        "- The signal identifier gives a confidence; 'ambiguous' or 'unknown' means say so rather than guess.\n";
}

} // namespace mcp
} // namespace dect2
