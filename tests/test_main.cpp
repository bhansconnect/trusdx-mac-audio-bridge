// Unit tests for the hardware-independent parts. Run: ctest --test-dir build

#include "Ports.hpp"
#include "Protocol.hpp"
#include "Resampler.hpp"
#include "TimelineRing.hpp"
#include "TxPacer.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace trusdx;

static int gFailures = 0;

#define CHECK(cond)                                                             \
    do {                                                                        \
        if (!(cond)) {                                                          \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            ++gFailures;                                                        \
        }                                                                       \
    } while (0)

static void TestParserSplitsAudioAndFrames()
{
    // Byte stream as captured from the radio, fed in every possible split.
    static const char kWire[] = "garbage\x85UA2;US\x85\x87\x55\x53;FA00014074000;US\x80\x81";
    const std::string wire(kWire, sizeof kWire - 1);
    for (size_t cut = 0; cut <= wire.size(); ++cut) {
        RadioStreamParser parser;
        std::vector<uint8_t> audio;
        std::vector<std::string> frames;
        auto onAudio = [&](const uint8_t* p, size_t n) { audio.insert(audio.end(), p, p + n); };
        auto onFrame = [&](const std::string& f) { frames.push_back(f); };
        const auto* bytes = reinterpret_cast<const uint8_t*>(wire.data());
        parser.Feed(bytes, cut, onAudio, onFrame);
        parser.Feed(bytes + cut, wire.size() - cut, onAudio, onFrame);

        const std::vector<uint8_t> expectAudio = {0x85, 0x87, 0x55, 0x53, 0x80, 0x81};
        CHECK(audio == expectAudio);
        CHECK(frames.size() == 2);
        if (frames.size() == 2) {
            CHECK(!IsPlausibleCatFrame(frames[0])); // "garbage\x85UA2;" -> rejected
            CHECK(frames[1] == "FA00014074000;");
            CHECK(IsPlausibleCatFrame(frames[1]));
        }
    }
}

static void TestClientClassification()
{
    CHECK(ClassifyClientCommand("TX;") == ClientAction::PttOn);
    CHECK(ClassifyClientCommand("TX0;") == ClientAction::PttOn);
    CHECK(ClassifyClientCommand("TX1;") == ClientAction::PttOn);
    CHECK(ClassifyClientCommand("RX;") == ClientAction::PttOff);
    CHECK(ClassifyClientCommand("TX2;") == ClientAction::PttOn);
    CHECK(ClassifyClientCommand("UA1;") == ClientAction::Forward);
    CHECK(ClassifyClientCommand("FA00007074000;") == ClientAction::Forward);
    CHECK(ClassifyClientCommand("ID;") == ClientAction::LocalId);
    CHECK(ClassifyClientCommand("US;") == ClientAction::Forward);
    CHECK(ClassifyClientCommand("RM;") == ClientAction::Forward);

    CatSplitter splitter;
    std::vector<std::string> cmds;
    splitter.Feed("FA;I", 4, [&](const std::string& c) { cmds.push_back(c); });
    splitter.Feed("F;\r\n;", 5, [&](const std::string& c) { cmds.push_back(c); });
    CHECK((cmds == std::vector<std::string>{"FA;", "IF;"}));
}

static void TestSampleConversion()
{
    for (int v = 0; v < 256; ++v) {
        const uint8_t back = FloatToU8(U8ToFloat(uint8_t(v)));
        CHECK(back != ';');
        CHECK(std::abs(int(back) - v) <= 1 || (v == ';' && back == ':'));
    }
    CHECK(FloatToU8(2.0f) == 255);
    CHECK(FloatToU8(-2.0f) == 0);
    for (int pcm = -32768; pcm <= 32767; ++pcm) {
        int expected = int(std::floor(pcm / 256.0)) + 128;
        if (expected == ';') expected = ':';
        CHECK(FloatToU8(pcm / 32768.0f) == expected);
    }
}

// Frequency (Hz) and RMS of a signal, via zero crossings.
static void Measure(const std::vector<float>& x, double rate, double* freq, double* rms)
{
    const size_t skip = x.size() / 10; // ignore filter start-up
    int crossings = 0;
    double sum = 0;
    for (size_t i = skip + 1; i < x.size(); ++i) {
        if ((x[i - 1] < 0) != (x[i] < 0)) {
            ++crossings;
        }
        sum += double(x[i]) * x[i];
    }
    const double seconds = double(x.size() - skip - 1) / rate;
    *freq = crossings / 2.0 / seconds;
    *rms = std::sqrt(sum / double(x.size() - skip - 1));
}

static std::vector<float> RunResampler(double inRate, double outRate, double toneHz, size_t inCount)
{
    Resampler rs(inRate / outRate);
    std::vector<float> out;
    for (size_t i = 0; i < inCount; ++i) {
        rs.Push(float(0.5 * std::sin(2 * M_PI * toneHz * double(i) / inRate)));
        float y;
        while (rs.Pop(&y)) {
            out.push_back(y);
        }
    }
    return out;
}

static void TestResamplerRx()
{
    const double in = 7812.5, outRate = 48000;
    const auto y = RunResampler(in, outRate, 1000, 78125); // 10 s
    CHECK(std::fabs(double(y.size()) - 480000) < 200);
    double f, rms;
    Measure(y, outRate, &f, &rms);
    CHECK(std::fabs(f - 1000) < 1);
    CHECK(std::fabs(rms - 0.5 / std::sqrt(2)) < 0.01);
}

static void TestResamplerTx()
{
    const double in = 48000, outRate = 11520;
    double f, rms;

    const auto pass = RunResampler(in, outRate, 1500, 480000);
    CHECK(std::fabs(double(pass.size()) - 115200) < 200);
    Measure(pass, outRate, &f, &rms);
    CHECK(std::fabs(f - 1500) < 1);
    CHECK(std::fabs(rms - 0.5 / std::sqrt(2)) < 0.01);

    // 8 kHz would alias to 3.52 kHz; it must be filtered out first.
    const auto stop = RunResampler(in, outRate, 8000, 480000);
    Measure(stop, outRate, &f, &rms);
    CHECK(rms < 0.5 / std::sqrt(2) * 0.01); // > 40 dB down

    // 2-stop-bit link rate: still exactly 1500 Hz and full 10 s of audio.
    const double linkRate = kRadioTxRate;
    CHECK(std::fabs(linkRate - 115200.0 / 11.0) < 1e-9);
    const auto link = RunResampler(in, linkRate, 1500, 480000);
    CHECK(std::fabs(double(link.size()) - linkRate * 10.0) < 200);
    Measure(link, linkRate, &f, &rms);
    CHECK(std::fabs(f - 1500) < 1);
    CHECK(std::fabs(rms - 0.5 / std::sqrt(2)) < 0.01);
}

static void TestNgProfileConstantsAndFraming()
{
    CHECK(std::fabs(kRadioTxRate - 115200.0 / 11.0) < 1e-9);
    CHECK(std::fabs(kNgRadioTxRate - 4808.0) < 1e-9);
    CHECK(std::fabs(kNgHardwareSlotRate - 4807.692307692307) < 1e-6);
    CHECK(std::fabs(double(kNgTxPreambleBytes) / kNgRadioTxRate - 0.14975) < 0.002);
    CHECK(std::fabs(double(kNgTxTailBytes) / kNgRadioTxRate - 0.0599) < 0.002);
    CHECK(kNgTxMaxWriteBytes <= 96);
    CHECK(kNgTxBlockBytes <= kNgTxMaxWriteBytes);

    termios t;
    ConfigureSerialTermios(&t, SerialFraming::EightN2);
    CHECK((t.c_cflag & CSTOPB) != 0);
    CHECK((t.c_cflag & CSIZE) == CS8);
    CHECK((t.c_cflag & PARENB) == 0);
    CHECK((t.c_cflag & CRTSCTS) == 0);
    CHECK((t.c_cflag & (CLOCAL | CREAD)) == (CLOCAL | CREAD));
    CHECK(cfgetispeed(&t) == B115200);

    ConfigureSerialTermios(&t, SerialFraming::EightN1);
    CHECK((t.c_cflag & CSTOPB) == 0);
    CHECK((t.c_cflag & CSIZE) == CS8);
    CHECK((t.c_cflag & PARENB) == 0);
    CHECK(cfgetispeed(&t) == B115200);
}

static void TestParserNgEcho()
{
    // Armed echo before the stream: swallowed as an internal reply, then US
    // starts audio normally.
    {
        RadioStreamParser parser;
        parser.ArmNgEcho();
        std::vector<uint8_t> audio;
        std::vector<std::string> frames;
        const std::string wire = "UA2;US\x10\x20;";
        parser.Feed(reinterpret_cast<const uint8_t*>(wire.data()), wire.size(),
            [&](const uint8_t* p, size_t n) { audio.insert(audio.end(), p, p + n); },
            [&](const std::string& f) { frames.push_back(f); });
        CHECK(frames.empty());
        CHECK((audio == std::vector<uint8_t>{0x10, 0x20}));
    }
    // Armed echo in the middle of the audio stream: held bytes are dropped and
    // audio mode continues across its ';'.
    {
        RadioStreamParser parser;
        parser.ArmNgEcho();
        std::vector<uint8_t> audio;
        std::vector<std::string> frames;
        const std::string wire = "US\x10\x20UA2;\x30\x40;FA00014074000;";
        parser.Feed(reinterpret_cast<const uint8_t*>(wire.data()), wire.size(),
            [&](const uint8_t* p, size_t n) { audio.insert(audio.end(), p, p + n); },
            [&](const std::string& f) { frames.push_back(f); });
        CHECK((audio == std::vector<uint8_t>{0x10, 0x20, 0x30, 0x40}));
        CHECK((frames == std::vector<std::string>{"FA00014074000;"}));
    }
    // Echo split across Feed calls and a mismatching prefix: held bytes are
    // emitted unchanged as audio.
    {
        RadioStreamParser parser;
        parser.ArmNgEcho();
        std::vector<uint8_t> audio;
        std::vector<std::string> frames;
        auto onAudio = [&](const uint8_t* p, size_t n) { audio.insert(audio.end(), p, p + n); };
        auto onFrame = [&](const std::string& f) { frames.push_back(f); };
        const std::string a = "US\xAAU";
        parser.Feed(reinterpret_cast<const uint8_t*>(a.data()), a.size(), onAudio, onFrame);
        const std::string b = "\x01\x33;";
        parser.Feed(reinterpret_cast<const uint8_t*>(b.data()), b.size(), onAudio, onFrame);
        CHECK((audio == std::vector<uint8_t>{0xAA, 0x55, 0x01, 0x33}));
        CHECK(frames.empty());

        audio.clear();
        const std::string c = "USU\x01";
        parser.Reset();
        parser.ArmNgEcho();
        parser.Feed(reinterpret_cast<const uint8_t*>(c.data()), c.size(), onAudio, onFrame);
        CHECK((audio == std::vector<uint8_t>{0x55, 0x01}));
    }
    // E; remains a normal CAT frame for the bridge to suppress/act on.
    {
        RadioStreamParser parser;
        std::vector<uint8_t> audio;
        std::vector<std::string> frames;
        const std::string wire = "E;US\x80;";
        parser.Feed(reinterpret_cast<const uint8_t*>(wire.data()), wire.size(),
            [&](const uint8_t* p, size_t n) { audio.insert(audio.end(), p, p + n); },
            [&](const std::string& f) { frames.push_back(f); });
        CHECK((frames == std::vector<std::string>{"E;"}));
        CHECK((audio == std::vector<uint8_t>{0x80}));
    }
}

static void TestNgResamplerAndAlias()
{
    const double inRate = 48000.0;
    const double outRate = kNgRadioTxRate;
    const double ref = 0.5 / std::sqrt(2.0);
    Resampler rs(inRate / outRate, kNgTxResamplerCutoff, kNgTxResamplerHalfTaps);
    // 5 s of a 1500 Hz tone: duration and pitch are preserved.
    std::vector<float> y;
    for (size_t i = 0; i < size_t(inRate * 5.0); ++i) {
        rs.Push(float(0.5 * std::sin(2 * M_PI * 1500.0 * double(i) / inRate)));
        float v;
        while (rs.Pop(&v)) y.push_back(v);
    }
    CHECK(std::fabs(double(y.size()) - outRate * 5.0) < 200);
    double f, rms;
    Measure(y, outRate, &f, &rms);
    CHECK(std::fabs(f - 1500.0) < 1.0);
    CHECK(std::fabs(rms - ref) < 0.01);

    // Stopband: >=60 dB at 2500 Hz and (measured >70 dB) at 3000 Hz.
    for (double tone : {2500.0, 3000.0}) {
        Resampler stopRs(inRate / outRate, kNgTxResamplerCutoff, kNgTxResamplerHalfTaps);
        std::vector<float> out;
        for (size_t i = 0; i < size_t(inRate * 1.5); ++i) {
            stopRs.Push(float(0.5 * std::sin(2 * M_PI * tone * double(i) / inRate)));
            float v;
            while (stopRs.Pop(&v)) out.push_back(v);
        }
        const size_t skip = out.size() / 4;
        double sum = 0;
        for (size_t i = skip; i < out.size(); ++i) sum += double(out[i]) * out[i];
        const double srms = std::sqrt(sum / double(out.size() - skip));
        const double db = 20.0 * std::log10((srms + 1e-30) / ref);
        std::printf("nG TX resampler %.0f Hz attenuation: %.1f dB\n", tone, db);
        CHECK(db <= -60.0);
        if (tone >= 3000.0) CHECK(db <= -70.0);
    }

    // Alias demo: a 3 kHz tone is inside the classic 10472.7 Hz passband. Fed
    // into the documented nG 256-B drop-newest ring (nearest-neighbour decimation
    // to 4807.69 Hz), it folds to 4807.69 - 3000 = 1807.69 Hz. The nG profile
    // filters it out before resampling.
    Resampler classic(inRate / kRadioTxRate);
    std::vector<float> c;
    for (size_t i = 0; i < size_t(inRate * 2.0); ++i) {
        classic.Push(float(0.5 * std::sin(2 * M_PI * 3000.0 * double(i) / inRate)));
        float v;
        while (classic.Pop(&v)) c.push_back(v);
    }
    std::vector<float> decimated;
    const double advance = kRadioTxRate / kNgHardwareSlotRate;
    for (double idx = 0.0; size_t(idx) < c.size(); idx += advance) {
        decimated.push_back(c[size_t(idx)]);
    }
    Measure(decimated, kNgHardwareSlotRate, &f, &rms);
    const double aliasDb = 20.0 * std::log10((rms + 1e-30) / ref);
    std::printf("classic 3 kHz through 10472.7->4807.69 decimation: %.1f Hz, %.1f dB (alias)\n",
        f, aliasDb);
    CHECK(std::fabs(f - (kNgHardwareSlotRate - 3000.0)) < 8.0);
    CHECK(rms > ref * 0.5);

    Resampler ng(inRate / outRate, kNgTxResamplerCutoff, kNgTxResamplerHalfTaps);
    std::vector<float> n;
    for (size_t i = 0; i < size_t(inRate * 1.5); ++i) {
        ng.Push(float(0.5 * std::sin(2 * M_PI * 3000.0 * double(i) / inRate)));
        float v;
        while (ng.Pop(&v)) n.push_back(v);
    }
    Measure(n, outRate, &f, &rms);
    const double ngDb = 20.0 * std::log10((rms + 1e-30) / ref);
    std::printf("nG profile 3 kHz after resampling: %.1f dB\n", ngDb);
    CHECK(ngDb <= -60.0);
}

static void TestTxPacerDeterministic()
{
    TxPacer pacer(kNgRadioTxRate, kNgTxMaxLeadSec, kNgTxMaxWriteBytes);
    double maxLead = 0.0;
    size_t maxChunk = 0;
    size_t total = 0;
    const double interval = double(kNgTxBlockBytes) / kNgRadioTxRate;
    // 1 s of 10 ms pumps driven by an explicit injected clock.
    for (int tick = 0; tick <= int(1.0 / interval); ++tick) {
        const double t = double(tick) * interval;
        const size_t n = pacer.Take(t, kNgTxMaxWriteBytes);
        if (n > 0) {
            maxLead = std::max(maxLead, pacer.Lead(t));
            maxChunk = std::max(maxChunk, n);
            total += n;
        }
    }
    CHECK(total >= size_t(kNgRadioTxRate));
    CHECK(total <= size_t(kNgRadioTxRate + kNgTxMaxLeadSec * kNgRadioTxRate
        + kNgTxMaxWriteBytes));
    CHECK(maxLead <= kNgTxMaxLeadSec * kNgRadioTxRate + 1e-6);
    CHECK(maxChunk <= kNgTxMaxWriteBytes);
    std::printf("TxPacer: %.0f B in 1 s, max lead %.1f ms, max chunk %zu B\n",
        double(total), maxLead / kNgRadioTxRate * 1000.0, maxChunk);
}

static void TestTimelineRing()
{
    static TimelineRing ring;
    float src[10];
    for (int i = 0; i < 10; ++i) {
        src[i] = float(i + 1);
    }
    ring.Write(100000, src, 10);

    float dst[20];
    ring.Read(99995, dst, 20);
    for (int i = 0; i < 20; ++i) {
        const int f = 99995 + i;
        const float expect = (f >= 100000 && f < 100010) ? float(f - 100000 + 1) : 0.0f;
        CHECK(dst[i] == expect);
    }

    // After a gap the skipped frames are silence, not whatever was there before.
    ring.Write(100000 + TimelineRing::kFrames + 5, src, 10);
    ring.Read(100000 + TimelineRing::kFrames - 2, dst, 7);
    for (int i = 0; i < 7; ++i) {
        CHECK(dst[i] == 0.0f);
    }
}

int main()
{
    TestParserSplitsAudioAndFrames();
    TestClientClassification();
    const std::string info = "IF0001407400000000+000000000020000000;";
    CHECK(CachedStatusReply("FA;", "FA00014074000;", "MD2;", info, true) == "FA00014074000;");
    CHECK(CachedStatusReply("FA;", "FA0001x074000;", "MD2;", info, true) == "?;");
    CHECK(CachedStatusReply("FA;", "", "MD2;", info, true) == "?;");
    CHECK(CachedStatusReply("MD;", "FA00014074000;", "MD2;", info, true) == "MD2;");
    std::string txInfo = info;
    txInfo.replace(2, 11, "00014075000");
    txInfo[28] = '1';
    txInfo[29] = '1';
    CHECK(CachedStatusReply("IF;", "FA00014075000;", "MD1;", info, true) == txInfo);
    CHECK(CachedStatusReply("IF;", "FA00014074000;", "MD2;", "IFbad;", true) == "?;");
    CHECK(CachedStatusReply("RM;", "FA00014074000;", "MD2;", info, true) == "?;");
    CHECK(CachedStatusReply("FA00014075000;", "FA00014074000;", "MD2;", info, true) == "?;");
    CHECK(CachedStatusReply("IF;", "FA00014074000;", "MD2;", info, false) == info);
    CHECK(IsStatusSetter("FA00014075000;"));
    for (const char* md : {"MD1;", "MD2;", "MD3;", "MD4;", "MD5;"}) {
        CHECK(IsStatusSetter(md));
    }
    CHECK(!IsStatusSetter("FA;"));
    CHECK(!IsStatusSetter("MD;"));
    CHECK(!IsStatusSetter("FA0001407400;"));
    CHECK(!IsStatusSetter("FA0001407400a;"));
    CHECK(!IsStatusSetter("MD6;"));
    CHECK(!IsStatusSetter("MD0;"));
    CHECK(!IsStatusSetter("IF;"));
    CHECK(!IsStatusSetter("FA00014074000"));
    TestSampleConversion();
    TestResamplerRx();
    TestResamplerTx();
    TestNgProfileConstantsAndFraming();
    TestParserNgEcho();
    TestNgResamplerAndAlias();
    TestTxPacerDeterministic();
    TestTimelineRing();
    if (gFailures == 0) {
        std::printf("all tests passed\n");
    }
    return gFailures == 0 ? 0 : 1;
}
