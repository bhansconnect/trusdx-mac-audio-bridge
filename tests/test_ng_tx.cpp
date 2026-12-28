// nG firmware profile tests: fake-PTY session (pacing, lead/tail, FIFO unkey,
// dead time, echo suppression, E; abort, timeout, retry), the documented nG
// 256-byte drop-newest ring model (nG 0 drops vs classic profile contrast), and
// the speaker (UA1) unkey variant. Classic suites remain separate and unchanged.
#include "Bridge.hpp"
#include "Config.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <util.h>
#include <vector>

using namespace std::chrono_literals;
using namespace trusdx;

static SpscRing<float>* capture;

// Controlled capture: tests feed samples explicitly; never open an audio device.
namespace trusdx {
AudioLink::AudioLink(SpscRing<uint8_t>& rx, SpscRing<float>& tx,
    const std::atomic<bool>& wanted, double rate)
    : rxRaw_(rx), txIn_(tx), txWanted_(wanted), rxRate_(rate),
      nominalStep_(rate / kDeviceSampleRate), rxResampler_(nominalStep_)
{
    capture = &tx;
}
AudioLink::~AudioLink() = default;
bool AudioLink::Start() { return true; }
void AudioLink::Stop() {}
bool AudioLink::Healthy() const { return true; }
double AudioLink::EstimatedRxRate() const { return rxRate_; }
} // namespace trusdx

static void Check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

static std::string ReadBytes(int fd, size_t count, int timeoutMs = 2000)
{
    std::string out;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (out.size() < count && std::chrono::steady_clock::now() < deadline) {
        pollfd p = {fd, POLLIN, 0};
        if (poll(&p, 1, 20) <= 0) continue;
        char buf[4096];
        const ssize_t n = read(fd, buf, std::min(sizeof buf, count - out.size()));
        if (n > 0) out.append(buf, size_t(n));
    }
    return out;
}

static void Expect(int fd, const std::string& expected, int timeoutMs = 2000)
{
    const std::string actual = ReadBytes(fd, expected.size(), timeoutMs);
    if (actual != expected) {
        throw std::runtime_error("wire mismatch: expected \"" + expected + "\", got \"" + actual + "\"");
    }
}

static void ExpectQuiet(int fd, int timeoutMs = 150)
{
    pollfd p = {fd, POLLIN, 0};
    Check(poll(&p, 1, timeoutMs) == 0, "unexpected bytes leaked to CAT client");
}

// Passive reader for the fake radio's serial side: records read chunks with
// timestamps and the full byte stream for offline rate/ring analysis.
class WireReader {
public:
    struct Chunk {
        std::chrono::steady_clock::time_point at;
        std::string data;
    };

    explicit WireReader(int fd) : fd_(fd)
    {
        thread_ = std::thread([this] { Run(); });
    }
    ~WireReader() { Stop(); }

    void Stop()
    {
        stop_.store(true);
        if (thread_.joinable()) thread_.join();
    }

    size_t Size()
    {
        std::lock_guard<std::mutex> lock(mu_);
        return bytes_.size();
    }

    std::string Snapshot()
    {
        std::lock_guard<std::mutex> lock(mu_);
        return bytes_;
    }

    std::vector<Chunk> Chunks()
    {
        std::lock_guard<std::mutex> lock(mu_);
        return chunks_;
    }

    bool WaitSize(size_t size, int timeoutMs)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        while (true) {
            if (Size() >= size) return true;
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(2ms);
        }
    }

    bool WaitFor(const std::string& needle, size_t from, int timeoutMs, size_t* foundAt = nullptr)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        while (true) {
            {
                std::lock_guard<std::mutex> lock(mu_);
                const size_t pos = bytes_.find(needle, from);
                if (pos != std::string::npos) {
                    if (foundAt) *foundAt = pos;
                    return true;
                }
            }
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(2ms);
        }
    }

    std::chrono::steady_clock::time_point TimeAt(size_t offset)
    {
        std::lock_guard<std::mutex> lock(mu_);
        size_t pos = 0;
        for (const auto& c : chunks_) {
            if (offset < pos + c.data.size()) return c.at;
            pos += c.data.size();
        }
        return chunks_.empty() ? std::chrono::steady_clock::now() : chunks_.back().at;
    }

private:
    void Run()
    {
        char buf[4096];
        while (!stop_.load(std::memory_order_relaxed)) {
            pollfd p = {fd_, POLLIN, 0};
            const int r = poll(&p, 1, 10);
            if (r <= 0) continue;
            const ssize_t n = read(fd_, buf, sizeof buf);
            if (n <= 0) {
                if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
                continue;
            }
            std::lock_guard<std::mutex> lock(mu_);
            chunks_.push_back({std::chrono::steady_clock::now(), std::string(buf, size_t(n))});
            bytes_.append(buf, size_t(n));
        }
    }

    int fd_;
    std::atomic<bool> stop_{false};
    std::mutex mu_;
    std::vector<Chunk> chunks_;
    std::string bytes_;
    std::thread thread_;
};

static void Handshake(int master, const char* uaMode, std::string* infoOut)
{
    Expect(master, std::string(";RX;MD2;") + uaMode, 5000);
    Check(WriteAll(master, "US\x80\x81", 4), "fake RX write failed");
    Expect(master, "FA;");
    Check(WriteAll(master, ";FA00014074000;US\x80\x81", 19), "fake FA write failed");
    Expect(master, "MD;");
    Check(WriteAll(master, ";MD2;US\x80\x81", 9), "fake MD write failed");
    Expect(master, "IF;");
    const std::string info = "IF0001407400000000+000000000020000000;";
    const std::string state = ";" + info + "US\x80\x81";
    Check(WriteAll(master, state.data(), state.size()), "fake IF write failed");
    if (infoOut) *infoOut = info;
}

static void OpenPty(char* directory, size_t dirSize, int* master, int* slave, std::string* serialPath)
{
    (void)dirSize;
    char tmpl[] = "/tmp/trusdx-ng-XXXXXX";
    Check(mkdtemp(tmpl) != nullptr, "mkdtemp failed");
    std::memset(directory, 0, 256);
    std::strncpy(directory, tmpl, 255);
    char path[128];
    Check(openpty(master, slave, path, nullptr, nullptr) == 0, "openpty failed");
    serialPath->assign(path);
    termios t;
    tcgetattr(*slave, &t);
    cfmakeraw(&t);
    tcsetattr(*slave, TCSANOW, &t);
    fcntl(*master, F_SETFL, O_NONBLOCK);
}

struct TxStream {
    size_t cmdPos = 0;
    size_t streamStart = 0;
    size_t streamEnd = 0; // index of the ';' that ends the stream
    std::string bytes;
};

static bool FindTxStream(const std::string& wire, const std::string& txCmd, size_t from, TxStream* out)
{
    const size_t p = wire.find(txCmd, from);
    if (p == std::string::npos) return false;
    const size_t start = p + txCmd.size();
    const size_t end = wire.find(';', start);
    if (end == std::string::npos) return false;
    out->cmdPos = p;
    out->streamStart = start;
    out->streamEnd = end;
    out->bytes = wire.substr(start, end - start);
    return true;
}

// Documented nG ring: 256 bytes, ISR consumes oldest at 4807.69 B/s, the
// producer's newest byte is dropped when full. Fed from recorded wire chunks.
struct RingStats {
    size_t offered = 0;
    size_t accepted = 0;
    size_t dropped = 0;
    size_t maxOccupancy = 0;
};

static RingStats SimulateDropNewestRing(const std::vector<WireReader::Chunk>& chunks,
    size_t globalStart, size_t globalEnd, double consumeRate, size_t capacity)
{
    RingStats stats;
    std::vector<uint8_t> ring(capacity);
    size_t head = 0, count = 0;
    double tokens = 0.0;
    bool haveTime = false;
    std::chrono::steady_clock::time_point lastT;
    size_t pos = 0;
    for (const auto& chunk : chunks) {
        const size_t cstart = pos;
        const size_t cend = pos + chunk.data.size();
        pos = cend;
        if (cend <= globalStart || cstart >= globalEnd) continue;
        const size_t lo = std::max(cstart, globalStart);
        const size_t hi = std::min(cend, globalEnd);
        if (!haveTime) {
            haveTime = true;
            lastT = chunk.at;
        } else {
            const double dt = std::chrono::duration<double>(chunk.at - lastT).count();
            lastT = chunk.at;
            if (count == 0) {
                tokens = 0.0;
            } else if (dt > 0.0) {
                tokens += consumeRate * dt;
                size_t consume = size_t(tokens);
                tokens -= double(consume);
                consume = std::min(consume, count);
                head = (head + consume) % capacity;
                count -= consume;
                if (count == 0) tokens = 0.0;
            }
        }
        for (size_t i = lo; i < hi; ++i) {
            ++stats.offered;
            if (count < capacity) {
                ring[(head + count) % capacity] = uint8_t(chunk.data[i - cstart]);
                ++count;
                ++stats.accepted;
            } else {
                ++stats.dropped; // drop newest
            }
            if (count > stats.maxOccupancy) stats.maxOccupancy = count;
        }
    }
    return stats;
}

static void MeasureAudio(const std::string& bytes, double rate, double* freq, double* rms)
{
    std::vector<float> x;
    x.reserve(bytes.size());
    for (unsigned char b : bytes) x.push_back(U8ToFloat(b));
    const size_t skip = x.size() / 10;
    int crossings = 0;
    double sum = 0;
    for (size_t i = skip + 1; i < x.size(); ++i) {
        if ((x[i - 1] < 0.0f) != (x[i] < 0.0f)) ++crossings;
        sum += double(x[i]) * x[i];
    }
    const double seconds = double(x.size() - skip - 1) / rate;
    *freq = crossings / 2.0 / seconds;
    *rms = std::sqrt(sum / double(x.size() - skip - 1));
}

// Keeps a feeder thread alive until stopped by the owning session; detach is
// avoided by using a joinable wrapper.
class ToneFeeder {
public:
    ToneFeeder(double toneHz, double amplitude)
        : thread_([this, toneHz, amplitude] { Run(toneHz, amplitude); })
    {
    }
    ~ToneFeeder() { Stop(); }
    void Stop()
    {
        stop_.store(true);
        if (thread_.joinable()) thread_.join();
    }

private:
    void Run(double toneHz, double amplitude)
    {
        constexpr size_t kChunk = 256;
        std::vector<float> buf(kChunk);
        int64_t sent = 0;
        const auto start = std::chrono::steady_clock::now();
        while (!stop_.load(std::memory_order_relaxed)) {
            for (size_t i = 0; i < kChunk; ++i) {
                const double t = double(sent + int64_t(i)) / kDeviceSampleRate;
                buf[i] = float(amplitude * std::sin(2.0 * M_PI * toneHz * t));
            }
            const auto due = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(double(sent) / kDeviceSampleRate));
            std::this_thread::sleep_until(due);
            capture->Push(buf.data(), buf.size());
            sent += int64_t(kChunk);
        }
    }
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

static int RunNgSession()
{
    char directory[256];
    int master = -1, slave = -1;
    std::string serialPath;
    OpenPty(directory, sizeof directory, &master, &slave, &serialPath);

    Options options;
    options.port = serialPath;
    options.catLink = std::string(directory) + "/cat";
    options.txTimeoutSec = 2;
    options.firmware = Firmware::Ng;
    std::atomic<bool> stop{false};
    int failures = 0;
    int client = -1;
    std::unique_ptr<WireReader> wire;
    {
        Bridge bridge(options);
        std::thread worker([&] { bridge.Run(stop); });
        try {
            std::string info;
            Handshake(master, "UA2;", &info);
            client = open(options.catLink.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
            Check(client >= 0, "CAT client open failed");
            std::this_thread::sleep_for(150ms);
            ExpectQuiet(client);
            wire = std::make_unique<WireReader>(master);

            // ---- 1. nG paced TX: preamble, tone, rate, chunks, tail, FIFO, echo ----
            {
                const size_t txMark = wire->Size();
                Check(WriteAll(client, "TX1;", 4), "client TX write failed");
                size_t txCmdPos = 0;
                Check(wire->WaitFor("TX1;", txMark, 1000, &txCmdPos), "TX1; not forwarded to radio");
                // Unsolicited radio ?;/UA while keyed are internal and must not
                // reach CAT (client queries during TX are cache-only).
                Check(WriteAll(master, "?;UA2;", 6), "fake internal reply write failed");
                ToneFeeder feeder(1500.0, 0.5);
                std::this_thread::sleep_for(450ms);

                // Cached FA/MD/IF during TX; unsupported RM stays local; nothing
                // leaks into the audio stream (it has no ';' until the end).
                const std::string txInfo = [&] {
                    std::string s = info;
                    s[28] = '1';
                    return s;
                }();
                Check(WriteAll(client, "FA;MD;IF;RM;", 12), "client CAT write failed");
                Expect(client, "FA00014074000;MD2;" + txInfo + "?;", 500);

                std::this_thread::sleep_for(600ms);
                const size_t rxMark = wire->Size();
                const auto tRxCmd = std::chrono::steady_clock::now();
                Check(WriteAll(client, "RX;", 3), "client RX write failed");
                size_t unkeyAt = 0;
                Check(wire->WaitFor(";RX;UA2;", rxMark, 500, &unkeyAt),
                    "nG unkey FIFO ;RX;UA2; missing");
                const auto tUnkeySeen = std::chrono::steady_clock::now();
                const double unkeyDelayMs =
                    std::chrono::duration<double, std::milli>(tUnkeySeen - tRxCmd).count();
                feeder.Stop();

                // Answer immediately with the resumed RX stream carrying a
                // mid-stream UA2; echo (the nG parser must swallow it).
                const auto tRxFirst = std::chrono::steady_clock::now();
                const std::string echoStream = "US\x90\x91UA2;\x92\x93;";
                Check(WriteAll(master, echoStream.data(), echoStream.size()), "fake RX echo write failed");

                const std::string snapshot = wire->Snapshot();
                TxStream tx;
                Check(FindTxStream(snapshot, "TX1;", txMark, &tx),
                    "TX1 stream not found");
                const std::string& s = tx.bytes;
                Check(!s.empty(), "empty TX stream");
                Check(s.find(';') == std::string::npos, "';' (0x3B) in TX audio");
                Check(uint8_t(s[0]) >= 0x80, "first TX byte must be >= 0x80");
                Check(s.size() > kNgTxPreambleBytes + kNgTxTailBytes + 100, "TX stream too short");

                size_t leading = 0;
                while (leading < s.size() && uint8_t(s[leading]) == 0x80) ++leading;
                const double leadMs = double(leading) / kNgRadioTxRate * 1000.0;
                size_t trailing = 0;
                while (trailing < s.size() && uint8_t(s[s.size() - 1 - trailing]) == 0x80) ++trailing;
                const double tailMs = double(trailing) / kNgRadioTxRate * 1000.0;
                Check(leading >= kNgTxPreambleBytes && leading <= kNgTxPreambleBytes + 40,
                    "~150 ms of leading 0x80 preamble expected");
                Check(trailing >= kNgTxTailBytes && trailing <= kNgTxTailBytes + 32,
                    "~60 ms of trailing 0x80 tail expected");

                const std::string audio = s.substr(leading, s.size() - leading - trailing);
                double freq = 0, rms = 0;
                MeasureAudio(audio, kNgRadioTxRate, &freq, &rms);
                Check(std::fabs(freq - 1500.0) < 10.0, "1500 Hz tone pitch not intact");
                Check(rms > 0.30 && rms < 0.40, "1500 Hz tone level unexpected");

                // Audio-region rate from chunk timestamps.
                const size_t audioFirst = tx.streamStart + leading;
                const size_t audioLast = tx.streamEnd - kNgTxTailBytes - 1;
                const auto tFirst = wire->TimeAt(audioFirst);
                const auto tLast = wire->TimeAt(audioLast);
                const double audioSec = std::chrono::duration<double>(tLast - tFirst).count();
                const double measuredRate = double(audio.size()) / audioSec;
                Check(measuredRate > 4500.0 && measuredRate < 5100.0,
                    "measured audio rate not near 4808 B/s");

                // Per-chunk size and no CAT bytes interleaved: exact FIFO ending.
                size_t maxAudioChunk = 0;
                size_t pos = 0;
                for (const auto& c : wire->Chunks()) {
                    const size_t cs = pos;
                    const size_t ce = pos + c.data.size();
                    pos = ce;
                    if (ce <= tx.streamStart || cs >= tx.streamEnd) continue;
                    const size_t lo = std::max(cs, tx.streamStart);
                    const size_t hi = std::min(ce, tx.streamEnd);
                    maxAudioChunk = std::max(maxAudioChunk, hi - lo);
                }
                Check(maxAudioChunk <= kNgTxMaxWriteBytes, "TX write chunk exceeds 96 B");
                Check(snapshot.substr(tx.streamEnd) == ";RX;UA2;",
                    "bytes between audio and unkey are not exact ;RX;UA2;");
                Check(snapshot.size() == tx.streamEnd + 8, "unexpected extra bytes after unkey FIFO");

                const double deadMs =
                    std::chrono::duration<double, std::milli>(tRxFirst - tLast).count();
                Check(deadMs > 0.0 && deadMs <= 150.0,
                    "last-audio-byte to first-RX-byte dead time exceeds 150 ms");
                Check(unkeyDelayMs > 30.0 && unkeyDelayMs < 150.0,
                    "nG unkey must be tail-paced, not the classic 200 ms pause");
                Check(snapshot.find("UA0;", txMark) == std::string::npos,
                    "UA0; must not be sent by the nG profile");
                const RingStats ring = SimulateDropNewestRing(wire->Chunks(),
                    tx.streamStart, tx.streamEnd, kNgHardwareSlotRate, 256);
                Check(ring.offered == s.size(), "ring model did not see the whole TX stream");
                Check(ring.dropped == 0, "nG profile dropped bytes in the 256-B radio ring");
                Check(ring.maxOccupancy < 256, "nG ring filled to capacity");
                std::printf("nG TX: stream %zu B (lead %.1f ms, audio %zu B, tail %.1f ms), "
                            "rate %.1f B/s, max chunk %zu B, unkey delay %.1f ms, dead time %.1f ms, "
                            "1500 Hz %.1f Hz rms %.3f, ring dropped %zu/%zu max occ %zu B\n",
                    s.size(), leadMs, audio.size(), tailMs, measuredRate, maxAudioChunk,
                    unkeyDelayMs, deadMs, freq, rms,
                    ring.dropped, ring.offered, ring.maxOccupancy);

                std::this_thread::sleep_for(250ms);
                ExpectQuiet(client, 250); // mid-stream UA2; echo must not leak

                // Recovery finished: a fresh non-cached CAT query is forwarded.
                const size_t fwMark = wire->Size();
                Check(WriteAll(client, "FW;", 3), "client FW write failed");
                Check(wire->WaitFor("FW;", fwMark, 500), "post-TX CAT query was not forwarded");
                Check(WriteAll(master, ";FW4000;", 8), "fake FW reply failed");
                Expect(client, "FW4000;", 500);
            }

            // ---- 2. Silent RX after TX: prompt UA2; retry + echo before stream ----
            {
                const size_t txMark = wire->Size();
                Check(WriteAll(client, "TX0;", 4), "client TX0 write failed");
                size_t txCmdPos = 0;
                Check(wire->WaitFor("TX0;", txMark, 1000, &txCmdPos), "TX0; not forwarded");
                const size_t rxMark = wire->Size();
                Check(WriteAll(client, "RX;", 3), "client RX write failed");
                size_t unkeyAt = 0;
                Check(wire->WaitFor(";RX;UA2;", rxMark, 500, &unkeyAt), "unkey FIFO missing");
                const size_t retryMark = unkeyAt + 8;
                size_t retryPos = 0;
                Check(wire->WaitFor("UA2;", retryMark, 600, &retryPos),
                    "no prompt UA2; retry after silent receive");
                Check(retryPos == retryMark, "first retry must be UA2;");
                const auto tUnkey = wire->TimeAt(unkeyAt);
                const auto tRetry = wire->TimeAt(retryMark);
                const double retryMs = std::chrono::duration<double, std::milli>(tRetry - tUnkey).count();
                Check(retryMs >= 150.0 && retryMs <= 500.0, "UA2; retry not prompt");
                std::printf("nG silent-RX retry: UA2; after %.1f ms\n", retryMs);

                // Echo before the resumed stream (UA2; then US...).
                Check(WriteAll(master, "UA2;US\x80\x81", 9), "fake echo-before-stream failed");
                std::this_thread::sleep_for(150ms);
                ExpectQuiet(client, 250); // retry echo/internal UA2; must not leak
            }

            // ---- 3. TX timeout path: tail + FIFO without UA0 ----
            {
                const size_t txMark = wire->Size();
                Check(WriteAll(client, "TX0;", 4), "client TX0 write failed");
                size_t txCmdPos = 0;
                Check(wire->WaitFor("TX0;", txMark, 1000, &txCmdPos), "TX0; not forwarded");
                const auto tTx = wire->TimeAt(txCmdPos);
                size_t unkeyAt = 0;
                Check(wire->WaitFor(";RX;UA2;", txCmdPos + 4, 3500, &unkeyAt),
                    "timeout did not unkey with ;RX;UA2;");
                const auto tUnkey = wire->TimeAt(unkeyAt);
                const double keyedMs = std::chrono::duration<double, std::milli>(tUnkey - tTx).count();
                Check(keyedMs > 1800.0 && keyedMs < 3200.0, "TX timeout timing unexpected");
                const std::string snapshot = wire->Snapshot();
                Check(snapshot.find("UA0;", txCmdPos) == std::string::npos,
                    "UA0; must not be sent by the nG profile");
                std::printf("nG timeout: unkeyed after %.0f ms via ;RX;UA2;\n", keyedMs);
                Check(WriteAll(master, "US\x80\x81", 4), "fake RX resume failed");
                std::this_thread::sleep_for(150ms);
                ExpectQuiet(client, 200);
            }

            // ---- 4. E; during TX aborts feeding and sends ;RX;UA2; ----
            {
                const size_t txMark = wire->Size();
                Check(WriteAll(client, "TX0;", 4), "client TX0 write failed");
                size_t txCmdPos = 0;
                Check(wire->WaitFor("TX0;", txMark, 1000, &txCmdPos), "TX0; not forwarded");
                Check(wire->WaitSize(txCmdPos + 4 + 800, 1000),
                    "TX stream did not reach 800 bytes before E;");
                const auto tE = std::chrono::steady_clock::now();
                Check(WriteAll(master, "E;", 2), "fake E; write failed");
                size_t unkeyAt = 0;
                Check(wire->WaitFor(";RX;UA2;", txCmdPos + 4, 500, &unkeyAt),
                    "E; did not abort TX with ;RX;UA2;");
                const auto tUnkey = std::chrono::steady_clock::now();
                const double abortMs =
                    std::chrono::duration<double, std::milli>(tUnkey - tE).count();
                Check(abortMs <= 150.0, "E; abort was not prompt");
                TxStream tx;
                Check(FindTxStream(wire->Snapshot(), "TX0;", txMark, &tx),
                    "aborted TX stream not found");
                Check(tx.bytes.size() <= 1200,
                    "E; did not stop feeding promptly");
                std::printf("nG E; abort: stream stopped at %zu B, ;RX;UA2; after %.1f ms\n",
                    tx.bytes.size(), abortMs);
                Check(WriteAll(master, "US\x80\x81", 4), "fake RX resume failed");
                std::this_thread::sleep_for(150ms);
                ExpectQuiet(client, 200); // E; never leaks to CAT
            }
        } catch (const std::exception& e) {
            std::fprintf(stderr, "FAIL (nG session): %s\n", e.what());
            failures = 1;
        }
        stop = true;
        if (worker.joinable()) worker.join();
        if (client >= 0) close(client);
        client = -1;
    }
    if (wire) wire->Stop();
    close(master);
    close(slave);
    rmdir(directory);
    return failures;
}

static int RunNgSpeakerSession()
{
    char directory[256];
    int master = -1, slave = -1;
    std::string serialPath;
    OpenPty(directory, sizeof directory, &master, &slave, &serialPath);

    Options options;
    options.port = serialPath;
    options.catLink = std::string(directory) + "/cat";
    options.txTimeoutSec = 5;
    options.speaker = true;
    options.firmware = Firmware::Ng;
    std::atomic<bool> stop{false};
    int failures = 0;
    int client = -1;
    std::unique_ptr<WireReader> wire;
    {
        Bridge bridge(options);
        std::thread worker([&] { bridge.Run(stop); });
        try {
            Handshake(master, "UA1;", nullptr);
            client = open(options.catLink.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
            Check(client >= 0, "CAT client open failed");
            std::this_thread::sleep_for(150ms);
            ExpectQuiet(client);
            wire = std::make_unique<WireReader>(master);

            const size_t txMark = wire->Size();
            Check(WriteAll(client, "TX0;", 4), "client TX write failed");
            size_t txCmdPos = 0;
            Check(wire->WaitFor("TX0;", txMark, 1000, &txCmdPos), "TX0; not forwarded");
            std::this_thread::sleep_for(350ms);
            const size_t rxMark = wire->Size();
            Check(WriteAll(client, "RX;", 3), "client RX write failed");
            size_t unkeyAt = 0;
            Check(wire->WaitFor(";RX;UA1;", rxMark, 500, &unkeyAt),
                "speaker-on FIFO ;RX;UA1; missing");
            const std::string snapshot = wire->Snapshot();
            TxStream tx;
            Check(FindTxStream(snapshot, "TX0;", txMark, &tx),
                "speaker-on TX stream not found");
            Check(!tx.bytes.empty() && uint8_t(tx.bytes[0]) >= 0x80,
                "speaker-on first byte must be >= 0x80");
            Check(snapshot.find("UA0;", txCmdPos) == std::string::npos,
                "UA0; sent in nG speaker session");
            Check(snapshot.substr(tx.streamEnd) == ";RX;UA1;",
                "speaker-on unkey FIFO is not exact ;RX;UA1;");
            std::printf("nG speaker UA1: unkey FIFO ;RX;UA1; ok, first byte 0x%02X, stream %zu B\n",
                uint8_t(tx.bytes[0]), tx.bytes.size());

            Check(WriteAll(master, "UA1;US\x80\x81", 9), "fake UA1 echo failed");
            std::this_thread::sleep_for(150ms);
            ExpectQuiet(client, 200);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "FAIL (nG speaker session): %s\n", e.what());
            failures = 1;
        }
        stop = true;
        if (worker.joinable()) worker.join();
        if (client >= 0) close(client);
        client = -1;
    }
    if (wire) wire->Stop();
    close(master);
    close(slave);
    rmdir(directory);
    return failures;
}

static int RunClassicRingContrast()
{
    char directory[256];
    int master = -1, slave = -1;
    std::string serialPath;
    OpenPty(directory, sizeof directory, &master, &slave, &serialPath);

    Options options;
    options.port = serialPath;
    options.catLink = std::string(directory) + "/cat";
    options.txTimeoutSec = 10;
    options.firmware = Firmware::Classic;
    std::atomic<bool> stop{false};
    int failures = 0;
    int client = -1;
    std::unique_ptr<WireReader> wire;
    {
        Bridge bridge(options);
        std::thread worker([&] { bridge.Run(stop); });
        try {
            Handshake(master, "UA2;", nullptr);
            client = open(options.catLink.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
            Check(client >= 0, "CAT client open failed");
            std::this_thread::sleep_for(150ms);
            ExpectQuiet(client);
            wire = std::make_unique<WireReader>(master);

            const size_t txMark = wire->Size();
            Check(WriteAll(client, "TX0;", 4), "client TX write failed");
            size_t txCmdPos = 0;
            Check(wire->WaitFor("TX0;", txMark, 1000, &txCmdPos), "TX0; not forwarded");
            ToneFeeder feeder(1500.0, 0.25);
            std::this_thread::sleep_for(1100ms);
            const size_t rxMark = wire->Size();
            Check(WriteAll(client, "RX;", 3), "client RX write failed");
            size_t unkeyAt = 0;
            Check(wire->WaitFor(";RX;", rxMark, 1000, &unkeyAt), "classic unkey missing");
            feeder.Stop();

            TxStream tx;
            Check(FindTxStream(wire->Snapshot(), "TX0;", txMark, &tx),
                "classic TX stream not found");
            const RingStats stats = SimulateDropNewestRing(wire->Chunks(),
                tx.streamStart, tx.streamEnd, kNgHardwareSlotRate, 256);
            const double dropPct = stats.offered > 0
                ? 100.0 * double(stats.dropped) / double(stats.offered) : 0.0;
            std::printf("classic TX through nG 256-B ring: offered %zu B, accepted %zu B, "
                        "dropped %zu B (%.1f%%), max occupancy %zu B\n",
                stats.offered, stats.accepted, stats.dropped, dropPct, stats.maxOccupancy);
            Check(stats.offered > 2000, "classic TX stream too short for ring contrast");
            Check(stats.dropped > stats.offered / 2,
                "classic 10472.7 B/s profile should overfill the 4807.69 B/s 256-B ring");
        } catch (const std::exception& e) {
            std::fprintf(stderr, "FAIL (classic ring contrast): %s\n", e.what());
            failures = 1;
        }
        stop = true;
        if (worker.joinable()) worker.join();
        if (client >= 0) close(client);
        client = -1;
    }
    if (wire) wire->Stop();
    close(master);
    close(slave);
    rmdir(directory);
    return failures;
}

int main()
{
    int failures = 0;
    failures += RunNgSession();
    failures += RunNgSpeakerSession();
    failures += RunClassicRingContrast();
    if (failures == 0) {
        std::puts("nG profile session, ring model and speaker tests passed");
    }
    return failures == 0 ? 0 : 1;
}
