// Fake-PTY test for --freq-trim-ppm: the radio receives trimmed FA setters and
// replies with a trimmed dial, while the CAT client sees only its own dial.
#include "Bridge.hpp"
#include "Config.hpp"

#include <atomic>
#include <chrono>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <util.h>

#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using namespace trusdx;
static SpscRing<float>* capture;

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
        throw std::runtime_error("wire mismatch: expected " + expected + ", got " + actual);
    }
}

static void ExpectQuiet(int fd, int timeoutMs = 100)
{
    pollfd p = {fd, POLLIN, 0};
    Check(poll(&p, 1, timeoutMs) == 0, "unexpected bytes");
}

int main()
{
    char directory[] = "/tmp/trusdx-trim-XXXXXX";
    Check(mkdtemp(directory) != nullptr, "mkdtemp failed");
    int master, slave;
    char serialPath[128];
    Check(openpty(&master, &slave, serialPath, nullptr, nullptr) == 0, "openpty failed");
    termios t;
    tcgetattr(slave, &t);
    cfmakeraw(&t);
    tcsetattr(slave, TCSANOW, &t);
    fcntl(master, F_SETFL, O_NONBLOCK);

    Options options;
    options.port = serialPath;
    options.catLink = std::string(directory) + "/cat";
    options.txTimeoutSec = 30;
    options.freqTrimPpm = 1.6;
    std::atomic<bool> stop{false};
    int failures = 0;
    {
        Bridge bridge(options);
        std::thread worker([&] { bridge.Run(stop); });
        int client = -1;
        try {
            // Radio is at 14,097,023 for a 14,097,000 Hz client dial at 1.6 ppm.
            const std::string clientInfo = "IF0001409700000000+000000000020000000;";
            std::string radioInfo = clientInfo;
            radioInfo.replace(2, 11, "00014097023");
            Expect(master, ";RX;MD2;UA2;", 5000);
            Check(WriteAll(master, "US\x80\x81", 4), "fake RX write failed");
            Expect(master, "FA;");
            WriteAll(master, ";FA00014097023;US\x80\x81", 19);
            Expect(master, "MD;");
            WriteAll(master, ";MD2;US\x80\x81", 9);
            Expect(master, "IF;");
            const std::string state = ";" + radioInfo + "US\x80\x81";
            WriteAll(master, state.data(), state.size());
            client = open(options.catLink.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
            Check(client >= 0, "CAT client open failed");
            std::this_thread::sleep_for(200ms);
            ExpectQuiet(client); // Startup replies stay internal and client-domain.

            // Startup init cached the inverse-trimmed dial: TX polls see it.
            WriteAll(client, "TX0;", 4);
            Expect(master, "TX0;", 500);
            std::string txInfo = clientInfo;
            txInfo[28] = '1';
            WriteAll(client, "FA;IF;", 6);
            Expect(client, "FA00014097000;" + txInfo, 500);
            ExpectQuiet(master);

            // Fake It restore during recovery: trimmed on the wire, client cache.
            WriteAll(client, "RX;", 3);
            Expect(master, ";RX;", 600);
            Expect(master, "UA0;", 250);
            WriteAll(master, ";UA0;", 5);
            WriteAll(client, "FA00014075000;FA;", 17);
            Expect(master, "FA00014075023;", 250);
            Expect(client, "FA00014075000;", 250);
            Expect(master, "UA2;", 500);
            WriteAll(master, "UA2;", 4);
            Expect(master, "RX;", 250);
            WriteAll(master, "US\x80\x81", 4);
            ExpectQuiet(client, 200);
            ExpectQuiet(master, 200);

            // Normal RX setter: radio gets the trimmed dial.
            WriteAll(client, "FA00014097000;", 14);
            Expect(master, "FA00014097023;", 500);

            // FA/IF replies: radio sends its trimmed dial, client sees its own.
            WriteAll(client, "FA;", 3);
            Expect(master, "FA;", 500);
            ExpectQuiet(client);
            WriteAll(master, ";FA00014097023;US\x80\x81", 19);
            Expect(client, "FA00014097000;", 500);

            WriteAll(client, "IF;", 3);
            Expect(master, "IF;", 500);
            const std::string reply = ";" + radioInfo + "US\x80\x81";
            WriteAll(master, reply.data(), reply.size());
            Expect(client, clientInfo, 500);
            ExpectQuiet(client);

            stop = true;
            worker.join();
        } catch (const std::exception& e) {
            std::fprintf(stderr, "FAIL: %s\n", e.what());
            failures = 1;
        }
        stop = true;
        if (worker.joinable()) worker.join();
        if (client >= 0) close(client);
    }
    close(master);
    close(slave);
    rmdir(directory);
    if (!failures) std::puts("frequency trim test passed");
    return failures;
}
