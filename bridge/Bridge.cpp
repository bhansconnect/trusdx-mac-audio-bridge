#include "Bridge.hpp"

#include "Config.hpp"
#include "Log.hpp"
#include "TxPacer.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <vector>

namespace trusdx {

namespace {

using namespace std::chrono_literals;

// 512 bytes = 48.9 ms at 10472.7 B/s (115200 baud, 2 stop bits, see Protocol.hpp).
constexpr size_t kTxBlock = 512; // reference bridge default block_size at the radio rate

// nG post-TX RX confirmation: check promptly (dead-time target is <=150 ms),
// then retry the receive stream a few times before the watchdog takes over.
constexpr int64_t kNgRxConfirmMs = 200;
constexpr int64_t kNgRxRetryIntervalMs = 300;
constexpr int kNgRxMaxRetries = 4;

// Radio backlog after a long TX is ~0.8 s; allow it before retrying.
constexpr int64_t kFirstRecoveryWaitMs = 800;
constexpr int64_t kRetryRecoveryWaitMs = 1000;
// Keep hiding late UA replies this long after RX audio resumes.
constexpr int64_t kUaReplyGraceMs = 1000;

int64_t NowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

} // namespace

Bridge::Bridge(const Options& options)
    : options_(options)
    , verbose_(options.verbose)
    , speaker_(options.speaker)
    , audio_(rxRaw_, txIn_, txWanted_, options.rxRate)
{
    pty_.SetVerbose(options.verbose);
}

void Bridge::SetVerbose(bool enabled)
{
    pty_.SetVerbose(enabled);
    if (verbose_.exchange(enabled) != enabled) {
        Log("verbose logging: %s", enabled ? "on" : "off");
    }
}

void Bridge::SetSpeaker(bool on)
{
    if (speaker_.exchange(on) != on) {
        audioModeChanged_ = true;
        queueCv_.notify_all();
        Log("radio: speaker %s", on ? "on" : "off");
    }
}

Bridge::~Bridge()
{
    CloseRadio();
    audio_.Stop();
    shutdown_ = true;
    if (ptyThread_.joinable()) {
        ptyThread_.join();
    }
}

int Bridge::Run(const std::atomic<bool>& stop)
{
    std::string error;
    if (!pty_.Open(options_.catLink, &error)) {
        Log("cat: %s", error.c_str());
        std::lock_guard<std::mutex> lock(errorMu_);
        error_ = error;
        return 1;
    }
    Log("cat: point your CAT client (Kenwood TS-480, 115200) at %s", options_.catLink.c_str());
    ptyThread_ = std::thread(&Bridge::PtyLoop, this);

    auto nextRadioTry = Clock::now();
    auto nextAudioTry = Clock::now();
    auto nextStats = Clock::now() + 10s;
    bool audioMissingLogged = false;
    bool radioMissingLogged = false;

    while (!stop) {
        const auto now = Clock::now();

        if (serialFd_ >= 0 && radioDead_) {
            Log("radio: lost %s", serialPath_.c_str());
            CloseRadio();
            nextRadioTry = now + 1s;
        }
        if (serialFd_ < 0 && now >= nextRadioTry) {
            if (OpenRadio()) {
                radioMissingLogged = false;
            } else {
                if (!radioMissingLogged) {
                    Log("radio: waiting for the truSDX USB serial port...");
                    radioMissingLogged = true;
                }
                nextRadioTry = now + 2s;
            }
        }

        if (!audio_.Healthy() && now >= nextAudioTry) {
            audio_.Stop();
            if (audio_.Start()) {
                audioMissingLogged = false;
            } else {
                if (!audioMissingLogged) {
                    Log("audio: truSDX device not found - is truSDX.driver installed?");
                    audioMissingLogged = true;
                }
                nextAudioTry = now + 3s;
            }
        }

        audioOk_ = audio_.Healthy();
        radioOk_ = serialFd_ >= 0 && forwardToClient_;

        if (verbose_ && now >= nextStats) {
            LogStats();
            nextStats = now + 10s;
        }
        std::this_thread::sleep_for(200ms);
    }

    Log("shutting down");
    return 0;
}

BridgeStatus Bridge::Status()
{
    BridgeStatus status;
    status.radioConnected = radioOk_;
    status.audioConnected = audioOk_;
    status.transmitting = txActive_;
    const std::string fa = CachedReply("FA"); // "FA00014074000;"
    if (fa.size() == 14) {
        status.frequencyHz = std::strtoull(fa.c_str() + 2, nullptr, 10);
    }
    if (radioOk_ && initDoneMs_ > 0) {
        const bool streaming = txActive_ || NowMs() - lastAudioMs_ < 2000;
        if (!streaming && audioRejected_) {
            status.radioProblem = "firmware has no USB audio (needs 2.00t+)";
        } else if (!streaming) {
            status.radioProblem = "no audio stream from radio";
        }
    }
    std::lock_guard<std::mutex> lock(errorMu_);
    status.error = error_;
    return status;
}

void Bridge::LogStats()
{
    const uint64_t rx = rxBytes_.load();
    Log("stats: radio %s, serial in %.0f B/s, rx rate %.1f Hz, underruns %llu, tx %s",
        serialFd_ >= 0 ? "connected" : "absent", (rx - statsLastRx_) / 10.0, audio_.EstimatedRxRate(),
        (unsigned long long)audio_.Underruns(), txActive_ ? "ON" : "off");
    statsLastRx_ = rx;
}

// ---- CAT client side ------------------------------------------------------

void Bridge::PtyLoop()
{
    CatSplitter splitter;
    char buf[512];
    while (!shutdown_) {
        pollfd p = {pty_.Fd(), POLLIN, 0};
        if (poll(&p, 1, 200) <= 0) {
            continue;
        }
        const ssize_t n = pty_.Read(buf, sizeof buf);
        if (n > 0) {
            splitter.Feed(buf, size_t(n), [this](const std::string& cmd) { HandleClientCommand(cmd); });
        }
    }
}

void Bridge::HandleClientCommand(const std::string& cmd)
{
    // The reference answers ID locally to meet Hamlib's RX;ID; turnaround.
    // Every other command, including PTT, stays ordered in the writer queue.
    if (ClassifyClientCommand(cmd) == ClientAction::LocalId) {
        pty_.Write("ID020;");
        return;
    }
    Enqueue(cmd);
}

// ---- Radio side -----------------------------------------------------------

bool Bridge::OpenRadio()
{
    const std::string path = options_.port.empty() ? FindRadioPort() : options_.port;
    if (path.empty()) {
        return false;
    }
    std::string error;
    const SerialFraming framing = IsNg() ? SerialFraming::EightN1 : SerialFraming::EightN2;
    const int fd = OpenSerial(path, framing, &error);
    if (fd < 0) {
        if (error != lastOpenError_) {
            Log("radio: cannot open %s: %s", path.c_str(), error.c_str());
            lastOpenError_ = error;
        }
        return false;
    }
    lastOpenError_.clear(); // log the error again if it recurs after a disconnect

    serialFd_ = fd;
    serialPath_ = path;
    sessionStop_ = false;
    radioDead_ = false;
    forwardToClient_ = false;
    txWanted_ = false;
    txActive_ = false;
    audioRejected_ = false;
    lastAudioMs_ = 0;
    initDoneMs_ = 0;
    recoveringAudio_ = false;
    awaitRxResume_ = false;
    recoveryAudioSinceMs_ = 0;
    recoveryStartedMs_ = 0;
    uaSuppressUntilMs_ = 0;
    lastClientUaMs_ = 0;
    lastClientForwardMs_ = 0;
    lastTxEndMs_ = 0;
    recoveryFailedAtMs_ = 0;
    audioModeChanged_ = false; // InitRadio sends the current mode
    parser_.Reset();
    {
        std::lock_guard<std::mutex> lock(cacheMu_);
        cache_.clear();
    }
    {
        std::lock_guard<std::mutex> lock(queueMu_);
        queue_.clear();
    }

    Log("radio: opened %s", path.c_str());
    reader_ = std::thread(&Bridge::ReaderLoop, this);
    writer_ = std::thread(&Bridge::WriterLoop, this);
    return true;
}

void Bridge::CloseRadio()
{
    if (serialFd_ < 0) {
        return;
    }
    sessionStop_ = true;
    queueCv_.notify_all();
    if (writer_.joinable()) {
        writer_.join();
    }
    if (reader_.joinable()) {
        reader_.join();
    }
    if (!radioDead_) {
        // Unkey, stop streaming and give the speaker back.
        SendCatCommand("RX;", txActive_);
        SendCatCommand("UA0;", false);
        // Give these short shutdown commands time to leave USB before close.
        // Do not use the driver's potentially multi-second tcdrain here.
        std::this_thread::sleep_for(20ms);
    }
    // Clear before close so Enqueue never sees a closed fd as open.
    close(serialFd_.exchange(-1));
    txActive_ = false;
    forwardToClient_ = false;
}

bool Bridge::SendToRadio(const std::string& data)
{
    if (!WriteAll(serialFd_, data.data(), data.size())) {
        radioDead_ = true;
        return false;
    }
    return true;
}

void Bridge::Enqueue(const std::string& cmd)
{
    if (serialFd_ < 0) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(queueMu_);
        queue_.push_back(cmd);
    }
    queueCv_.notify_all();
}

std::string Bridge::CachedReply(const std::string& name)
{
    std::lock_guard<std::mutex> lock(cacheMu_);
    auto it = cache_.find(name);
    return it == cache_.end() ? std::string() : it->second;
}

bool Bridge::SendCatCommand(const std::string& cmd, bool transmitting)
{
    if (transmitting && ClassifyClientCommand(cmd) == ClientAction::PttOff) {
        if (IsNg()) {
            // nG unkey is normally sequenced by WriterLoop behind the paced
            // tail (`;` + client unkey + UA mode). This path is only the
            // shutdown fallback: end the stream and unkey without host sleeps.
            txWanted_ = false;
            if (!SendToRadio(";")) {
                return false;
            }
            return SendToRadio(cmd);
        }
        // A final 512-byte audio block takes 48.9 ms at 10472.7 B/s.
        // Stop capture and leave 200 ms of quiet (measured on firmware 2.00x:
        // RX; sent 10 ms after the audio is often ignored), then separate the
        // stream terminator from RX so firmware can leave its audio-input state.
        // tcflush followed by a combined ;RX; was unreliable on 2.00x;
        // tcdrain instead blocked the CH340/macOS path for ~3.3 seconds.
        txWanted_ = false;
        std::this_thread::sleep_for(200ms);
        if (!SendToRadio(";")) {
            return false;
        }
        std::this_thread::sleep_for(10ms);
        return SendToRadio(cmd);
    }
    // The reader delivers replies independently. Draining here can stall the
    // writer for seconds on macOS even after the radio has answered, leaving
    // the client's next command queued until its CAT timeout expires.
    return SendToRadio(cmd);
}

void Bridge::ReaderLoop()
{
    uint8_t buf[4096];
    while (!sessionStop_) {
        pollfd p = {serialFd_, POLLIN, 0};
        const int r = poll(&p, 1, 200);
        if (r < 0 && errno == EINTR) {
            continue;
        }
        if (r < 0 || (p.revents & (POLLHUP | POLLERR | POLLNVAL))) {
            radioDead_ = true;
            return;
        }
        if (r == 0) {
            continue;
        }
        const ssize_t n = read(serialFd_, buf, sizeof buf);
        if (n <= 0) {
            if (n < 0 && (errno == EINTR || errno == EAGAIN)) {
                continue;
            }
            radioDead_ = true;
            return;
        }
        rxBytes_ += uint64_t(n);
        parser_.Feed(
            buf, size_t(n),
            [this](const uint8_t* samples, size_t count) {
                const int64_t now = NowMs();
                lastAudioMs_.store(now, std::memory_order_relaxed);
                audioRejected_.store(false, std::memory_order_relaxed);
                const int64_t resetSince = recoveryAudioSinceMs_.load(std::memory_order_relaxed);
                if (resetSince > 0 && now >= resetSince
                    && awaitRxResume_.exchange(false, std::memory_order_relaxed)) {
                    // First RX audio after a reset: start the UA-reply grace period.
                    uaSuppressUntilMs_.store(now + kUaReplyGraceMs, std::memory_order_relaxed);
                    if (recoveryFailedAtMs_.load(std::memory_order_relaxed) > 0) {
                        const int64_t txEnd = lastTxEndMs_.load(std::memory_order_relaxed);
                        const int64_t from = txEnd > 0 ? txEnd : recoveryFailedAtMs_.load();
                        Log("radio: receive audio resumed %.1f s after %s",
                            (now - from) / 1000.0, txEnd > 0 ? "TX" : "reset failure");
                        recoveryFailedAtMs_.store(0, std::memory_order_relaxed);
                        if (txEnd > 0) lastTxEndMs_.store(0, std::memory_order_relaxed);
                    }
                }
                if (!txActive_) {
                    rxRaw_.Push(samples, count);
                }
            },
            [this](const std::string& frame) { HandleRadioFrame(frame); });
    }
}

void Bridge::HandleRadioFrame(const std::string& frame)
{
    if (!IsPlausibleCatFrame(frame)) {
        return;
    }
    // nG answers TX audio with E; per byte when streaming is off (the radio
    // keyed its microphone path). Never leak E; to CAT; abort the feed.
    if (IsNg() && frame == "E;") {
        if (verbose_) {
            Log("radio CAT <- radio E;");
        }
        if (txActive_.load(std::memory_order_relaxed)) {
            txAudioError_.store(true, std::memory_order_relaxed);
            queueCv_.notify_all();
        }
        return;
    }
    const std::string name = CommandName(frame);
    if (frame.size() > 3) {
        std::lock_guard<std::mutex> lock(cacheMu_);
        cache_[name] = frame;
    }
    if (verbose_) {
        Log("radio CAT <- radio %s", frame.c_str());
    }
    const int64_t now = NowMs();
    const bool uaReject = frame == "?;" && now - lastUaSentMs_ < 500;
    if (uaReject) {
        audioRejected_ = true;
    }
    if (!forwardToClient_) {
        return;
    }
    if (name == "UA" || frame == "?;") {
        const int64_t clientUaAt = lastClientUaMs_.load(std::memory_order_relaxed);
        const int64_t clientCmdAt = lastClientForwardMs_.load(std::memory_order_relaxed);
        const int64_t recoveryAt = recoveryStartedMs_.load(std::memory_order_relaxed);
        const bool clientUa = clientUaAt > recoveryAt && now - clientUaAt < 2000;
        const bool clientCmd = clientCmdAt > recoveryAt && now - clientCmdAt < 2000;
        const bool internalReply = recoveringAudio_.load(std::memory_order_relaxed)
            || awaitRxResume_.load(std::memory_order_relaxed)
            || now < uaSuppressUntilMs_.load(std::memory_order_relaxed)
            || uaReject;
        // nG: while keyed or in TX-to-RX confirmation, any radio UA/? is an
        // internal reply (client queries are answered from cache), never CAT.
        const bool ngInternal = IsNg()
            && (txActive_.load(std::memory_order_relaxed)
                || recoveringAudio_.load(std::memory_order_relaxed)
                || awaitRxResume_.load(std::memory_order_relaxed));
        // Hide late internal UA/? replies through RX resume + grace; a UA frame
        // is only forwarded in answer to a client UA query.
        const bool hide = name == "UA" ? (!clientUa || ngInternal)
                                       : (ngInternal || (internalReply && !clientUa && !clientCmd));
        if (hide) {
            return;
        }
    }
    pty_.Write(frame);
}

void Bridge::InitRadio()
{
    // The reference allows three seconds for boot, then sets USB and audio mode.
    // Keep the native bridge's startup unkey in front of that same initialization.
    const auto bootDeadline = Clock::now() + 3s;
    while (Clock::now() < bootDeadline && !sessionStop_ && !radioDead_) {
        std::this_thread::sleep_for(50ms);
    }
    if (sessionStop_ || radioDead_) {
        return;
    }
    SendAudioMode(";RX;MD2;");
    if (WaitForAudio(1500ms)) {
        Log("radio: audio streaming active");
    } else if (audioRejected_) {
        Log("radio: firmware rejected %s - CAT works, but audio needs truSDX firmware 2.00t+",
            AudioModeCommand());
    } else {
        Log("radio: no audio stream after %s", AudioModeCommand());
    }
    // Read initial radio status before exposing the CAT endpoint to clients.
    // These startup replies must not leak into a client's pending transaction.
    for (const char* name : {"FA", "MD", "IF"}) {
        {
            std::lock_guard<std::mutex> lock(cacheMu_);
            cache_.erase(name);
        }
        if (sessionStop_ || radioDead_ || !SendToRadio(std::string(name) + ";")) {
            return;
        }
        // The firmware can reject IF when probes are sent back to back.
        // Wait for each response before issuing the next startup query.
        const auto cacheDeadline = Clock::now() + 500ms;
        while (!sessionStop_ && !radioDead_ && Clock::now() < cacheDeadline
            && CachedReply(name).empty()) {
            std::this_thread::sleep_for(5ms);
        }
        if (CachedReply(name).empty()) {
            Log("radio: no confirmed initial %s state", name);
        }
    }
    initDoneMs_ = NowMs();
    forwardToClient_ = true;
}

void Bridge::SendAudioMode(const std::string& prefix)
{
    lastUaSentMs_ = NowMs();
    SendToRadio(prefix + AudioModeCommand());
}

bool Bridge::WaitForAudio(std::chrono::milliseconds timeout)
{
    const int64_t since = NowMs();
    const auto deadline = Clock::now() + timeout;
    while (Clock::now() < deadline && !sessionStop_ && !radioDead_) {
        if (lastAudioMs_ >= since) {
            return true;
        }
        std::this_thread::sleep_for(50ms);
    }
    return lastAudioMs_ >= since;
}

void Bridge::WriterLoop()
{
    InitRadio();

    const bool ng = IsNg();
    const double txRate = ng ? kNgRadioTxRate : kRadioTxRate;
    Resampler txResampler(kDeviceSampleRate / txRate,
        ng ? kNgTxResamplerCutoff : 0.9,
        ng ? kNgTxResamplerHalfTaps : 16);
    bool tx = false;
    bool discardFirstBlock = false;
    Clock::time_point txStart;
    size_t txAudio = 0;
    std::vector<float> scratch(4096);
    std::vector<uint8_t> txBlock(kTxBlock);
    int64_t rxSinceMs = NowMs();
    int64_t lastRecoveryMs = NowMs() - 5000;

    // nG profile state (unused in classic mode).
    TxPacer ngPacer(kNgRadioTxRate, kNgTxMaxLeadSec, kNgTxMaxWriteBytes);
    Clock::time_point ngPacerStart;
    Clock::time_point ngNextPump;
    const auto ngPumpInterval = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(double(kNgTxBlockBytes) / kNgRadioTxRate));
    bool ngEnding = false;       // paced 0x80 tail after unkey
    size_t ngPreambleRemaining = 0;
    size_t ngTailRemaining = 0;
    std::string ngUnkeyCmd;      // client's unkey command, queued after the tail
    bool ngWaitingRx = false;    // post-TX receive confirmation/retry state
    int ngRxRetries = 0;
    int64_t ngNextRxCheckMs = 0;
    uint64_t ngFillerBytes = 0;

    enum class Recovery { None, DisableAudio, EnableAudio, ReassertRx, WaitAudio };
    Recovery recovery = Recovery::None;
    int64_t recoveryDeadlineMs = 0;
    // Only an end-of-TX reset gets one immediate retry; the watchdog stays rate-limited.
    bool retryPending = false;
    bool recoveryRetry = false;
    auto beginRecovery = [&](bool alreadyUnkeyed, bool isRetry = false) {
        retryPending = false;
        recoveryRetry = isRetry;
        recoveringAudio_ = true;
        awaitRxResume_ = true;
        recoveryAudioSinceMs_.store(0, std::memory_order_relaxed);
        recoveryStartedMs_.store(NowMs(), std::memory_order_relaxed);
        recoveryFailedAtMs_.store(0, std::memory_order_relaxed);
        audioModeChanged_ = false; // every reset re-sends the current mode
        lastRecoveryMs = NowMs();
        if (!alreadyUnkeyed) SendToRadio("RX;");
        recovery = Recovery::DisableAudio;
        recoveryDeadlineMs = NowMs() + 50;
    };
    auto inReset = [&] { return recovery != Recovery::None || ngWaitingRx; };
    auto canHandleDuringRecovery = [](const std::string& cmd) {
        // Status setters (e.g. Fake It's restore FA) are handled here too.
        return cmd == "FA;" || cmd == "MD;" || cmd == "IF;" || cmd == "RX;"
            || IsStatusSetter(cmd);
    };
    auto replyFromCache = [&](const std::string& cmd) {
        std::string reply;
        {
            std::lock_guard<std::mutex> lock(cacheMu_);
            auto get = [&](const char* name) {
                auto it = cache_.find(name);
                return it == cache_.end() ? std::string() : it->second;
            };
            reply = CachedStatusReply(cmd, get("FA"), get("MD"), get("IF"), tx);
        }
        pty_.Write(reply);
    };

    auto startNgConfirm = [&](int64_t nowMs) {
        ngWaitingRx = true;
        ngRxRetries = 0;
        ngNextRxCheckMs = nowMs + kNgRxConfirmMs;
        recoveringAudio_ = true;
        awaitRxResume_ = true;
        recoveryAudioSinceMs_.store(nowMs, std::memory_order_relaxed);
        recoveryStartedMs_.store(nowMs, std::memory_order_relaxed);
        recoveryFailedAtMs_.store(0, std::memory_order_relaxed);
        audioModeChanged_ = false;
        lastRecoveryMs = nowMs;
        lastUaSentMs_ = nowMs;
        parser_.ArmNgEcho();
    };

    // Ends an nG transmission: the 0x80 tail has been queued (or the stream is
    // being aborted), so put `;` + unkey + UA mode directly behind the audio in
    // one FIFO write and start the short receive confirmation.
    auto finishNgUnkey = [&](bool aborted) {
        const std::string unkey = ngUnkeyCmd.empty() ? std::string("RX;") : ngUnkeyCmd;
        const int64_t nowMs = NowMs();
        lastUaSentMs_ = nowMs;
        if (verbose_ && aborted) {
            Log("ptt: TX audio rejected by radio - aborting stream");
        }
        if (!SendToRadio(";" + unkey + AudioModeCommand())) {
            return;
        }
        lastTxEndMs_ = nowMs;
        ngTailRemaining = 0;
        ngPreambleRemaining = 0;
        ngEnding = false;
        tx = false;
        txActive_ = false;
        txWanted_ = false;
        txIn_.Clear();
        txResampler.Reset();
        rxSinceMs = nowMs;
        startNgConfirm(nowMs);
    };

    auto sendCommand = [&](const std::string& cmd) {
        const auto action = ClassifyClientCommand(cmd);
        if (inReset()) {
            if (cmd == "RX;") {
                // RX is already satisfied; do not let redundant unkeys delay polls.
                return;
            }
            if (IsStatusSetter(cmd)) {
                // Fake It's restore setter: cache and forward now, not after reset.
                {
                    std::lock_guard<std::mutex> lock(cacheMu_);
                    cache_[CommandName(cmd)] = cmd;
                }
                lastClientForwardMs_ = NowMs();
                if (verbose_) {
                    Log("radio CAT -> radio %s (during recovery)", cmd.c_str());
                }
                SendToRadio(cmd);
                return;
            }
            replyFromCache(cmd);
            return;
        }
        if (tx && action != ClientAction::PttOff) {
            // O; makes Hamlib fail IF polling. Repeated TX must not reset capture.
            if (action != ClientAction::PttOn) replyFromCache(cmd);
            return;
        }
        const bool endingTx = tx && action == ClientAction::PttOff;
        // Hide any internal unkey error before its write can reach the reader.
        if (endingTx) recoveringAudio_ = true;
        if (action == ClientAction::Forward) {
            lastClientForwardMs_ = NowMs();
            if (cmd.compare(0, 2, "UA") == 0) {
                lastClientUaMs_ = NowMs();
            }
        }
        if (verbose_) {
            Log("radio CAT -> radio %s", cmd.c_str());
        }
        // nG unkey is deferred until the paced tail has been written: finishNgUnkey
        // emits `;` + the client's unkey + UA mode FIFO behind the audio.
        if (!(ng && endingTx)) {
            if (!SendCatCommand(cmd, tx)) {
                return;
            }
        }
        switch (action) {
        case ClientAction::PttOn:
            // Classic reference: restart capture and read/discard one 512-frame
            // block. nG instead starts with ~150 ms of 0x80 lead through the pacer.
            txIn_.Clear();
            txResampler.Reset();
            discardFirstBlock = !ng;
            audio_.TxPeak();
            lastTxEndMs_ = 0;
            txAudio = 0;
            txStart = Clock::now();
            tx = true;
            txWanted_ = true;
            txActive_ = true;
            txAudioError_.store(false, std::memory_order_relaxed);
            if (ng) {
                // The receiver stops streaming while keyed; leave RX audio mode
                // so an nG "E;" reply during TX is parsed as a CAT frame. Audio
                // resumes on the "US" header after unkey.
                parser_.Reset();
                ngPacer.Reset();
                ngPacerStart = txStart;
                ngNextPump = txStart;
                ngPreambleRemaining = kNgTxPreambleBytes;
                ngTailRemaining = 0;
                ngEnding = false;
                ngUnkeyCmd.clear();
                ngFillerBytes = 0;
            }
            Log("ptt: TX");
            break;
        case ClientAction::PttOff: {
            const bool wasTx = tx;
            const double keyed = wasTx
                ? std::chrono::duration<double>(Clock::now() - txStart).count() : 0.0;
            tx = false;
            txWanted_ = false;
            txActive_ = false;
            txIn_.Clear();
            txResampler.Reset();
            rxSinceMs = NowMs();
            if (wasTx) {
                lastTxEndMs_ = NowMs();
                // Log only an actual TX handoff, never stale values on RX while idle.
                Log("ptt: RX (keyed %.1f s: sent %.1f s audio, link %.0f B/s of %.0f, app peak %.2f)",
                    keyed, txAudio / txRate,
                    keyed > 0 ? txAudio / keyed : 0.0, txRate, audio_.TxPeak());
                if (ng && verbose_ && ngFillerBytes > 0) {
                    Log("ptt: nG pacer sent %llu silence bytes for capture underrun",
                        (unsigned long long)ngFillerBytes);
                }
            }
            txAudio = 0;
            if (endingTx) {
                if (ng) {
                    // nG: keep the rate credit and append ~60 ms of 0x80 before
                    // queueing `;` + unkey + UA mode FIFO behind the audio.
                    ngEnding = true;
                    ngUnkeyCmd = cmd;
                    ngPreambleRemaining = 0;
                    ngTailRemaining = kNgTxTailBytes;
                } else {
                    Log("radio: TX ended - resetting serial audio immediately");
                    beginRecovery(true);
                    retryPending = true;
                }
            }
            break;
        }
        case ClientAction::Forward:
            if (IsStatusSetter(cmd)) {
                // The radio adopts FA/MD setters without a reply; TX polls use the cache.
                std::lock_guard<std::mutex> lock(cacheMu_);
                cache_[CommandName(cmd)] = cmd;
            }
            break;
        case ClientAction::LocalId:
            break;
        }
    };

    while (!sessionStop_ && !radioDead_) {
        // Like handle_cat(), process one complete command before each audio block.
        // During the nG tail nothing may interleave between audio and `;RX;UA2;`.
        std::string cmd;
        if (!ngEnding) {
            std::lock_guard<std::mutex> lock(queueMu_);
            // Preserve command order: setters and another TX wait for the reset.
            if (!queue_.empty() && (!inReset()
                    || canHandleDuringRecovery(queue_.front()))) {
                cmd = queue_.front();
                queue_.pop_front();
            }
        }
        if (!cmd.empty()) {
            sendCommand(cmd);
        }
        if (radioDead_) {
            break;
        }

        if (ngEnding) {
            // Drain the paced 0x80 tail; then append the unkey FIFO.
            if (txAudioError_.exchange(false, std::memory_order_relaxed)) {
                finishNgUnkey(true);
                continue;
            }
            const auto now = Clock::now();
            if (now >= ngNextPump) {
                const double elapsed = std::chrono::duration<double>(now - ngPacerStart).count();
                const size_t want = ngPacer.Take(elapsed, ngTailRemaining);
                if (want > 0) {
                    std::fill(txBlock.begin(), txBlock.begin() + want, 0x80);
                    if (!WriteAll(serialFd_, txBlock.data(), want)) {
                        radioDead_ = true;
                        break;
                    }
                    ngTailRemaining -= want;
                    txBytes_ += want;
                }
                ngNextPump += ngPumpInterval;
                if (ngTailRemaining == 0) {
                    finishNgUnkey(false);
                    continue;
                }
            }
            const auto waitUntil = ngNextPump;
            if (Clock::now() < waitUntil) {
                std::unique_lock<std::mutex> lock(queueMu_);
                queueCv_.wait_until(lock, waitUntil, [&] {
                    return sessionStop_ || radioDead_
                        || txAudioError_.load(std::memory_order_relaxed);
                });
            }
            continue;
        }

        if (!tx) {
            const int64_t nowMs = NowMs();
            if (recovery == Recovery::None && !ngWaitingRx && audioModeChanged_) {
                Log("radio: applying speaker mode %s - resetting serial audio", AudioModeCommand());
                if (ng) {
                    // nG: no UA0/200 ms/50 ms cycle; re-assert the streaming mode
                    // directly and confirm quickly.
                    startNgConfirm(nowMs);
                    SendToRadio(AudioModeCommand());
                } else {
                    beginRecovery(false);
                }
            }
            if (recovery == Recovery::None && !ngWaitingRx && lastAudioMs_ > 0
                && nowMs - lastAudioMs_ > 2000
                && nowMs - rxSinceMs > 1000 && nowMs - lastRecoveryMs > 5000) {
                Log("radio: no receive audio for %.0f s - resetting serial audio",
                    (nowMs - lastAudioMs_) / 1000.0);
                if (ng) {
                    // Watchdog fallback for nG: re-assert RX + streaming without
                    // the classic UA0 cycle; confirmation retries handle the rest.
                    startNgConfirm(nowMs);
                    SendToRadio(std::string("RX;") + AudioModeCommand());
                } else {
                    beginRecovery(false);
                }
            }
            // Advance reset deadlines without sleeping through CAT status polls.
            // All serial writes stay here, so a queued TX cannot interrupt reset.
            if (recovery != Recovery::None && nowMs >= recoveryDeadlineMs) {
                switch (recovery) {
                case Recovery::DisableAudio:
                    lastUaSentMs_ = NowMs();
                    SendToRadio("UA0;");
                    recovery = Recovery::EnableAudio;
                    recoveryDeadlineMs = NowMs() + 200;
                    break;
                case Recovery::EnableAudio:
                    SendAudioMode();
                    recovery = Recovery::ReassertRx;
                    recoveryDeadlineMs = NowMs() + 50;
                    break;
                case Recovery::ReassertRx:
                    recoveryAudioSinceMs_.store(NowMs(), std::memory_order_relaxed);
                    SendToRadio("RX;");
                    recovery = Recovery::WaitAudio;
                    recoveryDeadlineMs = NowMs()
                        + (recoveryRetry ? kRetryRecoveryWaitMs : kFirstRecoveryWaitMs);
                    break;
                case Recovery::WaitAudio:
                case Recovery::None:
                    break;
                }
            }
            if (recovery == Recovery::WaitAudio) {
                const bool resumed = lastAudioMs_ >= recoveryAudioSinceMs_.load();
                if (resumed || NowMs() >= recoveryDeadlineMs) {
                    Log(resumed ? "radio: receive audio recovered"
                                : "radio: serial audio reset did not restore samples");
                    recovery = Recovery::None;
                    const bool retry = !resumed && retryPending;
                    retryPending = false;
                    if (retry) {
                        // Keep hiding UA replies: the retry follows without a gap.
                        Log("radio: retrying serial audio reset");
                        beginRecovery(false, true);
                    } else {
                        recoveringAudio_ = false;
                        if (!resumed) {
                            // Keep UA replies hidden until RX audio resumes.
                            recoveryFailedAtMs_.store(NowMs(), std::memory_order_relaxed);
                        }
                    }
                }
            }
            if (ng && ngWaitingRx) {
                // Prompt post-TX confirmation: audio resumed, or retry the
                // receive stream quickly before the existing watchdog.
                const bool resumed = lastAudioMs_ >= recoveryAudioSinceMs_.load();
                if (resumed) {
                    ngWaitingRx = false;
                    recoveringAudio_ = false;
                    awaitRxResume_ = false;
                    ngRxRetries = 0;
                } else if (nowMs >= ngNextRxCheckMs) {
                    if (ngRxRetries < kNgRxMaxRetries) {
                        ++ngRxRetries;
                        lastUaSentMs_ = nowMs;
                        parser_.ArmNgEcho();
                        recoveringAudio_ = true;
                        awaitRxResume_ = true;
                        // First retry just re-asserts the streaming mode (UA2;/UA1;);
                        // later retries also re-send RX; in case the radio stayed keyed.
                        const std::string retry = ngRxRetries == 1
                            ? std::string(AudioModeCommand())
                            : std::string("RX;") + AudioModeCommand();
                        if (verbose_) {
                            Log("radio: re-asserting receive stream (attempt %d)", ngRxRetries);
                        }
                        SendToRadio(retry);
                        ngNextRxCheckMs = nowMs + kNgRxRetryIntervalMs;
                    } else {
                        Log("radio: receive audio did not resume after TX retries");
                        ngWaitingRx = false;
                        recoveringAudio_ = false;
                        recoveryFailedAtMs_.store(nowMs, std::memory_order_relaxed);
                        // Keep awaitRxResume_ set: late UA replies stay hidden
                        // until receive audio actually resumes (PR#3 behavior).
                    }
                }
            }
            std::unique_lock<std::mutex> lock(queueMu_);
            queueCv_.wait_for(lock, 1ms, [&] {
                return sessionStop_ || (!queue_.empty() && (!inReset()
                    || canHandleDuringRecovery(queue_.front())));
            });
            continue;
        }

        if (Clock::now() - txStart > std::chrono::seconds(options_.txTimeoutSec)) {
            Log("ptt: transmit timeout (%d s) - forcing RX", options_.txTimeoutSec);
            sendCommand("RX;");
            continue;
        }

        if (ng) {
            if (txAudioError_.exchange(false, std::memory_order_relaxed)) {
                // Streaming is off: the radio answered E; per audio byte. Abort
                // the feed and end the stream/unkey immediately (no tail).
                Log("ptt: radio rejected TX audio (E;) - aborting");
                txWanted_ = false;
                txIn_.Clear();
                txResampler.Reset();
                ngUnkeyCmd = "RX;";
                finishNgUnkey(true);
                continue;
            }
            size_t n;
            while ((n = txIn_.Pop(scratch.data(), scratch.size())) > 0) {
                for (size_t i = 0; i < n; ++i) {
                    txResampler.Push(scratch[i] * options_.txGain);
                }
            }
            const auto now = Clock::now();
            if (now >= ngNextPump) {
                const double elapsed = std::chrono::duration<double>(now - ngPacerStart).count();
                const size_t want = ngPacer.Take(elapsed, kNgTxMaxWriteBytes);
                if (want > 0) {
                    size_t filled = 0;
                    if (ngPreambleRemaining > 0) {
                        const size_t k = std::min(want, ngPreambleRemaining);
                        std::fill(txBlock.begin(), txBlock.begin() + k, 0x80);
                        filled += k;
                        ngPreambleRemaining -= k;
                    }
                    while (filled < want) {
                        float y;
                        if (txResampler.Pop(&y)) {
                            txBlock[filled++] = FloatToU8(y);
                        } else {
                            // Capture jitter / short app buffer: keep the slot
                            // stream alive with silence rather than starving the ring.
                            txBlock[filled++] = 0x80;
                            ++ngFillerBytes;
                        }
                    }
                    if (!WriteAll(serialFd_, txBlock.data(), want)) {
                        radioDead_ = true;
                        break;
                    }
                    txAudio += want;
                    txBytes_ += want;
                }
                ngNextPump += ngPumpInterval;
            }
            const auto nowWait = Clock::now();
            if (nowWait < ngNextPump) {
                std::unique_lock<std::mutex> lock(queueMu_);
                queueCv_.wait_until(lock, ngNextPump, [&] {
                    return sessionStop_ || radioDead_ || !queue_.empty()
                        || txAudioError_.load(std::memory_order_relaxed);
                });
            } else {
                std::this_thread::yield();
            }
            continue;
        }

        size_t n;
        while ((n = txIn_.Pop(scratch.data(), scratch.size())) > 0) {
            for (size_t i = 0; i < n; ++i) {
                txResampler.Push(scratch[i] * options_.txGain);
            }
        }
        if (txResampler.Available() < kTxBlock) {
            std::unique_lock<std::mutex> lock(queueMu_);
            queueCv_.wait_for(lock, 1ms, [&] { return !queue_.empty() || sessionStop_; });
            continue;
        }
        for (size_t i = 0; i < kTxBlock; ++i) {
            float y;
            txResampler.Pop(&y);
            txBlock[i] = FloatToU8(y);
        }
        if (discardFirstBlock) {
            discardFirstBlock = false;
            continue;
        }
        // Capture at 11520 Hz paces the reference. Here the 48 kHz device feeds
        // a resampler at that rate; write each available block, without filler.
        if (!WriteAll(serialFd_, txBlock.data(), txBlock.size())) {
            radioDead_ = true;
            break;
        }
        txAudio += txBlock.size();
        txBytes_ += txBlock.size();
    }

    if (ng) {
        if ((tx || ngEnding) && !radioDead_) {
            const std::string unkey = (ngEnding && !ngUnkeyCmd.empty())
                ? ngUnkeyCmd : std::string("RX;");
            SendToRadio(";");
            SendToRadio(unkey);
        }
    } else if (tx && !radioDead_) {
        SendCatCommand("RX;", true);
    }
    txWanted_ = false;
    txActive_ = false;
    recoveringAudio_ = false;
    awaitRxResume_ = false;
    recoveryFailedAtMs_ = 0;
}

} // namespace trusdx
