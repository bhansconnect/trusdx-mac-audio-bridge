#pragma once

// truSDX CAT protocol pieces that don't touch hardware.
//
// The radio speaks Kenwood TS-480 CAT at 115200 baud plus an audio extension
// (https://dl2man.de/5-trusdx-details/):
//   UA0; / UA1; / UA2;  audio streaming off / on with speaker / on, speaker muted
//   US<u8 samples>;     receive audio, 8-bit unsigned, ~7.8 kHz
//   TX0; <samples>      transmit, host streams 8-bit audio, one sample per byte
//   ;RX;                end the stream and return to receive
// A ';' inside the audio would end the stream, so samples never use 0x3B.
//
// Two firmware profiles, explicitly selected (there is no reliable CAT firmware
// version query):
//   classic (2.00x, default): the radio plays each transmit sample when its byte
//     arrives, up to 11520 Hz; 11520 B/s is 100% of 115200 8N1 and long TX drops
//     bytes (including RX;). Two stop bits leave 11 bits per byte, spacing
//     samples at 10472.7 Hz with ~9% idle time; resampling to that rate keeps
//     pitch unchanged.
//   ng (nG0.256+ §9 contract): 115200 8N1, radio consumes one byte per
//     20 MHz/(64*65) = 4807.69 Hz hardware slot; feed 4808 B/s (one byte above
//     the slot rate so the 256-byte ring tends to fill rather than run dry),
//     band-limited below 2404 Hz, in 10-20 ms blocks with ~40 ms wire lead,
//     ~150 ms 0x80 preamble, ~60 ms 0x80 tail, then `;RX;UA2;` FIFO.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>

namespace trusdx {

enum class Firmware {
    Classic,
    Ng,
};

constexpr double kRadioBaud = 115200.0;
constexpr int kRadioBitsPerByte = 11; // 8 data + 2 stop bits (CSTOPB on the radio port)
constexpr double kRadioTxRate = kRadioBaud / kRadioBitsPerByte; // 10472.7 Hz
constexpr double kRadioRxRateNominal = 7812.5;

// nG hardware TX slot: 20 MHz / (64 * 65) = 4807.6923 B/s. The vendor recipe
// specifies 4808 B/s host pacing for the 8N1 nG profile.
constexpr double kNgHardwareSlotRate = 20'000'000.0 / (64.0 * 65.0);
constexpr double kNgRadioTxRate = 4808.0;

// nG TX resampler: 48 kHz -> 4808 Hz. Practical flat passband to ~2.1 kHz
// (-1.1 dB at 2.17 kHz); >90 dB down by 2500 Hz with the Kaiser-windowed sinc,
// so everything above the 2404 Hz output Nyquist is removed before decimation.
constexpr double kNgTxResamplerCutoff = 0.92;
constexpr int kNgTxResamplerHalfTaps = 64;

// nG TX pacing/framing recipe (vendor guide §9).
constexpr size_t kNgTxBlockBytes = 48;      // 10 ms at 4808 B/s
constexpr size_t kNgTxMaxWriteBytes = 96;   // at most 20 ms written per pump
constexpr double kNgTxMaxLeadSec = 0.040;   // cap audio queued ahead of the radio
constexpr size_t kNgTxPreambleBytes = 720;  // ~150 ms of 0x80 (15 blocks)
constexpr size_t kNgTxTailBytes = 288;      // ~60 ms of 0x80 (6 blocks)

inline float U8ToFloat(uint8_t v)
{
    return (int(v) - 128) / 128.0f;
}

inline uint8_t FloatToU8(float x)
{
    // Reference: capture signed 16-bit PCM, then 128 + sample // 256.
    const float pcm = std::fmax(-32768.0f, std::fmin(32767.0f, x * 32768.0f));
    const long v = long(std::floor(std::trunc(pcm) / 256.0f)) + 128;
    return v == ';' ? uint8_t(':') : uint8_t(v);
}

// Splits bytes from the radio into CAT reply frames and receive-audio samples.
class RadioStreamParser {
public:
    template <typename OnAudio, typename OnFrame>
    void Feed(const uint8_t* p, size_t n, OnAudio&& onAudio, OnFrame&& onFrame)
    {
        size_t i = 0;
        while (i < n) {
            if (audio_) {
                if (echoPending_) {
                    while (i < n && audio_ && echoPending_) {
                        AudioByte(p[i++], onAudio);
                    }
                    continue;
                }
                size_t j = i;
                while (j < n && p[j] != ';') {
                    ++j;
                }
                if (j > i) {
                    onAudio(p + i, j - i);
                }
                if (j < n) {
                    audio_ = false; // ';' closes the stream
                    ++j;
                }
                i = j;
                continue;
            }

            const char c = char(p[i++]);
            if (c == ';') {
                if (!frame_.empty()) {
                    const std::string f = frame_ + ';';
                    frame_.clear();
                    if (echoPending_ && (f == "UA0;" || f == "UA1;" || f == "UA2;")) {
                        echoPending_ = false; // post-TX echo before the audio stream
                        echoHold_.clear();
                    } else {
                        onFrame(f);
                    }
                } else {
                    frame_.clear();
                }
            } else {
                frame_.push_back(c);
                if (frame_ == "US") {
                    audio_ = true;
                    frame_.clear();
                } else if (frame_.size() > kMaxFrame) {
                    frame_.clear(); // audio we joined mid-stream, or line noise
                }
            }
        }
    }

    // nG can echo UA1;/UA2; after TX either before US or in the middle of the
    // resumed audio stream. For `windowBytes` raw audio bytes after unkey, hold
    // back bytes that continue a UA echo and swallow the echo without ending
    // the audio segment. Mismatched held bytes are emitted unchanged as audio.
    void ArmNgEcho(size_t windowBytes = 12000)
    {
        echoPending_ = true;
        echoLeft_ = windowBytes;
        echoHold_.clear();
    }

    void Reset()
    {
        audio_ = false;
        frame_.clear();
        echoPending_ = false;
        echoLeft_ = 0;
        echoHold_.clear();
    }

private:
    static constexpr size_t kMaxFrame = 64;

    template <typename OnAudio>
    static void EmitAudio(const char* bytes, size_t count, OnAudio&& onAudio)
    {
        if (count == 0) {
            return;
        }
        if (count == 1) {
            const uint8_t b = uint8_t(bytes[0]);
            onAudio(&b, 1);
        } else {
            const auto* p = reinterpret_cast<const uint8_t*>(bytes);
            onAudio(p, count);
        }
    }

    template <typename OnAudio>
    void FlushEchoHold(OnAudio&& onAudio)
    {
        if (!echoHold_.empty()) {
            EmitAudio(echoHold_.data(), echoHold_.size(), onAudio);
            echoHold_.clear();
        }
    }

    template <typename OnAudio>
    void AudioByte(uint8_t b, OnAudio&& onAudio)
    {
        if (echoLeft_ > 0) {
            --echoLeft_;
        }
        if (echoPending_ && echoLeft_ == 0) {
            FlushEchoHold(onAudio);
            echoPending_ = false;
        }
        if (echoPending_) {
            if (echoHold_.empty()) {
                if (b == 'U') {
                    echoHold_.push_back(char(b));
                    return;
                }
            } else {
                const std::string next = echoHold_ + char(b);
                if (next == "UA0;" || next == "UA1;" || next == "UA2;") {
                    echoHold_.clear();
                    echoPending_ = false; // one echo expected; audio mode continues
                    return;
                }
                if (next == "U" || next == "UA" || next == "UA0" || next == "UA1"
                    || next == "UA2") {
                    echoHold_ = next;
                    return;
                }
                FlushEchoHold(onAudio);
                // A mismatched byte is ordinary audio/stream data.
            }
        }
        if (b == ';') {
            audio_ = false; // ';' closes the stream
        } else {
            EmitAudio(reinterpret_cast<const char*>(&b), 1, onAudio);
        }
    }

    bool audio_ = false;
    std::string frame_;
    bool echoPending_ = false;
    size_t echoLeft_ = 0;
    std::string echoHold_;
};

// Splits the byte stream from the CAT client into ';'-terminated commands.
class CatSplitter {
public:
    template <typename OnCommand>
    void Feed(const char* p, size_t n, OnCommand&& onCommand)
    {
        for (size_t i = 0; i < n; ++i) {
            const char c = p[i];
            if (c == '\r' || c == '\n') {
                continue;
            }
            buf_.push_back(c);
            if (c == ';') {
                if (buf_.size() > 1) {
                    onCommand(buf_);
                }
                buf_.clear();
            } else if (buf_.size() > 256) {
                buf_.clear();
            }
        }
    }

private:
    std::string buf_;
};

enum class ClientAction {
    Forward,
    PttOn,
    PttOff,
    LocalId,
};

// What to do with a command from the CAT client.
ClientAction ClassifyClientCommand(const std::string& cmd);

// Two-letter command name ("FA" for "FA00014074000;").
std::string CommandName(const std::string& frame);

// Rejects frames that are really stray audio bytes.
bool IsPlausibleCatFrame(const std::string& frame);

// True for a well-formed frequency/mode setter whose value the radio adopts silently.
bool IsStatusSetter(const std::string& cmd);

// Status from confirmed RX state, with the bridge's commanded PTT.
// Unsupported commands and missing state return ?; without touching serial audio.
std::string CachedStatusReply(const std::string& cmd, const std::string& frequency,
    const std::string& mode, const std::string& info, bool transmitting);

} // namespace trusdx
