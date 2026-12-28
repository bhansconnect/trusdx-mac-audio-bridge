#pragma once

#include <algorithm>
#include <cstddef>

namespace trusdx {

// Rate-credit pacer for the nG transmit stream.
//
// The radio consumes bytes at a fixed slot rate. To keep the wire lead bounded
// (so the radio's ring never fills or drains) the host may only write while the
// bytes written ahead of the radio stay within `maxLeadSec`. `Take` meters the
// credit before a write rather than sleeping after an oversized block.
//
// Time is supplied by the caller (`elapsedSec` since the first TX byte), which
// keeps the pacing rule deterministic and unit-testable; Bridge feeds it
// steady_clock time and TxPacer itself has no timers.
class TxPacer {
public:
    TxPacer(double rateBytesPerSec, double maxLeadSec, size_t maxChunkBytes)
        : rate_(rateBytesPerSec)
        , maxLeadBytes_(maxLeadSec * rateBytesPerSec)
        , maxChunk_(maxChunkBytes)
    {
    }

    void Reset() { written_ = 0; }

    // Bytes written ahead of what the radio has consumed by `elapsedSec`.
    double Lead(double elapsedSec) const
    {
        const double consumed = elapsedSec > 0.0 ? elapsedSec * rate_ : 0.0;
        return std::max(0.0, double(written_) - consumed);
    }

    // Bytes that may be written now without exceeding the lead cap.
    size_t Credit(double elapsedSec) const
    {
        const double room = maxLeadBytes_ - Lead(elapsedSec);
        return room > 0.0 ? size_t(room) : 0;
    }

    // Returns the number of bytes to write now (at most maxChunkBytes, at most
    // `limit`, and at most the current rate credit) and records them. Zero means
    // hold off.
    size_t Take(double elapsedSec, size_t limit)
    {
        const size_t bytes = std::min({Credit(elapsedSec), maxChunk_, limit});
        written_ += bytes;
        return bytes;
    }

    // Accounts for bytes that were written outside Take (e.g. commands are not
    // paced, but a caller may need to record filler).
    void OnWrite(size_t bytes) { written_ += bytes; }

    size_t Written() const { return written_; }
    double Rate() const { return rate_; }
    double MaxLeadBytes() const { return maxLeadBytes_; }
    size_t MaxChunk() const { return maxChunk_; }

private:
    double rate_;
    double maxLeadBytes_;
    size_t maxChunk_;
    size_t written_ = 0;
};

} // namespace trusdx
