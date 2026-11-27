#include "pack.h"

#include <zstd.h>

#include <algorithm>

namespace omamake {

namespace {
constexpr unsigned char kZstdMagic[4] = {0x28, 0xB5, 0x2F, 0xFD};

bool isZstd(const QByteArray &b) {
    return b.size() >= 4 && std::equal(kZstdMagic, kZstdMagic + 4, reinterpret_cast<const unsigned char *>(b.constData()));
}
}   // namespace

QByteArray packBytes(const QByteArray &bytes) {
    ZSTD_CCtx *cctx = ZSTD_createCCtx();
    if (!cctx)
        return {};
    // The look-back: the whole text up to 128 MB (2^27), never more than the text needs (less memory for small ones).
    int windowLog = 10;
    while (windowLog < 27 && (qint64(1) << windowLog) < bytes.size())
        ++windowLog;
    ZSTD_CCtx_setParameter(cctx, ZSTD_c_compressionLevel, 3);
    ZSTD_CCtx_setParameter(cctx, ZSTD_c_enableLongDistanceMatching, 1);
    ZSTD_CCtx_setParameter(cctx, ZSTD_c_windowLog, windowLog);
    ZSTD_CCtx_setParameter(cctx, ZSTD_c_checksumFlag, 1);   // a damaged file is noticed, not read as other bytes
    QByteArray out(qsizetype(ZSTD_compressBound(std::size_t(bytes.size()))), Qt::Uninitialized);
    const std::size_t n = ZSTD_compress2(cctx, out.data(), std::size_t(out.size()), bytes.constData(), std::size_t(bytes.size()));
    ZSTD_freeCCtx(cctx);
    if (ZSTD_isError(n))
        return {};
    out.truncate(qsizetype(n));
    return out;
}

QByteArray unpackBytes(const QByteArray &packed) {
    if (!isZstd(packed))
        return qUncompress(packed);   // written before 2026-11-26 (zlib)
    const unsigned long long size = ZSTD_getFrameContentSize(packed.constData(), std::size_t(packed.size()));
    if (size == ZSTD_CONTENTSIZE_ERROR || size == ZSTD_CONTENTSIZE_UNKNOWN || size > (1ull << 34))
        return {};
    ZSTD_DCtx *dctx = ZSTD_createDCtx();
    if (!dctx)
        return {};
    ZSTD_DCtx_setParameter(dctx, ZSTD_d_windowLogMax, 27);   // what packBytes writes at most
    QByteArray out(qsizetype(size), Qt::Uninitialized);
    const std::size_t n = ZSTD_decompressDCtx(dctx, out.data(), std::size_t(out.size()), packed.constData(), std::size_t(packed.size()));
    ZSTD_freeDCtx(dctx);
    if (ZSTD_isError(n) || n != size)
        return {};
    return out;
}

}   // namespace omamake
