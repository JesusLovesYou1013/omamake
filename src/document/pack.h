#pragma once
// Packing the big texts a design keeps and saves (each body's solid, imported meshes and files), 2026-11-26.
//
// zstd with long-range matching, the look-back sized to the data (up to 128 MB): a body's bytes repeat at long
// distances (the 22 shafts of a threaded plate are the same faces 22 times), which zlib's 32 KB look-back (qCompress,
// before) never sees. 22-shaft plate, Heavy's exact solid: 12.06 MB raw, zlib 9.41 MB, this 0.24 MB in 16 ms.
// Lossless: unpackBytes gives back the very bytes packed.
//
// unpackBytes reads both: zstd's frames start with its magic number (28 B5 2F FD); qCompress's start with the size as
// 4 big-endian bytes, which would need a 683 MB text to look the same. So designs and recovery files written before
// still open; anything written from now on is zstd.

#include <QByteArray>

namespace omamake {

QByteArray packBytes(const QByteArray &bytes);
QByteArray unpackBytes(const QByteArray &packed);   // empty if the bytes are neither (or damaged)

}   // namespace omamake
