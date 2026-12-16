// Memory stop, carried on (owner, 2026-11-21): when the memory guard stops a tool's work, the window says how much
// memory OmaMake itself is using and how much of it is only kept for later (Undo, Redo, the Timeline's earlier
// designs), and OK moves that to disk: each such solid written to a file and let go of, read back by itself the
// moment anything asks for it (the engine's BodyStore), its drawn mesh the same (bodyMesh). Nothing is lost.
// Every memory stop also writes what OmaMake holds to the log (logMemory).

#include "document/document.h"
#include "document/recovery.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QStandardPaths>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <malloc.h>
#include <set>
#include <unistd.h>

namespace {

long statusKb(const char *key) {
    std::FILE *f = std::fopen("/proc/self/status", "r");
    if (!f)
        return 0;
    char line[256];
    long kb = 0;
    const std::size_t n = std::strlen(key);
    while (std::fgets(line, sizeof line, f))
        if (!std::strncmp(line, key, n))
            kb = std::atol(line + n);
    std::fclose(f);
    return kb;
}

std::size_t meshBytes(const omamake::Mesh &m) {
    std::size_t b = (m.positions.capacity() + m.normals.capacity() + m.edgeLines.capacity() + m.points.capacity()) * sizeof(float)
                    + (m.indices.capacity() + m.triangleFace.capacity()) * sizeof(std::uint32_t);
    for (const auto &e : m.edges)
        b += e.capacity() * sizeof(float) + sizeof(e);
    return b;
}

template <class T> void put(std::ofstream &out, const std::vector<T> &v) {
    const std::uint64_t n = v.size();
    out.write(reinterpret_cast<const char *>(&n), sizeof n);
    out.write(reinterpret_cast<const char *>(v.data()), std::streamsize(n * sizeof(T)));
}
template <class T> bool get(std::ifstream &in, std::vector<T> &v) {
    std::uint64_t n = 0;
    if (!in.read(reinterpret_cast<char *>(&n), sizeof n) || n > (std::uint64_t(1) << 34))
        return false;
    v.resize(std::size_t(n));
    return bool(in.read(reinterpret_cast<char *>(v.data()), std::streamsize(n * sizeof(T))));
}

bool writeMesh(const omamake::Mesh &m, const QString &path) {
    std::ofstream out(path.toStdString(), std::ios::binary | std::ios::trunc);
    put(out, m.positions);
    put(out, m.normals);
    put(out, m.indices);
    put(out, m.edgeLines);
    out.write(reinterpret_cast<const char *>(m.min), sizeof m.min);
    out.write(reinterpret_cast<const char *>(m.max), sizeof m.max);
    out.write(reinterpret_cast<const char *>(&m.faceCount), sizeof m.faceCount);
    put(out, m.triangleFace);
    const std::uint64_t edges = m.edges.size();
    out.write(reinterpret_cast<const char *>(&edges), sizeof edges);
    for (const auto &e : m.edges)
        put(out, e);
    put(out, m.points);
    return bool(out);
}

bool readMesh(omamake::Mesh &m, const QString &path) {
    std::ifstream in(path.toStdString(), std::ios::binary);
    std::uint64_t edges = 0;
    if (!get(in, m.positions) || !get(in, m.normals) || !get(in, m.indices) || !get(in, m.edgeLines)
        || !in.read(reinterpret_cast<char *>(m.min), sizeof m.min) || !in.read(reinterpret_cast<char *>(m.max), sizeof m.max)
        || !in.read(reinterpret_cast<char *>(&m.faceCount), sizeof m.faceCount) || !get(in, m.triangleFace)
        || !in.read(reinterpret_cast<char *>(&edges), sizeof edges) || edges > (std::uint64_t(1) << 30))
        return false;
    m.edges.resize(std::size_t(edges));
    for (auto &e : m.edges)
        if (!get(in, e))
            return false;
    return get(in, m.points);
}

} // namespace

// This window's folder for solids and meshes moved to disk; emptied when it closes (and at start, any left by a
// window that's gone).
QString Document::diskFolder() const {
    QString cache = qEnvironmentVariable("XDG_CACHE_HOME");
    if (cache.isEmpty())
        cache = QDir::home().filePath(QStringLiteral(".cache"));
    return QDir(cache).filePath(QStringLiteral("omamake/kept-on-disk/window-%1").arg(QCoreApplication::applicationPid()));
}

void Document::clearDiskFolders() {
    QString cache = qEnvironmentVariable("XDG_CACHE_HOME");
    if (cache.isEmpty())
        cache = QDir::home().filePath(QStringLiteral(".cache"));
    QDir all(QDir(cache).filePath(QStringLiteral("omamake/kept-on-disk")));
    for (const QString &name : all.entryList(QDir::Dirs | QDir::NoDotAndDotDot)) {
        const int pid = name.mid(7).toInt();
        if (pid == QCoreApplication::applicationPid() || !QFile::exists(QStringLiteral("/proc/%1").arg(pid)))
            QDir(all.filePath(name)).removeRecursively();
    }
}

// Every solid the document keeps for later and doesn't show now: what Undo, Redo, the Timeline's marker and its
// earlier designs (an opened file's) bring back.
std::set<int> Document::keptForLater() const {
    std::set<int> kept;
    const auto fromRedo = [&kept](const Redo &r) {
        for (const auto &[id, named] : r.bodies)
            kept.insert(id);
        for (const omamake::BodyId b : r.parked)
            kept.insert(int(b));
        for (const auto &[token, pairs] : r.extrudeKeep)
            for (const auto &[was, now] : pairs) {
                kept.insert(was);
                kept.insert(now);
            }
        for (const Fitted &f : r.beforeFit)
            kept.insert(int(f.body));
    };
    for (const auto *list : {&m_redo, &m_future})
        for (const Redo &r : *list)
            fromRedo(r);
    for (const auto *list : {&m_editUndo, &m_editRedo})
        for (const EditUndo &e : *list) {
            for (const Redo &r : e.future)
                fromRedo(r);
            for (const auto &[count, b] : e.built)
                for (const auto &[id, named] : b.bodies)
                    kept.insert(id);
        }
    for (const auto &[token, pairs] : m_extrudeKeep)
        for (const auto &[was, now] : pairs) {
            kept.insert(was);
            kept.insert(now);
        }
    for (const Fitted &f : m_beforeFit)
        kept.insert(int(f.body));
    for (const auto &[count, b] : m_built)
        for (const auto &[id, named] : b.bodies)
            kept.insert(id);
    for (const auto &[id, named] : m_bodies)
        kept.erase(id);
    kept.erase(0);
    for (auto k = kept.begin(); k != kept.end();)   // already on disk
        k = m_engine->bodyOnDisk(omamake::BodyId(*k)) ? kept.erase(k) : std::next(k);
    return kept;
}

// What OmaMake holds, to the log (every memory stop; the owner's report, 2026-11-21).
void Document::logMemory(const QString &why) const {
    std::size_t shownMesh = 0, keptMesh = 0, frames = 0;
    const std::set<int> kept = keptForLater();
    for (const auto &[id, mesh] : m_meshCache)
        (m_bodies.count(id) ? shownMesh : keptMesh) += meshBytes(mesh);
    for (const auto &[i, f] : m_rewindFrames)
        frames += meshBytes(f.model);
    std::fprintf(stderr,
                 "memory report (%s): OmaMake %ld MB in memory (%ld MB its own data, %ld MB files mapped), %ld MB swapped; "
                 "solids %zu in memory, %zu on disk; shown bodies %zu (meshes %.0f MB), drawn model %.0f MB; "
                 "kept for later %zu solid(s) (meshes %.0f MB); Timeline frames %zu (%.0f MB); earlier designs %zu; "
                 "Undo %zu, Redo %zu, behind the marker %zu, Timeline edits %zu\n",
                 why.toLocal8Bit().constData(), statusKb("VmRSS:") / 1024, statusKb("RssAnon:") / 1024, statusKb("RssFile:") / 1024,
                 statusKb("VmSwap:") / 1024, m_engine->bodiesHeld(), m_engine->bodiesOnDisk(), m_bodies.size(), shownMesh / 1048576.0,
                 meshBytes(m_mesh) / 1048576.0, kept.size(), keptMesh / 1048576.0, m_rewindFrames.size(), frames / 1048576.0,
                 m_built.size(), std::size_t(m_actions.size()), m_redo.size(), m_future.size(), m_editUndo.size());
}

// The popup's numbers. prepare: the solids kept for later written to disk now (still held: OK lets them go), so the
// size said is what they really take.
QVariantMap Document::memoryReport(bool prepare) {
    logMemory(QStringLiteral("the popup"));
    const long own = (statusKb("VmRSS:") + statusKb("VmSwap:")) / 1024;
    const long limit = Recovery::limitKb() / 1024;
    std::size_t bytes = 0;
    int solids = 0;
    if (prepare && !m_working && !m_importing) {
        dropPrepared();
        const QString dir = diskFolder();
        QDir().mkpath(dir);
        for (const int id : keptForLater()) {
            const QString path = QDir(dir).filePath(QStringLiteral("solid-%1.bin").arg(id));
            const std::size_t written = m_engine->writeBody(omamake::BodyId(id), path.toStdString());
            if (!written) {
                QFile::remove(path);
                continue;
            }
            m_prepared[id] = path;
            bytes += written;
            if (const auto m = m_meshCache.find(id); m != m_meshCache.end())
                bytes += meshBytes(m->second);
            ++solids;
        }
        for (const auto &[i, f] : m_rewindFrames)      // made again when the marker comes by
            bytes += meshBytes(f.model);
    }
    return {{QStringLiteral("ownMb"), qlonglong(own)}, {QStringLiteral("limitMb"), qlonglong(limit)},
            {QStringLiteral("keptMb"), double(bytes) / 1048576.0}, {QStringLiteral("keptSolids"), solids}};
}

void Document::dropPrepared() {
    for (const auto &[id, path] : m_prepared)
        QFile::remove(path);
    m_prepared.clear();
}

// OK: the solids written by memoryReport let go of (read back when asked for), their meshes to disk too, the
// Timeline's frames dropped (made again as the marker comes by), and the freed memory handed back to the system.
QVariantMap Document::moveKeptToDisk() {
    const long before = statusKb("VmRSS:") / 1024;
    int moved = 0;
    if (!m_working && !m_importing) {
        for (const auto &[id, path] : m_prepared) {
            if (m_bodies.count(id) || !m_engine->parkOnDisk(omamake::BodyId(id), path.toStdString())) {
                QFile::remove(path);
                continue;
            }
            ++moved;
            if (const auto old = m_meshOnDisk.find(id); old != m_meshOnDisk.end()) {   // one left from before
                QFile::remove(old->second);
                m_meshOnDisk.erase(old);
            }
            if (const auto m = m_meshCache.find(id); m != m_meshCache.end()) {
                const QString meshPath = path.chopped(4) + QStringLiteral(".mesh");
                if (writeMesh(m->second, meshPath)) {
                    m_meshOnDisk[id] = meshPath;
                    m_meshCache.erase(m);
                }
            }
        }
        m_prepared.clear();
        if (m_rewindWork)
            m_rewindWork->stop = true;
        m_rewindWork.reset();
        m_rewindFrames.clear();
        m_rewindKey.clear();
        m_rewindTotal = 0;
        m_rewindShown = 0;
    }
    ::malloc_trim(0);
    const long after = statusKb("VmRSS:") / 1024;
    std::fprintf(stderr, "memory: %d solid(s) kept for later moved to disk; OmaMake %ld MB -> %ld MB\n", moved, before, after);
    logMemory(QStringLiteral("after moving to disk"));
    return {{QStringLiteral("moved"), moved}, {QStringLiteral("beforeMb"), qlonglong(before)}, {QStringLiteral("afterMb"), qlonglong(after)}};
}

// A mesh moved to disk, read back (bodyMesh, on a miss).
bool Document::meshFromDisk(int id, omamake::Mesh &out) const {
    const auto f = m_meshOnDisk.find(id);
    if (f == m_meshOnDisk.end())
        return false;
    const bool ok = readMesh(out, f->second);
    QFile::remove(f->second);
    m_meshOnDisk.erase(f);
    return ok;
}

// Test only (2026-12-11, low-memory work): OmaMake's memory now and each body's drawn mesh (triangles, points, bytes).
QVariantMap Document::testMemory() const {
    ::malloc_trim(0);
    QVariantList bodies;
    for (const auto &[id, shared] : m_meshCache) {
        const omamake::Mesh &mesh = shared;
        bodies.append(QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("shown"), m_bodies.count(id) > 0},
                                  {QStringLiteral("tris"), qlonglong(mesh.indices.size() / 3)},
                                  {QStringLiteral("points"), qlonglong(mesh.positions.size() / 3)},
                                  {QStringLiteral("mb"), double(meshBytes(mesh)) / 1048576.0}});
    }
    return {{QStringLiteral("rssMb"), qlonglong(statusKb("VmRSS:") / 1024)}, {QStringLiteral("anonMb"), qlonglong(statusKb("RssAnon:") / 1024)}, {QStringLiteral("peakMb"), qlonglong(statusKb("VmHWM:") / 1024)},
            {QStringLiteral("modelMb"), double(meshBytes(m_mesh)) / 1048576.0}, {QStringLiteral("frames"), qlonglong(m_rewindFrames.size())},
            {QStringLiteral("held"), qlonglong(m_engine->bodiesHeld())}, {QStringLiteral("bodies"), bodies},
            {QStringLiteral("engine"), QString::fromStdString(m_engine->memoryDetail())}};
}
