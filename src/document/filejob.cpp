// The frozen Save / Export popup (owner, 2026-11-26): "show a popup over the window and blur the viewport and UI
// elements ... freeze things so interacting with the window is fully disabled and can't influence our performance
// during save and export". Stop: Export after 30 s; Save after 60 s and only on the Lite engine ("for only Lite mode
// on, yes save should get a stop button but only after 60 seconds"); the popup asks "are you sure" first (Main.qml).
//
// Save: the design read on the window's thread exactly as saveTo reads it (toJson, quick); the solids not yet kept
// as text (a new body's, Heavy: BinTools) and the file itself written on a worker, the same way the recovery's writer
// does it (recovery.cpp). Stopped: QSaveFile's copy thrown away, the file on disk left as it was.
// Export STEP: the bodies handed to a worker's own engine (Lite: shared; Heavy: their solids written and read back,
// exact), joined and written there, so the window's engine is never touched by it. Stopped: OpenCascade's Booleans
// break (CancelScope); a STEP write itself can't be broken, so the file it makes is thrown away when it ends and a
// file that was there before is put back. The window is free again the moment Stop is answered.
#include "document/document.h"
#include "document/pack.h"
#include "engine/exactstep.h"

#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QPointer>
#include <QSaveFile>
#include <QUrl>

#include <algorithm>
#include <chrono>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <thread>

namespace {
const QString kStopped = QStringLiteral("\u0001stopped");   // the worker's answer when it saw Stop

double secondsSince(std::chrono::steady_clock::time_point from) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - from).count();
}

// Test only (OMAMAKE_TEST_SLOW_FILE=<seconds>): the worker waits that long before writing, still answering Stop, so the
// popup's 30 s / 60 s Stop can be tried for real. False: stopped while waiting.
bool testSlowFile(const omamake::CancelFlag &stop) {
    static const double seconds = [] { const char *v = std::getenv("OMAMAKE_TEST_SLOW_FILE"); return v ? std::atof(v) : 0.0; }();
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < until) {
        if (stop->load())
            return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return true;
}
}

void Document::setFileJobStage(const std::shared_ptr<FileJob> &job, const QString &stage) {
    const QPointer<Document> self(this);
    QMetaObject::invokeMethod(this, [self, job, stage] {
        if (self.isNull())
            return;
        job->stage = stage;
        if (self->m_fileJob == job)
            emit self->fileJobStageChanged();
        qInfo().noquote() << QStringLiteral("%1: %2 (%3 s)").arg(job->kind, stage).arg(secondsSince(job->started), 0, 'f', 2);
    }, Qt::QueuedConnection);
}

QString Document::startFileWorker(std::shared_ptr<FileJob> job, std::function<QString(FileJob &)> work) {
    if (m_fileWorker.joinable())
        m_fileWorker.join();               // ended (m_fileWorkerDone was checked): only its thread let go of
    job->started = std::chrono::steady_clock::now();
    m_fileJob = job;
    m_fileWorkerDone = std::make_shared<std::atomic_bool>(false);
    emit fileJobChanged();
    emit fileJobStageChanged();
    const QPointer<Document> self(this);
    m_fileWorker = std::thread([self, job, work = std::move(work), done = m_fileWorkerDone] {
        const omamake::CancelScope stoppable(job->stop);
        QString why;
        try {
            why = work(*job);
        } catch (const std::exception &e) {
            why = QStringLiteral("It stopped with an error: %1").arg(QString::fromUtf8(e.what()));
        } catch (...) {
            why = QStringLiteral("It stopped with an unknown error.");
        }
        const double seconds = secondsSince(job->started);
        done->store(true);
        if (self.isNull())
            return;
        QMetaObject::invokeMethod(self.data(), [self, job, why, seconds] {
            if (self.isNull())
                return;
            const bool stopped = why == kStopped;
            if (self->m_fileJob != job) {   // Stop was answered: the window moved on; this only says how it ended
                qInfo().noquote() << QStringLiteral("%1: the stopped %1 of %2 ended after %3 s: %4")
                                         .arg(job->kind, job->target).arg(seconds, 0, 'f', 1)
                                         .arg(stopped ? QStringLiteral("nothing written, the file on disk as it was")
                                              : why.isEmpty() ? QStringLiteral("it had already finished writing (the file is the new one)")
                                                              : why);
                return;
            }
            self->m_fileJob.reset();
            if (job->kind == QLatin1String("save")) {
                if (why.isEmpty()) {
                    if (job->target != self->m_filePath) {
                        self->m_filePath = job->target;
                        emit self->fileChanged();
                    }
                    if (job->oldName != self->m_components.front().name)
                        emit self->structureChanged();
                } else
                    self->m_components.front().name = job->oldName;
            }
            if (why.isEmpty())
                qInfo().noquote() << QStringLiteral("%1: wrote %2 in %3 s").arg(job->kind, job->target).arg(seconds, 0, 'f', 2);
            else
                qWarning().noquote() << QStringLiteral("%1: FAILED after %2 s at \"%3\": %4 | file: %5 | bodies: %6")
                                            .arg(job->kind).arg(seconds, 0, 'f', 2).arg(job->stage, stopped ? QStringLiteral("stopped") : why,
                                                 job->target).arg(job->count);
            emit self->fileJobChanged();
            emit self->fileJobFinished(job->kind, stopped ? QString() : why, stopped, job->name, job->count, seconds);
        }, Qt::QueuedConnection);
    });
    return {};
}

void Document::stopFileJob() {
    if (!m_fileJob)
        return;
    const std::shared_ptr<FileJob> job = std::move(m_fileJob);
    job->stop->store(true);
    if (job->kind == QLatin1String("save"))
        m_components.front().name = job->oldName;
    const double seconds = secondsSince(job->started);
    qWarning().noquote() << QStringLiteral("%1: STOPPED by the popup's Stop after %2 s at \"%3\" | file: %4 | bodies: %5 | "
                                           "the window is free; the worker throws its file away when it ends")
                                .arg(job->kind).arg(seconds, 0, 'f', 1).arg(job->stage, job->target).arg(job->count);
    emit fileJobChanged();
    emit fileJobFinished(job->kind, QString(), true, job->name, job->count, seconds);
}

static QString localTarget(const QString &path) {
    return path.startsWith(QLatin1String("file://")) ? QUrl(path).toLocalFile() : path;
}

QString Document::saveInBackground(const QString &path) {
    if (m_fileJob)
        return QStringLiteral("A save or export is already running.");
    if (!m_fileWorkerDone->load())
        return QStringLiteral("The stopped save or export hasn't let go of its file yet; try again in a moment.");
    if (m_importing || m_working)
        return QStringLiteral("Wait for the import to finish.");
    if (!m_awaitingWhy.isEmpty())   // a Lite file whose own bodies the Heavy engine couldn't make: saving would lose them
        return QStringLiteral("%1 bodies of this Lite design couldn't be made by the Heavy engine (%2); saving now would lose them.")
            .arg(m_awaiting.size()).arg(m_awaitingWhy);
    QString target = localTarget(path);
    if (target.isEmpty())
        return QStringLiteral("No file name.");
    if (!target.endsWith(QLatin1String(".omamake"), Qt::CaseInsensitive))
        target += QStringLiteral(".omamake");
    if (!QDir().mkpath(QFileInfo(target).absolutePath()))
        return QStringLiteral("Couldn't write %1: its folder can't be made.").arg(target);

    auto job = std::make_shared<FileJob>();
    job->kind = QStringLiteral("save");
    job->title = QStringLiteral("Saving");
    job->name = QFileInfo(target).fileName();
    job->target = target;
    // Stop on Save only on the Lite engine, after 60 s (owner, 2026-11-26): Heavy's Save has none.
    job->stopAfter = m_engine->name().rfind("Lite", 0) == 0 ? 60 : -1;
    job->stage = QStringLiteral("Reading the design");
    job->oldName = m_components.front().name;
    job->count = int(m_bodies.size());

    // The design as saveTo reads it (with the Timeline's marker back, the whole design, the marker put back after),
    // except the solids not yet kept as text: their work is taken here and run on the worker.
    std::vector<std::pair<int, std::function<std::string()>>> later;
    std::map<quint64, QByteArray> blobs;
    QJsonObject state;
    const auto read = [&] {
        m_components.front().name = QFileInfo(target).completeBaseName();   // the design is named after its file
        m_laterSolids = &later;
        state = toJson(&blobs);
        m_laterSolids = nullptr;
    };
    if (!m_future.empty()) {
        if (futureStale())
            return QStringLiteral("A step was made with the Timeline's marker back, and the steps after it can't be "
                                  "built again on top of it yet, so the design can't be saved whole. Ctrl+Z that step first.");
        const int here = int(m_actions.size());
        rewindTo(here + int(m_future.size()));
        read();
        rewindTo(here);
    } else
        read();
    later.erase(std::remove_if(later.begin(), later.end(), [](const auto &l) { return !l.second; }), later.end());
    qInfo().noquote() << QStringLiteral("save: started %1 | engine %2 | bodies %3, %4 to write as text here | big texts kept %5 | Stop: %6")
                             .arg(target, QString::fromStdString(m_engine->name())).arg(job->count).arg(later.size()).arg(blobs.size())
                             .arg(job->stopAfter < 0 ? QStringLiteral("none") : QStringLiteral("after %1 s").arg(job->stopAfter));

    const QPointer<Document> self(this);
    const auto sourceOf = [this](const std::string &bytes) { return m_engine->sourceOf(bytes); };        // thread-safe (engine.h)
    const auto sourceBytes = [this](const std::string &name) { return m_engine->sourceBytes(name); };
    return startFileWorker(job, [this, self, job, later = std::move(later), blobs = std::move(blobs), state, sourceOf, sourceBytes](FileJob &) mutable -> QString {
        // The new solids made into text (as the recovery's writer does), kept by the document for next time.
        if (!later.empty()) {
            QJsonArray solids = state.value(QStringLiteral("solids")).toArray();
            QJsonArray sources = state.value(QStringLiteral("sources")).toArray();
            int n = 0;
            for (const auto &[body, write] : later) {
                if (job->stop->load())
                    return kStopped;
                setFileJobStage(job, QStringLiteral("Writing body %1 of %2").arg(++n).arg(later.size()));
                const std::string raw = write();
                if (raw.empty()) {
                    std::fprintf(stderr, "save: body %d gave no bytes (left out, as saveTo leaves it out)\n", body);
                    continue;
                }
                const QByteArray file = omamake::packBytes(QByteArray::fromRawData(raw.data(), qsizetype(raw.size()))).toBase64();
                const quint64 key = newBlobKey();
                blobs[key] = file;
                const QString source = QString::fromStdString(sourceOf(raw));
                QJsonObject entry{{QStringLiteral("id"), body}, {QStringLiteral("file"), blobMarker(key)}};
                if (!source.isEmpty()) {
                    entry.insert(QStringLiteral("source"), source);
                    if (std::none_of(sources.begin(), sources.end(), [&](const QJsonValue &v) { return v.toObject().value(QStringLiteral("name")).toString() == source; })) {
                        const std::string mesh = sourceBytes(source.toStdString());
                        const QByteArray text = omamake::packBytes(QByteArray::fromRawData(mesh.data(), qsizetype(mesh.size()))).toBase64();
                        const quint64 meshKey = newBlobKey();
                        blobs[meshKey] = text;
                        sources.append(QJsonObject{{QStringLiteral("name"), source}, {QStringLiteral("mesh"), blobMarker(meshKey)}});
                        QMetaObject::invokeMethod(this, [self, name = source.toStdString(), text, meshKey] { if (self) self->keepSourceText(name, text, meshKey); }, Qt::QueuedConnection);
                    }
                }
                solids.append(entry);
                QMetaObject::invokeMethod(this, [self, body = body, file, key, source] { if (self) self->keepSolidText(body, file, key, source); }, Qt::QueuedConnection);
            }
            state.insert(QStringLiteral("solids"), solids);
            if (!sources.isEmpty())
                state.insert(QStringLiteral("sources"), sources);
        }
        if (job->stop->load())
            return kStopped;
        setFileJobStage(job, QStringLiteral("Writing the file"));
        if (!testSlowFile(job->stop))
            return kStopped;
        const QByteArray json = QJsonDocument(state).toJson(QJsonDocument::Indented);
        QSaveFile file(job->target);
        if (!file.open(QIODevice::WriteOnly))
            return QStringLiteral("Couldn't write %1: %2").arg(job->target, file.errorString());
        QString missing;
        const bool whole = writeSpliced(json, [&](quint64 key) {
            if (job->stop->load())
                return QByteArray();
            const auto it = blobs.find(key);
            if (it == blobs.end())
                missing = QStringLiteral("a solid's text (key %1) wasn't there").arg(key);
            return it == blobs.end() ? QByteArray() : it->second;
        }, file);
        if (job->stop->load()) {
            file.cancelWriting();
            return kStopped;
        }
        if (!whole) {
            file.cancelWriting();
            return QStringLiteral("Couldn't write %1: %2").arg(job->target, missing.isEmpty() ? file.errorString() : missing);
        }
        if (!file.commit())
            return QStringLiteral("Couldn't write %1: %2").arg(job->target, file.errorString());
        qInfo().noquote() << "saved:" << job->target;
        return QString();
    });
}

QString Document::exportInBackground(const QString &path, const QVariantList &bodies) {
    if (m_fileJob)
        return QStringLiteral("A save or export is already running.");
    if (!m_fileWorkerDone->load())
        return QStringLiteral("The stopped save or export hasn't let go of its file yet; try again in a moment.");
    if (m_importing || m_working)
        return QStringLiteral("Wait for the import to finish.");
    if (!m_body || m_bodies.empty())
        return QStringLiteral("There's no body to export.");
    // The bodies asked for (Export STEP's pick, GB-082), in the design's own order, as exportTo takes them.
    std::set<int> wanted;
    for (const QVariant &b : bodies)
        wanted.insert(b.toInt());
    std::vector<int> ids;
    for (const auto &entry : m_bodies)
        if (wanted.empty() || wanted.count(entry.first))
            ids.push_back(entry.first);
    if (ids.empty())
        return QStringLiteral("That has no bodies to export.");
    QString target = localTarget(path);
    if (target.isEmpty())
        return QStringLiteral("No file name.");
    if (!target.endsWith(QLatin1String(".step"), Qt::CaseInsensitive) && !target.endsWith(QLatin1String(".stp"), Qt::CaseInsensitive))
        target += QStringLiteral(".step");

    auto job = std::make_shared<FileJob>();
    job->kind = QStringLiteral("export");
    job->title = QStringLiteral("Exporting STEP");
    job->name = QFileInfo(target).fileName();
    job->target = target;
    job->stopAfter = 30;   // owner, 2026-11-26: "only enable the stop button after about 30 seconds"
    job->stage = QStringLiteral("Reading the bodies");
    job->count = int(ids.size());
    const bool lite = m_engine->name().rfind("Lite", 0) == 0;
    // Heavy: handed across as the chamfer's and thread's workers take them (Heavy writes its exact solid on the
    // worker, saveBodyLater, and reads it back there).
    std::vector<std::pair<std::shared_ptr<const void>, std::function<std::string()>>> handed;
    // Lite (owner, 2026-11-26: STEP export through the Heavy engine): each body's exact solid when it carries one
    // (exactOf), else the design's steps, made again in the Heavy engine on the worker (planDesign, heavyExport).
    std::vector<ExportBody> exacts;
    std::shared_ptr<const void> plan;
    QString numberedBy;
    // Lite writes the file itself (2026-12-10, parity item 4): its body's true faces, edges and corners (exactShape),
    // with points along each edge that is neither a line nor a circle. The Heavy engine is the fallback, the reason
    // logged. Several bodies are joined first, as the Heavy engine joins them for the file. Bodies that all carry their
    // exact solid (exactOf: Fit, an import) are written from it, as before: nothing to make again.
    std::vector<omamake::ExactStepBody> direct;
    QString directWhy, planWhy;   // why Lite doesn't write it itself; why the Heavy engine can't make it again
    const auto readBegan = std::chrono::steady_clock::now();
    bool lacking = false;
    if (lite)
        for (const int id : ids) {
            const Named &named = m_bodies.at(id);
            exacts.push_back({id, named.name, named.component, m_engine->exactOf(omamake::BodyId(id))});
            lacking = lacking || exacts.back().exact.empty();
        }
    // Tests (2026-12-28): OMAMAKE_LITE_OWN_WRITER=1 writes from Lite's own true surfaces even when every body carries
    // its exact solid, so the parity check measures what Lite itself tracks.
    static const bool ownWriter = qEnvironmentVariableIntValue("OMAMAKE_LITE_OWN_WRITER") == 1;
    if (lite && !lacking && !ownWriter) {
        directWhy = QStringLiteral("every body carries its exact solid");
    } else if (lite) {
        omamake::ExactStepBody b;
        omamake::BodyId id = omamake::BodyId(ids.front()), joined = 0;
        if (ids.size() > 1) {
            std::vector<omamake::BodyId> rest;
            for (std::size_t i = 1; i < ids.size(); ++i)
                rest.push_back(omamake::BodyId(ids[i]));
            joined = id = m_engine->combine(id, rest, omamake::Combine::Join);
        }
        if (!id) {
            directWhy = QStringLiteral("its %1 bodies couldn't be joined in Lite").arg(ids.size());
        } else if (!m_engine->exactShape(id, b.shape)) {
            directWhy = QStringLiteral("its faces and edges couldn't be read");
        } else if (const auto odd = std::find_if(b.shape.faces.begin(), b.shape.faces.end(), [](const omamake::ExactSurface &f) {
                       // A spline face with its own NURBS surface (2026-12-28) is written as it is.
                       return f.kind > omamake::ExactSurface::Torus && !(f.kind == omamake::ExactSurface::Spline && !f.nurbs.empty()) &&
                              // and a thread's flank as Lite's Thread tool keeps it (2026-12-28)
                              !(f.kind == omamake::ExactSurface::Helical && f.prof.size() == 2 && !f.pts.empty() &&
                                (f.e[0] != 0 || f.e[1] != 0 || f.e[2] != 0)); });
                   odd != b.shape.faces.end()) {
            // A face Lite doesn't write yet (a thread's flank, a freeform face): straight to the Heavy engine,
            // without reading the edges.
            directWhy = QStringLiteral("face %1 isn't a plane, cylinder, cone, sphere, torus, NURBS or thread surface (Lite writes those itself so far)")
                            .arg(odd - b.shape.faces.begin());
        } else {
            b.edgePoints.resize(b.shape.edges.size());
            for (std::size_t e = 0; e < b.shape.edges.size(); ++e)
                if (b.shape.edges[e].kind != omamake::ExactCurve::Line)
                    b.edgePoints[e] = m_engine->exactEdgePoints(id, e);
            b.volume = m_engine->volume(id);
            direct.push_back(std::move(b));
        }
        if (joined)
            m_engine->release(joined);
    }
    const auto readMs = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - readBegan).count();
    if (lite) {
        if (lacking) {
            plan = planDesign(planWhy);
            if (!plan && direct.empty())
                return QStringLiteral("The design can't be made with exact surfaces for the STEP file: %1").arg(planWhy);
        }
        // The steps' faces as their engine numbered them: a file's (m_numberedBy) or, made here, Lite's.
        numberedBy = m_numberedBy.isEmpty() ? QStringLiteral("Lite") : m_numberedBy;
    } else {
        for (const int id : ids) {
            auto same = m_engine->shareBody(omamake::BodyId(id));
            handed.push_back({same, same ? std::function<std::string()>() : m_engine->saveBodyLater(omamake::BodyId(id))});
            if (!handed.back().first && !handed.back().second)
                return QStringLiteral("Body %1 can't be handed to the export (this engine can't save it).").arg(id);
        }
    }
    const auto planMs = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - readBegan).count() - readMs;
    qInfo().noquote() << QStringLiteral("export: started %1 | engine %2 | bodies %3 | Stop after 30 s%4%5")
                             .arg(target, QString::fromStdString(m_engine->name())).arg(ids.size())
                             .arg(lite ? (!direct.empty() ? QStringLiteral(" | Lite writes it from its true surfaces")
                                         : plan ? QStringLiteral(" | through the Heavy engine, the design made again (%1)").arg(directWhy)
                                                : QStringLiteral(" | through the Heavy engine, the bodies' exact solids (%1)").arg(directWhy)) : QString())
                             .arg(lite ? QStringLiteral(" | read %1 ms, steps for the fallback %2 ms").arg(readMs).arg(planMs) : QString());
    return startFileWorker(job, [this, job, lite, handed = std::move(handed), exacts = std::move(exacts), plan, planWhy, numberedBy, direct = std::move(direct)](FileJob &) -> QString {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        const auto stopped = [&] { return job->stop->load() || omamake::stopAsked(); };
        const auto stopWhy = [&] {
            return job->stop->load() ? kStopped
                 : omamake::memoryStopRequested() ? QStringLiteral("Stopped: the system's memory ran low.")
                                                   : QStringLiteral("Stopped.");
        };
        // The joined body written: a file already there is moved aside, put back if this doesn't finish (the STEP
        // writer puts the name it's given in the file, so it writes the target itself, as before).
        const auto writeWith = [&](const std::function<bool(const std::string &, std::string &)> &writer) -> QString {
            if (stopped())
                return stopWhy();
            const std::string to = job->target.toStdString();
            const std::string aside = to + ".omamake-was";
            const bool had = QFileInfo::exists(job->target);
            if (had && std::rename(to.c_str(), aside.c_str()) != 0)
                return QStringLiteral("Couldn't make room for %1: %2").arg(job->target, QString::fromLocal8Bit(std::strerror(errno)));
            const auto putBack = [&] {
                std::remove(to.c_str());
                if (had)
                    std::rename(aside.c_str(), to.c_str());
            };
            if (!testSlowFile(job->stop))
                { putBack(); return kStopped; }
            setFileJobStage(job, QStringLiteral("Writing the STEP file"));
            std::string why;
            const bool ok = writer(to, why);
            if (stopped()) {
                putBack();
                return stopWhy();
            }
            if (!ok) {
                putBack();
                return QString::fromStdString(why);
            }
            if (had)
                std::remove(aside.c_str());
            return QString();
        };
        const auto write = [&](omamake::GeometryEngine &engine, omamake::BodyId all) -> QString {
            return writeWith([&](const std::string &to, std::string &why) { return engine.exportStep(all, to, why); });
        };
        if (lite && !direct.empty()) {
            setFileJobStage(job, QStringLiteral("Writing the STEP file from the true surfaces"));
            std::string log;
            const auto began = std::chrono::steady_clock::now();
            const QString why = writeWith([&](const std::string &to, std::string &w) { return omamake::writeExactStep(direct, to, w, log); });
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - began).count();
            if (why.isEmpty()) {
                qInfo().noquote() << QStringLiteral("export: Lite wrote it from its true surfaces in %1 ms | %2").arg(ms).arg(QString::fromStdString(log));
                return QString();
            }
            if (stopped())
                return stopWhy();
            qWarning().noquote() << QStringLiteral("export: Lite couldn't write it itself (%1 ms): %2%3 | %4")
                                        .arg(ms).arg(why, log.empty() ? QString() : QStringLiteral(" | ") + QString::fromStdString(log),
                                             plan ? QStringLiteral("through the Heavy engine instead") : QStringLiteral("and the Heavy engine can't make it again: ") + planWhy);
            if (!plan)
                return QStringLiteral("Lite couldn't write the STEP file itself (%1), and the design can't be made with exact surfaces for it: %2").arg(why, planWhy);
        }
        if (lite) {
            const QString why = heavyExport(plan, numberedBy, exacts, stopped, [&](const QString &stage) { setFileJobStage(job, stage); }, write);
            return stopped() && why.isEmpty() ? stopWhy() : why;
        }
        auto engine = omamake::makeHeavyEngine();
        omamake::BodyId all = 0;
        const int count = int(handed.size());
        for (int i = 0; i < count; ++i) {
            if (stopped())
                return stopWhy();
            setFileJobStage(job, count == 1 ? QStringLiteral("Reading the body") : QStringLiteral("Reading body %1 of %2").arg(i + 1).arg(count));
            const auto &[same, writeBody] = handed[i];
            const omamake::BodyId one = same ? engine->takeShared(same) : engine->loadBody(writeBody());
            if (!one)
                return QStringLiteral("Body %1 of %2 couldn't be read back for the file.").arg(i + 1).arg(count);
            if (!all) {
                all = one;
                continue;
            }
            setFileJobStage(job, QStringLiteral("Joining body %1 of %2").arg(i + 1).arg(count));
            const omamake::BodyId joined = engine->combine(all, one, omamake::Combine::Join);
            if (stopped())
                return stopWhy();
            if (!joined)
                return QStringLiteral("Couldn't join the bodies for the file (body %1 of %2).").arg(i + 1).arg(count);
            all = joined;
        }
        return write(*engine, all);
    });
}
