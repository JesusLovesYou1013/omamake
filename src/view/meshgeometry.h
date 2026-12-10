#pragma once

// Hands an engine Mesh to Qt Quick 3D: as shaded triangles, or as outline lines.

#include "engine/engine.h"

#include <QByteArray>
#include <QQuick3DGeometry>
#include <QVector3D>

class MeshGeometry : public QQuick3DGeometry {
    Q_OBJECT
    Q_PROPERTY(bool lines READ lines WRITE setLines NOTIFY linesChanged)

public:
    explicit MeshGeometry(QQuick3DObject *parent = nullptr) : QQuick3DGeometry(parent) {}

    bool lines() const { return m_lines; }
    void setLines(bool lines);

    void setMesh(const omamake::Mesh &mesh);

    // The same in two halves, so a big model's packing can run off the window's thread (owner, 2026-11-24: Done on
    // 22 shafts held the window 70-220 ms packing 510k triangles): pack() reads only the mesh and is safe on any
    // thread; setPacked() hands the result over (window's thread; the bytes are shared, not copied).
    struct Packed {
        QByteArray vertices, indices;
        QVector3D min, max;
        bool lines = false;
        bool tinted = false;    // a colour after each normal (TrueCurve debug tint)
    };
    static Packed pack(const omamake::Mesh &mesh, bool lines);
    // The triangles cut into pieces of about `bytes` each (each piece its own corners, renumbered), so the graphics card
    // can take one in per frame (owner, 2026-11-25: 25 MB at once held one frame 110-130 ms). Any thread.
    static std::vector<Packed> packPieces(const omamake::Mesh &mesh, std::size_t bytes);
    void setPacked(const Packed &packed);
    // A CNC thread's shaded skin (Document::fillThreadMarks): triangles, each corner position, normal and its place
    // across the thread's bands (UV0.x, in pitches), for ThreadSkinMaterial.
    void setSkin(const std::vector<float> &posNormalBand, const std::vector<std::uint32_t> &indices, const QVector3D &min, const QVector3D &max);

signals:
    void linesChanged();

private:
    bool m_lines = false;
};
