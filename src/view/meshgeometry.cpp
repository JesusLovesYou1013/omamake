#include "view/meshgeometry.h"

#include <algorithm>
#include <cmath>
#include <vector>

void MeshGeometry::setLines(bool lines) {
    if (m_lines == lines)
        return;
    m_lines = lines;
    emit linesChanged();
}

MeshGeometry::Packed MeshGeometry::pack(const omamake::Mesh &mesh, bool lines) {
    Packed out;
    out.lines = lines;
    out.min = QVector3D(mesh.min[0], mesh.min[1], mesh.min[2]);
    out.max = QVector3D(mesh.max[0], mesh.max[1], mesh.max[2]);
    if (lines) {
        out.vertices = QByteArray(reinterpret_cast<const char *>(mesh.edgeLines.data()),
                                  qsizetype(mesh.edgeLines.size() * sizeof(float)));
        return out;
    }
    // TrueCurve debug tint (OMAMAKE_DEBUG_CURVES): each triangle's colour after each corner's normal. Lite's drawing
    // gives every triangle its own three corners, so a corner's triangle is its index / 3.
    if (!mesh.curveTint.empty() && mesh.curveTint.size() * 3 == mesh.indices.size() && mesh.indices.size() == mesh.positions.size() / 3) {
        static const float colours[4][4] = {{0.55f, 0.55f, 0.55f, 1}, {0.35f, 0.8f, 0.35f, 1}, {0.3f, 0.5f, 1.0f, 1}, {1.0f, 0.25f, 0.2f, 1}};
        const std::size_t count = mesh.positions.size() / 3;
        out.tinted = true;
        out.vertices = QByteArray(qsizetype(count * 10 * sizeof(float)), Qt::Uninitialized);
        auto *v = reinterpret_cast<float *>(out.vertices.data());
        for (std::size_t i = 0; i < count; ++i) {
            for (int c = 0; c < 3; ++c) {
                v[i * 10 + c] = mesh.positions[i * 3 + c];
                v[i * 10 + 3 + c] = mesh.normals[i * 3 + c];
            }
            const float *col = colours[std::min<std::uint8_t>(mesh.curveTint[mesh.indices[i] / 3], 3)];
            for (int c = 0; c < 4; ++c)
                v[i * 10 + 6 + c] = col[c];
        }
        out.indices = QByteArray(reinterpret_cast<const char *>(mesh.indices.data()),
                                 qsizetype(mesh.indices.size() * sizeof(std::uint32_t)));
        return out;
    }
    // Interleaved: position then normal.
    const std::size_t count = mesh.positions.size() / 3;
    out.vertices = QByteArray(qsizetype(count * 6 * sizeof(float)), Qt::Uninitialized);
    auto *v = reinterpret_cast<float *>(out.vertices.data());
    for (std::size_t i = 0; i < count; ++i) {
        for (int c = 0; c < 3; ++c) {
            v[i * 6 + c] = mesh.positions[i * 3 + c];
            v[i * 6 + 3 + c] = mesh.normals[i * 3 + c];
        }
    }
    out.indices = QByteArray(reinterpret_cast<const char *>(mesh.indices.data()),
                             qsizetype(mesh.indices.size() * sizeof(std::uint32_t)));
    return out;
}

std::vector<MeshGeometry::Packed> MeshGeometry::packPieces(const omamake::Mesh &mesh, std::size_t bytes) {
    std::vector<Packed> out;
    const std::size_t triangles = mesh.indices.size() / 3;
    // A corner is 24 bytes and roughly one per triangle (shared), plus 12 bytes of numbers per triangle.
    const std::size_t per = std::max<std::size_t>(1, bytes / 36);
    std::vector<std::uint32_t> renumber(mesh.positions.size() / 3, UINT32_MAX);
    for (std::size_t from = 0; from < triangles; from += per) {
        const std::size_t to = std::min(triangles, from + per);
        Packed p;
        std::vector<std::uint32_t> used;
        std::vector<std::uint32_t> idx;
        idx.reserve((to - from) * 3);
        for (std::size_t i = from * 3; i < to * 3; ++i) {
            const std::uint32_t v = mesh.indices[i];
            if (renumber[v] == UINT32_MAX) {
                renumber[v] = std::uint32_t(used.size());
                used.push_back(v);
            }
            idx.push_back(renumber[v]);
        }
        p.vertices = QByteArray(qsizetype(used.size() * 6 * sizeof(float)), Qt::Uninitialized);
        auto *f = reinterpret_cast<float *>(p.vertices.data());
        QVector3D lo(INFINITY, INFINITY, INFINITY), hi(-INFINITY, -INFINITY, -INFINITY);
        for (std::size_t k = 0; k < used.size(); ++k) {
            const std::size_t v = used[k];
            for (int c = 0; c < 3; ++c) {
                f[k * 6 + c] = mesh.positions[v * 3 + std::size_t(c)];
                f[k * 6 + 3 + c] = mesh.normals[v * 3 + std::size_t(c)];
            }
            const QVector3D at(mesh.positions[v * 3], mesh.positions[v * 3 + 1], mesh.positions[v * 3 + 2]);
            lo = QVector3D(std::min(lo.x(), at.x()), std::min(lo.y(), at.y()), std::min(lo.z(), at.z()));
            hi = QVector3D(std::max(hi.x(), at.x()), std::max(hi.y(), at.y()), std::max(hi.z(), at.z()));
            renumber[v] = UINT32_MAX;          // ready for the next piece
        }
        p.indices = QByteArray(reinterpret_cast<const char *>(idx.data()), qsizetype(idx.size() * sizeof(std::uint32_t)));
        p.min = lo;
        p.max = hi;
        out.push_back(std::move(p));
    }
    return out;
}

void MeshGeometry::setPacked(const Packed &packed) {
    clear();
    setBounds(packed.min, packed.max);
    if (packed.lines) {
        setPrimitiveType(PrimitiveType::Lines);
        setStride(3 * sizeof(float));
        setVertexData(packed.vertices);
        addAttribute(Attribute::PositionSemantic, 0, Attribute::F32Type);
    } else if (packed.tinted) {
        setPrimitiveType(PrimitiveType::Triangles);
        setStride(10 * sizeof(float));
        setVertexData(packed.vertices);
        setIndexData(packed.indices);
        addAttribute(Attribute::PositionSemantic, 0, Attribute::F32Type);
        addAttribute(Attribute::NormalSemantic, 3 * sizeof(float), Attribute::F32Type);
        addAttribute(Attribute::ColorSemantic, 6 * sizeof(float), Attribute::F32Type);
        addAttribute(Attribute::IndexSemantic, 0, Attribute::U32Type);
    } else {
        setPrimitiveType(PrimitiveType::Triangles);
        setStride(6 * sizeof(float));
        setVertexData(packed.vertices);
        setIndexData(packed.indices);
        addAttribute(Attribute::PositionSemantic, 0, Attribute::F32Type);
        addAttribute(Attribute::NormalSemantic, 3 * sizeof(float), Attribute::F32Type);
        addAttribute(Attribute::IndexSemantic, 0, Attribute::U32Type);
    }
    update();
}

void MeshGeometry::setSkin(const std::vector<float> &posNormalBand, const std::vector<std::uint32_t> &indices, const QVector3D &min, const QVector3D &max) {
    clear();
    setBounds(min, max);
    setPrimitiveType(PrimitiveType::Triangles);
    setStride(8 * sizeof(float));
    setVertexData(QByteArray(reinterpret_cast<const char *>(posNormalBand.data()), qsizetype(posNormalBand.size() * sizeof(float))));
    setIndexData(QByteArray(reinterpret_cast<const char *>(indices.data()), qsizetype(indices.size() * sizeof(std::uint32_t))));
    addAttribute(Attribute::PositionSemantic, 0, Attribute::F32Type);
    addAttribute(Attribute::NormalSemantic, 3 * sizeof(float), Attribute::F32Type);
    addAttribute(Attribute::TexCoord0Semantic, 6 * sizeof(float), Attribute::F32Type);
    addAttribute(Attribute::IndexSemantic, 0, Attribute::U32Type);
    update();
}

void MeshGeometry::setMesh(const omamake::Mesh &mesh) {
    setPacked(pack(mesh, m_lines));
}
