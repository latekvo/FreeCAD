// SPDX-License-Identifier: LGPL-2.1-or-later

/***************************************************************************
 *   Copyright (c) 2024 Werner Mayer <wmayer[at]users.sourceforge.net>     *
 *                                                                         *
 *   This file is part of FreeCAD.                                         *
 *                                                                         *
 *   FreeCAD is free software: you can redistribute it and/or modify it    *
 *   under the terms of the GNU Lesser General Public License as           *
 *   published by the Free Software Foundation, either version 2.1 of the  *
 *   License, or (at your option) any later version.                       *
 *                                                                         *
 *   FreeCAD is distributed in the hope that it will be useful, but        *
 *   WITHOUT ANY WARRANTY; without even the implied warranty of            *
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU      *
 *   Lesser General Public License for more details.                       *
 *                                                                         *
 *   You should have received a copy of the GNU Lesser General Public      *
 *   License along with FreeCAD. If not, see                               *
 *   <https://www.gnu.org/licenses/>.                                      *
 *                                                                         *
 **************************************************************************/


#include <algorithm>
#include <cmath>
#include <vector>
#include <Precision.hxx>


#include "BRepMesh.h"
#include <Base/Tools.h>

using namespace Part;

namespace
{
struct MeshVertex
{
    Base::Vector3d p;
    std::size_t i = 0;

    explicit MeshVertex(const Base::Vector3d& p)
        : p(p)
    {}

    Base::Vector3d toPoint() const
    {
        return p;
    }

    bool operator<(const MeshVertex& v) const
    {
        if (p.x != v.p.x) {
            return p.x < v.p.x;
        }
        if (p.y != v.p.y) {
            return p.y < v.p.y;
        }
        if (p.z != v.p.z) {
            return p.z < v.p.z;
        }

        // points are equal
        return false;
    }
};

class MergeVertex
{
public:
    using Facet = BRepMesh::Facet;

    MergeVertex(std::vector<Base::Vector3d> points, std::vector<Facet> faces, double tolerance)
        : points {std::move(points)}
        , faces {std::move(faces)}
        , tolerance {tolerance}
    {
        setDefaultMap();
        check();
    }

    bool hasDuplicatedPoints() const
    {
        return duplicatedPoints > 0;
    }

    void mergeDuplicatedPoints()
    {
        if (!hasDuplicatedPoints()) {
            return;
        }

        redirectPointIndex();
        removeDegeneratedFacets();
        auto degreeMap = getPointDegrees();
        decrementPointIndex(degreeMap);
        removeUnusedPoints(degreeMap);
        reset();
    }

    std::vector<Base::Vector3d> getPoints() const
    {
        return points;
    }

    std::vector<Facet> getFacets() const
    {
        return faces;
    }

private:
    void setDefaultMap()
    {
        // by default map point index to itself
        mapPointIndex.resize(points.size());
        std::generate(mapPointIndex.begin(), mapPointIndex.end(), Base::iotaGen<std::size_t>(0));
    }

    void reset()
    {
        mapPointIndex.clear();
        duplicatedPoints = 0;
    }

    // Index of the tolerance-sized grid cell a coordinate falls into.
    long long cellIndex(double value) const
    {
        if (!std::isfinite(value)) {
            return 0;
        }
        // Coordinates beyond anything a model can sensibly hold share the border cells; the
        // exact comparison in sameWithinTolerance() still has the last word.
        constexpr double limit = 4.0e18;
        return static_cast<long long>(std::clamp(std::floor(value / tolerance), -limit, limit));
    }

    bool sameWithinTolerance(const Base::Vector3d& lhs, const Base::Vector3d& rhs) const
    {
        return std::fabs(lhs.x - rhs.x) < tolerance && std::fabs(lhs.y - rhs.y) < tolerance
            && std::fabs(lhs.z - rhs.z) < tolerance;
    }

    // A point together with the grid cell it belongs to, used to order the points before the
    // duplicates are grouped.
    struct SortKey
    {
        long long x = 0;
        long long y = 0;
        long long z = 0;
        std::size_t index = 0;
    };

    void check()
    {
        // Sorting by grid cell rather than by a tolerant "less than" on the coordinates. The
        // latter is not a strict weak ordering: the equivalence it induces is not transitive, so
        // with a tolerance of 1 the values 0.0 and 0.6 compare equal and 0.6 and 1.2 compare
        // equal, yet 0.0 < 1.2. Passing such a predicate to std::sort is undefined behaviour, and
        // it also parks unrelated points between genuine duplicates so that the adjacency scan
        // below never merges them.
        //
        // Comparing the integer cell indices lexicographically is a proper ordering, it puts
        // coincident points next to each other, and it is cheaper than the chain of fabs() the
        // old comparator ran on every comparison.
        std::vector<SortKey> order;
        order.reserve(points.size());
        for (std::size_t index = 0; index < points.size(); ++index) {
            const Base::Vector3d& point = points[index];
            order.push_back(
                SortKey {cellIndex(point.x), cellIndex(point.y), cellIndex(point.z), index}
            );
        }

        std::sort(order.begin(), order.end(), [](const SortKey& lhs, const SortKey& rhs) {
            if (lhs.x != rhs.x) {
                return lhs.x < rhs.x;
            }
            if (lhs.y != rhs.y) {
                return lhs.y < rhs.y;
            }
            return lhs.z < rhs.z;
        });

        std::size_t pos = 0;
        while (pos < order.size()) {
            const std::size_t first = order[pos].index;
            std::size_t next = pos + 1;
            while (next < order.size()
                   && sameWithinTolerance(points[first], points[order[next].index])) {
                mapPointIndex[order[next].index] = first;
                ++duplicatedPoints;
                ++next;
            }
            pos = next;
        }
    }

    void redirectPointIndex()
    {
        for (auto& face : faces) {
            face.I1 = int(mapPointIndex[face.I1]);
            face.I2 = int(mapPointIndex[face.I2]);
            face.I3 = int(mapPointIndex[face.I3]);
        }
    }

    void removeDegeneratedFacets()
    {
        // Welding two corners of a triangle onto the same point turns that triangle into a
        // zero-area sliver with a repeated index. That happens routinely wherever the
        // tessellation gets very fine -- fillet run-outs, cone apexes, narrow sliver triangles --
        // and such facets have no business being handed out: they have no normal, they break
        // mesh algorithms downstream and they are exactly what the equivalent guard in
        // BRepMesh::getFacesFromDomains() keeps out of the un-merged mesh.
        auto degenerated = [](const Facet& facet) {
            return facet.I1 == facet.I2 || facet.I2 == facet.I3 || facet.I3 == facet.I1;
        };
        faces.erase(std::remove_if(faces.begin(), faces.end(), degenerated), faces.end());
    }

    std::vector<std::size_t> getPointDegrees() const
    {
        std::vector<std::size_t> degreeMap;
        degreeMap.resize(points.size());
        for (const auto& face : faces) {
            degreeMap[face.I1]++;
            degreeMap[face.I2]++;
            degreeMap[face.I3]++;
        }

        return degreeMap;
    }

    void decrementPointIndex(const std::vector<std::size_t>& degreeMap)
    {
        std::vector<std::size_t> decrements;
        decrements.resize(points.size());

        std::size_t decr = 0;
        for (std::size_t pos = 0; pos < points.size(); pos++) {
            decrements[pos] = decr;
            if (degreeMap[pos] == 0) {
                decr++;
            }
        }

        for (auto& face : faces) {
            face.I1 -= int(decrements[face.I1]);
            face.I2 -= int(decrements[face.I2]);
            face.I3 -= int(decrements[face.I3]);
        }
    }

    void removeUnusedPoints(const std::vector<std::size_t>& degreeMap)
    {
        // remove unreferenced points
        std::vector<Base::Vector3d> new_points;
        new_points.reserve(points.size() - duplicatedPoints);
        for (std::size_t pos = 0; pos < points.size(); ++pos) {
            if (degreeMap[pos] > 0) {
                new_points.push_back(points[pos]);
            }
        }

        points.swap(new_points);
    }

private:
    std::vector<Base::Vector3d> points;
    std::vector<Facet> faces;
    double tolerance = 0.0;
    std::size_t duplicatedPoints = 0;
    std::vector<std::size_t> mapPointIndex;
};

}  // namespace

void BRepMesh::getFacesFromDomains(
    const std::vector<Domain>& domains,
    std::vector<Base::Vector3d>& points,
    std::vector<Facet>& faces
)
{
    std::size_t numFaces = 0;
    for (const auto& it : domains) {
        numFaces += it.facets.size();
    }
    faces.reserve(numFaces);

    std::set<MeshVertex> vertices;
    auto addVertex = [&vertices](const Base::Vector3d& pnt, uint32_t& pointIndex) {
        MeshVertex vertex(pnt);
        vertex.i = vertices.size();
        auto it = vertices.insert(vertex);
        pointIndex = it.first->i;
    };

    for (const auto& domain : domains) {
        std::size_t numDomainFaces = 0;
        for (const Facet& df : domain.facets) {
            Facet face;

            // 1st vertex
            addVertex(domain.points[df.I1], face.I1);

            // 2nd vertex
            addVertex(domain.points[df.I2], face.I2);

            // 3rd vertex
            addVertex(domain.points[df.I3], face.I3);

            // make sure that we don't insert invalid facets
            if (face.I1 != face.I2 && face.I2 != face.I3 && face.I3 != face.I1) {
                faces.push_back(face);
                numDomainFaces++;
            }
        }

        domainSizes.push_back(numDomainFaces);
    }

    std::vector<Base::Vector3d> meshPoints;
    meshPoints.resize(vertices.size());
    for (const auto& vertex : vertices) {
        meshPoints[vertex.i] = vertex.toPoint();
    }
    points.swap(meshPoints);

    MergeVertex merge(points, faces, Precision::Confusion());
    if (merge.hasDuplicatedPoints()) {
        merge.mergeDuplicatedPoints();
        points = merge.getPoints();
        faces = merge.getFacets();
    }
}

std::vector<BRepMesh::Segment> BRepMesh::createSegments() const
{
    std::size_t numMeshFaces = 0;
    std::vector<Segment> segm;
    for (size_t numDomainFaces : domainSizes) {
        Segment segment(numDomainFaces);
        std::generate(segment.begin(), segment.end(), Base::iotaGen<std::size_t>(numMeshFaces));
        numMeshFaces += numDomainFaces;
        segm.push_back(segment);
    }

    return segm;
}
